#!/usr/bin/env python3
"""
Keyboard teleoperation for a PX4 multicopter over ROS 2 (offboard mode).
PX4 v1.17, ROS 2 Jazzy.

Hold a key to move, release it to stop and hold position.
    w / s     forward / back      (relative to where the drone is facing)
    a / d     left / right
    r / f     up / down           (f stops at MIN_ALT; use l to land)
    q / e     yaw left / right
    space     stop
    t         take off            (only needed if starting on the ground)
    l         land, then quit
    x, Ctrl-C quit, leaving the drone hovering in Hold mode

If the drone is already flying (e.g. after `commander takeoff` or a
QGroundControl takeoff) the script takes over where it is.

Prerequisites: simulator, `MicroXRCEAgent udp4 -p 8888`, and QGroundControl
open (or `param set NAV_DLL_ACT 0` in pxh), otherwise PX4 refuses to arm.

Run (in a normal terminal, it needs keyboard input):
    source ~/px4_sitl_ws/install/setup.bash
    python3 ~/px4_sitl_ws/src/px4_sitl_simulations/tools/examples/keyboard_teleop.py

How it works: the keys move a target point that is sent to PX4 as a
position setpoint, with the target's motion as velocity feed-forward. When
no key is held the target stops, so the drone holds position without drift.
"""
import math
import os
import select
import sys
import termios
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleLocalPosition, VehicleStatus)

H_SPEED = 2.0                   # m/s horizontal
V_SPEED = 1.0                   # m/s vertical
YAW_RATE = math.radians(45)     # rad/s
TAKEOFF_ALT = 2.5               # m, used by the t key
MIN_ALT = 1.0                   # m above start point; f will not go lower
MAX_LEAD = 2.0                  # m the target may run ahead of the drone
KEY_HOLD = 0.5                  # s a key counts as held after its last repeat
RATE = 20.0                     # Hz control loop

# key: (forward, right, up, yaw-right)
MOVE_KEYS = {
    'w': (1, 0, 0, 0), 's': (-1, 0, 0, 0),
    'd': (0, 1, 0, 0), 'a': (0, -1, 0, 0),
    'r': (0, 0, 1, 0), 'f': (0, 0, -1, 0),
    'e': (0, 0, 0, 1), 'q': (0, 0, 0, -1),
}
CTRL_C = '\x03'

HELP = """
  w/s forward/back   a/d left/right   r/f up/down   q/e yaw
  space stop   t take off   l land+quit   x or Ctrl-C quit (hover)
"""


class Keyboard:
    """Collects key presses from the terminal in a background thread.

    Terminals send no key-release events, so a movement key counts as held
    for KEY_HOLD seconds after its last auto-repeat.
    """

    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)
        attrs = termios.tcgetattr(self.fd)
        # No line buffering, no echo, and Ctrl-C delivered as a key so we
        # can still send PX4 a "hold" command before exiting.
        attrs[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG)
        attrs[6][termios.VMIN] = 1
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSADRAIN, attrs)

        self.lock = threading.Lock()
        self.last_press = {}
        self.events = []
        self.running = True
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while self.running:
            ready, _, _ = select.select([self.fd], [], [], 0.1)
            if not ready:
                continue
            data = os.read(self.fd, 32)
            if not data:  # terminal closed: quit and leave the drone hovering
                with self.lock:
                    self.events.append('x')
                return
            for ch in data.decode(errors='ignore').lower():
                with self.lock:
                    if ch in MOVE_KEYS:
                        self.last_press[ch] = time.monotonic()
                    elif ch == ' ':
                        self.last_press.clear()
                    else:
                        self.events.append(ch)

    def held(self):
        now = time.monotonic()
        with self.lock:
            return [k for k, t in self.last_press.items() if now - t < KEY_HOLD]

    def pop_events(self):
        with self.lock:
            events, self.events = self.events, []
        return events

    def restore(self):
        self.running = False
        try:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
        except termios.error:  # terminal already gone
            pass


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clip(value, limit):
    return max(-limit, min(limit, value))


class Teleop(Node):
    def __init__(self, keyboard):
        super().__init__('keyboard_teleop')
        self.kb = keyboard

        self.mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.sp_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.on_position, qos_profile_sensor_data)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.on_status, qos_profile_sensor_data)

        self.pos = None
        self.status = None
        self.target = None      # [north, east, down] m
        self.yaw = 0.0          # rad
        self.state = 'connecting'
        self.ticks = 0          # ticks spent in the current state
        self.done = False

        self.create_timer(1.0 / RATE, self.loop)
        self.get_logger().info('Waiting for PX4 telemetry...')

    # ------------------------------------------------------------- callbacks
    def on_position(self, msg):
        self.pos = msg

    def on_status(self, msg):
        self.status = msg

    # ------------------------------------------------------------- helpers
    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def armed(self):
        return self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def nav_state(self):
        return self.status.nav_state

    def drone_xyz(self):
        return [self.pos.x, self.pos.y, self.pos.z]

    def set_state(self, state):
        self.state = state
        self.ticks = 0

    def command(self, command, p1=0.0, p2=0.0, p3=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = command
        msg.param1, msg.param2, msg.param3 = float(p1), float(p2), float(p3)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    def publish_heartbeat(self):
        msg = OffboardControlMode()
        msg.timestamp = self.now_us()
        msg.position = True
        self.mode_pub.publish(msg)

    def publish_setpoint(self, velocity=(0.0, 0.0, 0.0), yawspeed=0.0):
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [float(v) for v in self.target]
        msg.velocity = [float(v) for v in velocity]   # feed-forward
        msg.acceleration = [math.nan] * 3
        msg.jerk = [math.nan] * 3
        msg.yaw = float(self.yaw)
        msg.yawspeed = float(yawspeed)
        self.sp_pub.publish(msg)

    def hold_here(self):
        self.target = self.drone_xyz()
        self.yaw = self.pos.heading

    # ------------------------------------------------------------- main loop
    def loop(self):
        self.ticks += 1
        if self.pos is None or self.status is None:
            if self.ticks == RATE * 5:
                self.get_logger().warn(
                    'No PX4 telemetry yet. Is MicroXRCEAgent running?')
            return

        events = self.kb.pop_events()
        quit_requested = 'x' in events or CTRL_C in events

        # Keep the offboard heartbeat alive in every state, so PX4 never sees
        # a sudden loss of offboard signal while we are in control.
        self.publish_heartbeat()

        if self.state == 'connecting':
            if self.armed():
                self.get_logger().info('Drone is armed: taking over control')
                self.hold_here()
                self.set_state('engaging')
            else:
                self.get_logger().info('Drone is on the ground: press t to take off')
                self.set_state('ground')
            print(HELP, flush=True)

        elif self.state == 'ground':
            if quit_requested:
                self.done = True
            elif 't' in events:
                self.hold_here()
                self.target[2] -= TAKEOFF_ALT
                self.get_logger().info(f'Taking off to {TAKEOFF_ALT} m')
                self.set_state('engaging')

        elif self.state == 'engaging':
            # PX4 only accepts offboard once setpoints are already streaming.
            self.publish_setpoint()
            in_offboard = self.nav_state() == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            if quit_requested:
                self.set_state('quitting')
            elif self.armed() and in_offboard:
                self.get_logger().info('OFFBOARD active: you have control')
                self.set_state('flying')
            elif self.ticks >= RATE and self.ticks % int(RATE) == 0:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)  # offboard
                if not self.armed():
                    self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
                if self.ticks >= RATE * 5:
                    self.get_logger().warn(
                        'PX4 has not accepted offboard/arm yet. Check the PX4 '
                        'console (no GCS? open QGroundControl)')

        elif self.state == 'flying':
            if self.nav_state() != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.get_logger().warn(
                    f'PX4 left offboard mode (nav_state={self.nav_state()}), '
                    'teleop stopped')
                self.done = True
                return
            if quit_requested:
                self.set_state('quitting')
                return
            if 'l' in events:
                self.get_logger().info('Landing')
                self.set_state('landing')
                return
            self.fly()

        elif self.state == 'landing':
            self.publish_setpoint()
            if self.nav_state() == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self.get_logger().info('PX4 is landing, exiting teleop')
                self.done = True
            elif self.ticks % int(RATE) == 1:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

        elif self.state == 'quitting':
            if not self.armed():
                self.done = True
                return
            self.publish_setpoint()
            if self.nav_state() == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER:
                self.get_logger().info('Drone is hovering in Hold mode, exiting teleop')
                self.done = True
            elif self.ticks % int(RATE) == 1:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 4, 3)  # auto, loiter

    def fly(self):
        dt = 1.0 / RATE
        fwd = right = up = yaw_dir = 0
        for key in self.kb.held():
            f, r, u, y = MOVE_KEYS[key]
            fwd, right, up, yaw_dir = fwd + f, right + r, up + u, yaw_dir + y
        fwd, right, up, yaw_dir = (clip(v, 1) for v in (fwd, right, up, yaw_dir))

        yawspeed = yaw_dir * YAW_RATE
        self.yaw = wrap_pi(self.yaw + yawspeed * dt)

        # Body-frame keys -> NED velocity, using the commanded heading.
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        v_north = H_SPEED * (fwd * c - right * s)
        v_east = H_SPEED * (fwd * s + right * c)
        v_down = -V_SPEED * up

        old = list(self.target)
        new = [old[0] + v_north * dt, old[1] + v_east * dt, old[2] + v_down * dt]
        if v_down > 0:  # descending: stop at MIN_ALT
            new[2] = min(new[2], max(old[2], -MIN_ALT))

        if fwd or right or up:
            # Don't let the target run away if the drone can't keep up.
            drone = self.drone_xyz()
            offset = [n - d for n, d in zip(new, drone)]
            dist = math.hypot(*offset)
            if dist > MAX_LEAD:
                new = [d + o * MAX_LEAD / dist for d, o in zip(drone, offset)]

        self.target = new
        velocity = [clip((n - o) / dt, lim) for n, o, lim in
                    zip(new, old, (H_SPEED, H_SPEED, V_SPEED))]
        self.publish_setpoint(velocity, yawspeed)


def main():
    if not sys.stdin.isatty():
        sys.exit('keyboard_teleop needs an interactive terminal')
    keyboard = Keyboard()
    rclpy.init()
    node = Teleop(keyboard)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        keyboard.restore()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
