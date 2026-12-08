#!/usr/bin/env python3
"""
Minimal PX4 offboard control example (PX4 v1.17, ROS 2 Jazzy).

Takes off to ALT metres, flies a square, then lands and exits.

Prerequisites (each in its own terminal):
  make px4_sitl gz_x500                 # simulator
  MicroXRCEAgent udp4 -p 8888           # PX4 <-> ROS 2 bridge
  QGroundControl (or `param set NAV_DLL_ACT 0` in the pxh shell),
  otherwise PX4 refuses to arm with "no ground control station".

Run:
  source ~/px4_sitl_ws/install/setup.bash
  python3 ~/px4_sitl_ws/src/px4_sitl_simulations/tools/examples/offboard_demo.py

Coordinates are PX4's local NED frame, relative to where the vehicle
powered up: x = north, y = east, z = DOWN (so z = -5 is 5 m up).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleLocalPosition, VehicleStatus)

ALT = 5.0
SIDE = 5.0
WAYPOINTS = [  # (north, east, down) in metres
    (0.0, 0.0, -ALT),
    (SIDE, 0.0, -ALT),
    (SIDE, SIDE, -ALT),
    (0.0, SIDE, -ALT),
    (0.0, 0.0, -ALT),
]
ACCEPT_RADIUS = 0.3  # m: how close counts as "reached"
NAN3 = [math.nan] * 3


class OffboardDemo(Node):
    def __init__(self):
        super().__init__('offboard_demo')

        self.mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.sp_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)

        # PX4 publishes best-effort, so subscribers must use sensor-data QoS.
        # Note the _v1 suffix: these messages are versioned in PX4 >= 1.16.
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.on_position, qos_profile_sensor_data)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.on_status, qos_profile_sensor_data)

        self.position = None
        self.status = None
        self.state = 'warmup'
        self.ticks = 0
        self.wp_index = 0

        self.create_timer(0.1, self.loop)  # 10 Hz; PX4 needs > 2 Hz

    # ---------------------------------------------------------------- callbacks
    def on_position(self, msg):
        self.position = msg

    def on_status(self, msg):
        self.status = msg

    # ---------------------------------------------------------------- helpers
    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def armed(self):
        return (self.status is not None and
                self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def in_offboard(self):
        return (self.status is not None and
                self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def publish_heartbeat(self):
        msg = OffboardControlMode()
        msg.timestamp = self.now_us()
        msg.position = True  # we send position setpoints
        self.mode_pub.publish(msg)

    def publish_setpoint(self, north, east, down, yaw=0.0):
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [north, east, down]
        msg.velocity = NAN3       # NaN = not used as feed-forward
        msg.acceleration = NAN3
        msg.jerk = NAN3
        msg.yaw = yaw             # radians, 0 = facing north
        msg.yawspeed = math.nan
        self.sp_pub.publish(msg)

    def command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = command
        msg.param1 = float(p1)
        msg.param2 = float(p2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    def distance_to(self, wp):
        p = self.position
        return math.dist((p.x, p.y, p.z), wp)

    # ---------------------------------------------------------------- main loop
    def loop(self):
        # The heartbeat must stream continuously, or PX4 leaves offboard mode.
        self.publish_heartbeat()
        self.ticks += 1

        if self.state == 'warmup':
            # PX4 only accepts offboard mode once setpoints are already flowing.
            self.publish_setpoint(*WAYPOINTS[0])
            if self.ticks >= 10:
                self.state = 'arming'
                self.ticks = 0

        elif self.state == 'arming':
            self.publish_setpoint(*WAYPOINTS[0])
            if self.armed() and self.in_offboard():
                self.get_logger().info('Armed in OFFBOARD, taking off')
                self.state = 'fly'
            elif self.ticks % 10 == 1:  # (re)request once a second
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)  # 6 = PX4 offboard
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
                if self.ticks > 50:
                    self.get_logger().warn(
                        'Still not armed. Check the PX4 console for the reason '
                        '(usually: no GCS -> open QGroundControl, or run '
                        '"param set NAV_DLL_ACT 0" in pxh)')

        elif self.state == 'fly':
            target = WAYPOINTS[self.wp_index]
            self.publish_setpoint(*target)
            if self.position and self.distance_to(target) < ACCEPT_RADIUS:
                self.get_logger().info(
                    f'Reached waypoint {self.wp_index}: N={target[0]} E={target[1]} '
                    f'alt={-target[2]} m')
                self.wp_index += 1
                if self.wp_index == len(WAYPOINTS):
                    self.get_logger().info('Square done, landing')
                    self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                    self.state = 'landing'

        elif self.state == 'landing':
            if not self.armed():
                self.get_logger().info('Landed and disarmed, exiting')
                raise SystemExit


def main():
    rclpy.init()
    node = OffboardDemo()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
