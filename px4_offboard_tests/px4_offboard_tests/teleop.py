#!/usr/bin/env python3
"""cmd_vel teleoperation for PX4 Offboard over uXRCE-DDS.

Flies PX4 in Offboard mode from geometry_msgs/Twist (or TwistStamped) velocity commands,
for example from teleop_twist_keyboard or twist_keys. For PX4 SITL v1.17 (px4_msgs
release/1.17); the YAML holds the topic names.

cmd_vel is in the drone's body frame, ROS convention (REP 103, FLU):
    linear.x   forward          linear.y   left          linear.z   up      (m/s)
    angular.z  yaw rate, counter-clockwise seen from above                  (rad/s)
angular.x and angular.y are ignored: a multicopter tilts to accelerate, so it cannot fly a
roll or pitch rate of its own while it follows a velocity. That leaves 4 of the 6 axes.

The node never arms, takes off, changes mode or lands. Take off with QGC, then
switch PX4 to Offboard: the drone first holds where it is, then follows cmd_vel. Switch to
any other mode (Hold, Position, Land) to take control back.

- The Offboard heartbeat is streamed whenever PX4 telemetry is fresh, so PX4 accepts a
  switch to Offboard. TrajectorySetpoint is sent only while PX4 is armed and in Offboard, so
  it never competes with PX4's own modes (Land, Hold, Position).
- Per axis group (horizontal, vertical, yaw): a non-zero command flies that velocity, clamped
  to the speed limits and ramped by the acceleration limits. A zero command, or none for
  cmd_vel.timeout_s, brakes to a stop and then holds the position, altitude or heading.
- Commands that arrived before PX4 entered Offboard are ignored.
- If PX4 telemetry stops or the position estimate becomes invalid, everything stops being
  sent, so PX4 leaves Offboard after COM_OF_LOSS_T.

    ros2 launch px4_offboard_tests teleop.launch.py [config:=...] [dry_run:=true]
    ros2 run px4_offboard_tests teleop [--config my.yaml] [--dry-run]   # default config/teleop_sitl.yaml
"""

import argparse
import math
import os
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleLocalPosition, VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

DEFAULT_CONFIG = os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', 'teleop_sitl.yaml')

# VehicleStatus.nav_state values, for log messages.
MODE_NAMES = {
    0: 'Manual', 1: 'Altitude', 2: 'Position', 3: 'Mission', 4: 'Hold', 5: 'Return',
    10: 'Acro', 12: 'Descend', 13: 'Termination', 14: 'Offboard', 15: 'Stabilized',
    17: 'Takeoff', 18: 'Land', 19: 'Follow target', 20: 'Precision land', 21: 'Orbit',
}

NAN3 = [math.nan, math.nan, math.nan]


class Config:
    """Reads the YAML file. Every key is required; a missing key stops the script."""

    def __init__(self, path: str):
        self.path = path
        try:
            with open(path, encoding='utf-8') as f:
                self._raw = yaml.safe_load(f) or {}
        except OSError as exc:
            raise SystemExit(f'Cannot read config {path}: {exc}')

        self.topic_offboard_control_mode = str(self._get('px4_topics', 'offboard_control_mode'))
        self.topic_trajectory_setpoint = str(self._get('px4_topics', 'trajectory_setpoint'))
        self.topic_vehicle_local_position = str(self._get('px4_topics', 'vehicle_local_position'))
        self.topic_vehicle_status = str(self._get('px4_topics', 'vehicle_status'))

        self.cmd_vel_topic = str(self._get('cmd_vel', 'topic'))
        self.cmd_vel_stamped = self._flag('cmd_vel', 'stamped')
        self.cmd_timeout_s = self._positive('cmd_vel', 'timeout_s')
        self.deadband = self._not_negative('cmd_vel', 'deadband')

        self.rate_hz = self._positive('rate_hz')
        self.max_speed_xy = self._positive('limits', 'max_speed_xy_mps')
        self.max_speed_z = self._positive('limits', 'max_speed_z_mps')
        self.max_yaw_rate = self._positive('limits', 'max_yaw_rate_radps')
        self.max_accel_xy = self._positive('limits', 'max_accel_xy_mps2')
        self.max_accel_z = self._positive('limits', 'max_accel_z_mps2')

        self.hold_below_speed_xy = self._positive('hold', 'below_speed_xy_mps')
        self.hold_below_speed_z = self._positive('hold', 'below_speed_z_mps')
        self.hold_brake_timeout_s = self._positive('hold', 'brake_timeout_s')

        self.timeout_telemetry_s = self._positive('timeouts_s', 'telemetry')

    def _get(self, *keys):
        node = self._raw
        for key in keys:
            if not isinstance(node, dict) or key not in node:
                raise SystemExit(f'{self.path}: missing key "{".".join(keys)}"')
            node = node[key]
        return node

    def _positive(self, *keys) -> float:
        value = float(self._get(*keys))
        if not value > 0.0:
            raise SystemExit(f'{self.path}: "{".".join(keys)}" must be > 0, got {value}')
        return value

    def _not_negative(self, *keys) -> float:
        value = float(self._get(*keys))
        if not value >= 0.0:
            raise SystemExit(f'{self.path}: "{".".join(keys)}" must be >= 0, got {value}')
        return value

    def _flag(self, *keys) -> bool:
        value = self._get(*keys)
        if not isinstance(value, bool):
            raise SystemExit(f'{self.path}: "{".".join(keys)}" must be true or false, got {value!r}')
        return value


def ramp(current, target, max_step):
    """Moves the vector `current` toward `target` by at most `max_step` (Euclidean)."""
    delta = [t - c for c, t in zip(current, target)]
    dist = math.sqrt(sum(d * d for d in delta))
    if dist <= max_step:
        return list(target)
    return [c + d * max_step / dist for c, d in zip(current, delta)]


class Teleop(Node):

    def __init__(self, cfg: Config, dry_run: bool):
        super().__init__('px4_teleop')
        self.cfg = cfg
        self.dry_run = dry_run
        self.dt = 1.0 / cfg.rate_hz

        px4_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        # Best effort matches both reliable publishers (teleop_twist_keyboard, ros2 topic pub)
        # and best-effort ones; only the latest command matters.
        cmd_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)

        self.create_subscription(VehicleLocalPosition, cfg.topic_vehicle_local_position,
                                 self._on_local_position, px4_qos)
        self.create_subscription(VehicleStatus, cfg.topic_vehicle_status, self._on_status, px4_qos)
        self.create_subscription(TwistStamped if cfg.cmd_vel_stamped else Twist,
                                 cfg.cmd_vel_topic, self._on_cmd_vel, cmd_qos)
        if not dry_run:
            self.offboard_pub = self.create_publisher(
                OffboardControlMode, cfg.topic_offboard_control_mode, px4_qos)
            self.setpoint_pub = self.create_publisher(
                TrajectorySetpoint, cfg.topic_trajectory_setpoint, px4_qos)

        self.lpos: VehicleLocalPosition | None = None
        self.lpos_time = 0.0
        self.status: VehicleStatus | None = None
        self.status_time = 0.0
        self.cmd: tuple | None = None        # body frame (vx, vy, vz, wz) after deadband
        self.cmd_time = 0.0
        self.cmd_active = False              # for the "stopped" log message
        self.warned_angular = False
        self.last_dry_run_log = None

        self.streaming = False               # heartbeat is being sent
        self.in_control = False              # setpoints are being sent (armed + Offboard)
        self.control_start = 0.0

        # Per axis group: 'move' (flying a velocity), 'brake' (ramping to 0), 'hold'
        self.xy_mode = 'hold'
        self.v_xy = [0.0, 0.0]               # NED velocity sent, m/s
        self.xy_brake_start = 0.0
        self.hold_xy = (0.0, 0.0)
        self.z_mode = 'hold'
        self.v_z = 0.0
        self.z_brake_start = 0.0
        self.hold_z = 0.0
        self.yaw_mode = 'hold'
        self.yawspeed = 0.0
        self.hold_yaw = 0.0

        self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'Config {cfg.path}' + (' (dry run: nothing will be sent to PX4)' if dry_run else ''))
        self.get_logger().info(
            f'cmd_vel topic {cfg.cmd_vel_topic} ({"TwistStamped" if cfg.cmd_vel_stamped else "Twist"}), '
            f'limits {cfg.max_speed_xy} m/s horizontal, {cfg.max_speed_z} m/s vertical, '
            f'{cfg.max_yaw_rate} rad/s yaw')
        self.get_logger().info('Waiting for PX4 telemetry')

    # ---------------------------------------------------------------- inputs

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_local_position(self, msg: VehicleLocalPosition) -> None:
        self.lpos = msg
        self.lpos_time = self._now()

    def _on_status(self, msg: VehicleStatus) -> None:
        self.status = msg
        self.status_time = self._now()

    def _on_cmd_vel(self, msg) -> None:
        twist = msg.twist if self.cfg.cmd_vel_stamped else msg
        values = [twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.z]
        if not all(math.isfinite(v) for v in values):
            self.get_logger().warn('cmd_vel with NaN or inf ignored', throttle_duration_sec=2.0)
            return
        if not self.warned_angular and (twist.angular.x != 0.0 or twist.angular.y != 0.0):
            self.warned_angular = True
            self.get_logger().warn('cmd_vel angular.x / angular.y are ignored: a multicopter '
                                   'tilts to accelerate, so roll and pitch are not separate axes')
        db = self.cfg.deadband
        self.cmd = tuple(0.0 if abs(v) <= db else v for v in values)
        self.cmd_time = self._now()

    def _telemetry_fresh(self, now: float) -> bool:
        limit = self.cfg.timeout_telemetry_s
        return (self.lpos is not None and self.status is not None
                and now - self.lpos_time <= limit and now - self.status_time <= limit)

    def _estimate_valid(self) -> bool:
        lp = self.lpos
        return (lp.xy_valid and lp.z_valid and lp.v_xy_valid and lp.v_z_valid
                and all(math.isfinite(v) for v in (lp.x, lp.y, lp.z, lp.vx, lp.vy, lp.vz, lp.heading)))

    def _armed_offboard(self) -> bool:
        return (self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def _mode(self) -> str:
        return MODE_NAMES.get(self.status.nav_state, f'nav_state {self.status.nav_state}')

    def _target_ned(self, now: float):
        """The current command as (vN, vE, vD, yawspeed), clamped; zeros if there is none."""
        fresh = (self.cmd is not None and now - self.cmd_time <= self.cfg.cmd_timeout_s
                 and (self.dry_run or self.cmd_time >= self.control_start))
        moving = fresh and any(v != 0.0 for v in self.cmd)
        if self.cmd_active and not moving:
            self.get_logger().info('cmd_vel stopped or zero: braking, then holding')
        elif moving and not self.cmd_active:
            self.get_logger().info('cmd_vel active')
        self.cmd_active = moving
        if not moving:
            return 0.0, 0.0, 0.0, 0.0

        vx, vy, vz, wz = self.cmd
        speed = math.hypot(vx, vy)
        if speed > self.cfg.max_speed_xy:
            vx, vy = vx * self.cfg.max_speed_xy / speed, vy * self.cfg.max_speed_xy / speed
        vz = max(-self.cfg.max_speed_z, min(self.cfg.max_speed_z, vz))
        wz = max(-self.cfg.max_yaw_rate, min(self.cfg.max_yaw_rate, wz))

        # Body FLU -> local NED at the current heading (yaw from north, clockwise).
        psi = self.lpos.heading
        v_north = vx * math.cos(psi) + vy * math.sin(psi)
        v_east = vx * math.sin(psi) - vy * math.cos(psi)
        return v_north, v_east, -vz, -wz

    # --------------------------------------------------------------- control

    def _take_control(self, now: float) -> None:
        """PX4 just entered Offboard: brake from the current velocity, hold the heading."""
        lp = self.lpos
        self.control_start = now
        self.cmd_active = False
        self.v_xy = [lp.vx, lp.vy]
        self.xy_mode, self.xy_brake_start = 'brake', now
        self.v_z = lp.vz
        self.z_mode, self.z_brake_start = 'brake', now
        self.yaw_mode, self.hold_yaw = 'hold', lp.heading

    def _step(self, target, now: float) -> None:
        cfg, lp = self.cfg, self.lpos
        t_north, t_east, t_down, t_yawspeed = target

        # Horizontal
        if t_north != 0.0 or t_east != 0.0:
            if self.xy_mode == 'hold':
                self.v_xy = [lp.vx, lp.vy]
            self.xy_mode = 'move'
            self.v_xy = ramp(self.v_xy, [t_north, t_east], cfg.max_accel_xy * self.dt)
        else:
            if self.xy_mode == 'move':
                self.xy_mode, self.xy_brake_start = 'brake', now
            if self.xy_mode == 'brake':
                self.v_xy = ramp(self.v_xy, [0.0, 0.0], cfg.max_accel_xy * self.dt)
                slow = math.hypot(lp.vx, lp.vy) < cfg.hold_below_speed_xy
                if self.v_xy == [0.0, 0.0] and (slow or now - self.xy_brake_start > cfg.hold_brake_timeout_s):
                    self.xy_mode, self.hold_xy = 'hold', (lp.x, lp.y)

        # Vertical
        if t_down != 0.0:
            if self.z_mode == 'hold':
                self.v_z = lp.vz
            self.z_mode = 'move'
            self.v_z = ramp([self.v_z], [t_down], cfg.max_accel_z * self.dt)[0]
        else:
            if self.z_mode == 'move':
                self.z_mode, self.z_brake_start = 'brake', now
            if self.z_mode == 'brake':
                self.v_z = ramp([self.v_z], [0.0], cfg.max_accel_z * self.dt)[0]
                slow = abs(lp.vz) < cfg.hold_below_speed_z
                if self.v_z == 0.0 and (slow or now - self.z_brake_start > cfg.hold_brake_timeout_s):
                    self.z_mode, self.hold_z = 'hold', lp.z

        # Yaw: PX4 brakes the yaw rate itself; the heading is held from the moment the
        # command stops.
        if t_yawspeed != 0.0:
            self.yaw_mode, self.yawspeed = 'move', t_yawspeed
        elif self.yaw_mode == 'move':
            self.yaw_mode, self.hold_yaw = 'hold', lp.heading

    # --------------------------------------------------------------- outputs

    def _now_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def _send_heartbeat(self) -> None:
        msg = OffboardControlMode()
        msg.timestamp = self._now_us()
        msg.position = True
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_pub.publish(msg)

    def _send_setpoint(self) -> None:
        position = list(NAN3)
        velocity = list(NAN3)
        if self.xy_mode == 'hold':
            position[0], position[1] = self.hold_xy
        else:
            velocity[0], velocity[1] = self.v_xy
        if self.z_mode == 'hold':
            position[2] = self.hold_z
        else:
            velocity[2] = self.v_z

        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [float(v) for v in position]
        msg.velocity = [float(v) for v in velocity]
        msg.acceleration = list(NAN3)
        msg.jerk = list(NAN3)
        if self.yaw_mode == 'hold':
            msg.yaw, msg.yawspeed = float(self.hold_yaw), math.nan
        else:
            msg.yaw, msg.yawspeed = math.nan, float(self.yawspeed)
        self.setpoint_pub.publish(msg)

    def _stop_streaming(self, reason: str) -> None:
        if self.streaming:
            text = f'{reason} Stopped sending to PX4.'
            if self.in_control:
                text += ' PX4 leaves Offboard after COM_OF_LOSS_T. Take over in QGC.'
            self.get_logger().error(text)
        self.streaming = False
        self.in_control = False

    # ------------------------------------------------------------------ loop

    def _tick(self) -> None:
        now = self._now()
        if not self._telemetry_fresh(now):
            if self.streaming:
                self._stop_streaming('Lost PX4 telemetry.')
            else:
                self.get_logger().info('Waiting for PX4 telemetry', throttle_duration_sec=5.0)
            return
        if not self._estimate_valid():
            if self.streaming:
                self._stop_streaming('PX4 position or velocity estimate is invalid.')
            else:
                self.get_logger().warn('Waiting for a valid PX4 position and velocity estimate',
                                       throttle_duration_sec=5.0)
            return

        if self.dry_run:
            self._log_dry_run(self._target_ned(now))
            return

        if not self.streaming:
            self.streaming = True
            self.get_logger().info(
                f'PX4 telemetry OK (mode {self._mode()}). Streaming the Offboard heartbeat: '
                'switch PX4 to Offboard to fly with cmd_vel.')
        self._send_heartbeat()

        if not self._armed_offboard():
            if self.in_control:
                self.in_control = False
                self.get_logger().info(
                    f'PX4 left Offboard (now {self._mode()}, '
                    f'armed={self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED}). '
                    'Not sending setpoints; switch back to Offboard to use cmd_vel again.')
            return

        if not self.in_control:
            self.in_control = True
            self._take_control(now)
            lp = self.lpos
            self.get_logger().info(
                f'PX4 in Offboard: braking and holding at N {lp.x:.2f} E {lp.y:.2f} '
                f'D {lp.z:.2f} m, heading {math.degrees(lp.heading):.0f} deg. cmd_vel now flies the drone.')
        self._step(self._target_ned(now), now)
        self._send_setpoint()

    def _log_dry_run(self, target) -> None:
        rounded = tuple(round(v, 2) for v in target)
        if rounded == self.last_dry_run_log:
            return
        self.last_dry_run_log = rounded
        self.get_logger().info(
            f'[dry run] heading {math.degrees(self.lpos.heading):.0f} deg, PX4 mode {self._mode()}: '
            f'would fly vN {rounded[0]:+.2f} vE {rounded[1]:+.2f} vD {rounded[2]:+.2f} m/s, '
            f'yaw rate {rounded[3]:+.2f} rad/s (NED, + = clockwise)')


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='cmd_vel teleoperation for PX4 Offboard.')
    parser.add_argument('--config', default=DEFAULT_CONFIG, help='YAML settings file')
    parser.add_argument('--dry-run', action='store_true',
                        help='log the converted commands, send nothing to PX4')
    args, ros_args = parser.parse_known_args(argv)

    cfg = Config(args.config)
    rclpy.init(args=ros_args)
    node = Teleop(cfg, args.dry_run)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if node.in_control:
            print('teleop stopped while PX4 was in Offboard: PX4 leaves Offboard after '
                  'COM_OF_LOSS_T. Take over in QGC.',
                  file=sys.stderr)
        else:
            print('teleop stopped.', file=sys.stderr)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
