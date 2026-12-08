#!/usr/bin/env python3
"""PX4 hover-and-move test over uXRCE-DDS: take off, hold, fly the waypoints given on the command line, land at
the last one, then stop sending.

For PX4 SITL v1.17 with px4_msgs release/1.17.

This node sends Offboard setpoints only while PX4 is armed and in Offboard mode. As soon as PX4
leaves Offboard (its own Land, a mode change in QGC, a failsafe) the node stops publishing, so
PX4's other modes never compete with this node's setpoints.

The waypoints come from the command line, one --waypoint FORWARD RIGHT (metres) per point, flown in order:
FORWARD along the heading the drone had on the ground at the start, RIGHT of it, both from the take-off
point. The heading stays at the start heading throughout. Everything else (altitude, speeds, the largest
allowed distance, timeouts) is in the YAML file (default: this package's config/hover_and_move_sitl.yaml).

    ros2 run px4_offboard_tests hover_and_move --waypoint 0.5 0                              # 0.5 m forward
    ros2 run px4_offboard_tests hover_and_move -w 0.5 0 -w 0 0                               # there and back
    ros2 run px4_offboard_tests hover_and_move -w 0.5 0 -w 0.5 0.5 -w 0 0.5 -w 0 0           # square
    ... --config my.yaml   another settings file
    ... --dry-run          checks telemetry and prints the waypoints in local NED; sends nothing
"""

import argparse
import math
import os
import sys

import rclpy
import yaml
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def default_config() -> str:
    """This package's config/hover_and_move_sitl.yaml, when no --config is given."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', 'hover_and_move_sitl.yaml')
    except PackageNotFoundError:
        raise SystemExit('px4_offboard_tests is not installed here: give the settings file with --config <yaml>')


# VehicleStatus.nav_state values, for log messages.
MODE_NAMES = {
    0: 'Manual', 1: 'Altitude', 2: 'Position', 3: 'Mission', 4: 'Hold', 5: 'Return',
    10: 'Acro', 12: 'Descend', 13: 'Termination', 14: 'Offboard', 15: 'Stabilized',
    17: 'Takeoff', 18: 'Land', 19: 'Follow target', 20: 'Precision land', 21: 'Orbit',
}

FLYING_PHASES = ('takeoff', 'hold', 'move', 'waypoint_hold', 'land_request')
AIRBORNE_OFFBOARD_PHASES = ('takeoff', 'hold', 'move', 'waypoint_hold')  # must stay armed + Offboard


class Config:
    """Reads the YAML file (every key is required; a missing key stops the script) and checks the waypoints
    from the command line against it."""

    def __init__(self, path: str, waypoints: list):
        self.path = path
        try:
            with open(path, encoding='utf-8') as f:
                self._raw = yaml.safe_load(f) or {}
        except OSError as exc:
            raise SystemExit(f'Cannot read config {path}: {exc}')

        self.topic_offboard_control_mode = str(self._get('px4_topics', 'offboard_control_mode'))
        self.topic_trajectory_setpoint = str(self._get('px4_topics', 'trajectory_setpoint'))
        self.topic_vehicle_command = str(self._get('px4_topics', 'vehicle_command'))
        self.topic_vehicle_local_position = str(self._get('px4_topics', 'vehicle_local_position'))
        self.topic_vehicle_status = str(self._get('px4_topics', 'vehicle_status'))
        self.target_system = int(self._get('target_system'))
        self.rate_hz = self._positive('rate_hz')
        self.takeoff_altitude_m = self._positive('takeoff_altitude_m')
        self.climb_speed_mps = self._positive('climb_speed_mps')
        self.altitude_tolerance_m = self._positive('altitude_tolerance_m')
        self.hold_s = self._positive('hold_s')
        self.waypoints = [(float(f), float(r)) for f, r in waypoints]  # [(forward, right)] in metres
        if not self.waypoints:
            raise SystemExit('Give at least one --waypoint FORWARD RIGHT')
        self.move_speed_mps = self._positive('move_speed_mps')
        self.waypoint_tolerance_m = self._positive('waypoint_tolerance_m')
        self.waypoint_hold_s = self._positive('waypoint_hold_s')
        self.max_distance_m = self._positive('max_distance_m')
        self.stream_before_arm_s = self._positive('stream_before_arm_s')
        self.timeout_arm_and_offboard_s = self._positive('timeouts_s', 'arm_and_offboard')
        self.timeout_takeoff_s = self._positive('timeouts_s', 'takeoff')
        self.timeout_land_accepted_s = self._positive('timeouts_s', 'land_accepted')
        self.timeout_disarm_after_land_s = self._positive('timeouts_s', 'disarm_after_land')
        self.timeout_telemetry_s = self._positive('timeouts_s', 'telemetry')
        self.timeout_waypoint_s = self._positive('timeouts_s', 'waypoint')
        self._check_path()

    def _get(self, *keys):
        node = self._raw
        for key in keys:
            if not isinstance(node, dict) or key not in node:
                raise SystemExit(f'{self.path}: missing key "{".".join(keys)}"')
            node = node[key]
        return node

    def _check_path(self) -> None:
        """Every waypoint within max_distance_m of the take-off point, every leg flyable within timeouts_s.waypoint."""
        previous = (0.0, 0.0)
        for i, (forward, right) in enumerate(self.waypoints):
            distance = math.hypot(forward, right)
            if distance > self.max_distance_m:
                raise SystemExit(f'waypoint {i + 1} ({forward:g}, {right:g}) is {distance:.2f} m from the take-off '
                                 f'point, more than max_distance_m ({self.max_distance_m:.2f}) in {self.path}')
            leg_s = math.hypot(forward - previous[0], right - previous[1]) / self.move_speed_mps
            if leg_s >= self.timeout_waypoint_s:
                raise SystemExit(f'the leg to waypoint {i + 1} takes {leg_s:.1f} s at move_speed_mps, not less than '
                                 f'timeouts_s.waypoint ({self.timeout_waypoint_s:.1f}) in {self.path}')
            previous = (forward, right)

    def _positive(self, *keys) -> float:
        value = float(self._get(*keys))
        if not value > 0.0:
            raise SystemExit(f'{self.path}: "{".".join(keys)}" must be > 0, got {value}')
        return value


class HoverAndMove(Node):

    def __init__(self, cfg: Config, dry_run: bool):
        super().__init__('hover_and_move')
        self.cfg = cfg
        self.dry_run = dry_run

        px4_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(VehicleLocalPosition, cfg.topic_vehicle_local_position,
                                 self._on_local_position, px4_qos)
        self.create_subscription(VehicleStatus, cfg.topic_vehicle_status,
                                 self._on_status, px4_qos)
        if not dry_run:
            self.offboard_pub = self.create_publisher(
                OffboardControlMode, cfg.topic_offboard_control_mode, px4_qos)
            self.setpoint_pub = self.create_publisher(
                TrajectorySetpoint, cfg.topic_trajectory_setpoint, px4_qos)
            self.command_pub = self.create_publisher(
                VehicleCommand, cfg.topic_vehicle_command, px4_qos)

        self.lpos: VehicleLocalPosition | None = None
        self.lpos_time = 0.0
        self.status: VehicleStatus | None = None
        self.status_time = 0.0

        self.phase = 'wait_telemetry'
        self.phase_start = self._now()
        self.origin = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.target_z = 0.0
        self.commanded_z = 0.0
        self.hold_z = 0.0
        self.max_drift = 0.0
        self.targets: list = []          # waypoints in local NED (x north, y east), from the origin and heading
        self.wp_index = 0
        self.setpoint_xy = (0.0, 0.0)    # the horizontal position setpoint sent with every setpoint
        self.last_land_cmd: float | None = None

        self.done = False
        self.exit_code = 0
        self.timer = self.create_timer(1.0 / cfg.rate_hz, self._tick)
        self.get_logger().info(
            f'Config {cfg.path}' + (' (dry run: nothing will be sent to PX4)' if dry_run else ''))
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

    def _telemetry_fresh(self, now: float) -> bool:
        limit = self.cfg.timeout_telemetry_s
        return (self.lpos is not None and self.status is not None
                and now - self.lpos_time <= limit and now - self.status_time <= limit)

    def _armed(self) -> bool:
        return self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def _in_offboard(self) -> bool:
        return self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def _mode(self) -> str:
        return MODE_NAMES.get(self.status.nav_state, f'nav_state {self.status.nav_state}')

    def is_flying_phase(self) -> bool:
        return self.phase in FLYING_PHASES

    # --------------------------------------------------------------- outputs

    def _now_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def _send_heartbeat(self) -> None:
        msg = OffboardControlMode()
        msg.timestamp = self._now_us()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_pub.publish(msg)

    def _send_position(self, z: float) -> None:
        """Position setpoint at setpoint_xy (the origin until the path starts), heading held at the start heading."""
        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [float(self.setpoint_xy[0]), float(self.setpoint_xy[1]), float(z)]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.jerk = [math.nan, math.nan, math.nan]
        msg.yaw = float(self.yaw)
        msg.yawspeed = math.nan
        self.setpoint_pub.publish(msg)

    def _send_command(self, command: int, param1: float = 0.0, param2: float = 0.0) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = self.cfg.target_system
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    # ----------------------------------------------------------------- flow

    def _enter(self, phase: str) -> None:
        self.phase = phase
        self.phase_start = self._now()

    def _finish(self, text: str, error: bool = False) -> None:
        """Stop for good: the timer is cancelled, so nothing more is sent."""
        if error:
            self.get_logger().error(text)
            self.exit_code = 1
        else:
            self.get_logger().info(text)
        self.timer.cancel()
        self.done = True

    def _tick(self) -> None:
        if self.done:
            return
        now = self._now()
        elapsed = now - self.phase_start

        if self.phase == 'wait_telemetry':
            self._wait_telemetry()
            return

        if not self._telemetry_fresh(now):
            if self.is_flying_phase():
                self._finish('Lost PX4 telemetry. Stopped sending; PX4 leaves Offboard after '
                             'COM_OF_LOSS_T. Take over in QGC (Land).', error=True)
            elif self.phase == 'wait_disarm':
                self._finish('Lost PX4 telemetry while PX4 was landing on its own. Nothing is being '
                             'sent. Disarm from QGC if PX4 does not.', error=True)
            else:
                self._finish('Lost PX4 telemetry. Stopped.', error=True)
            return

        armed, offboard = self._armed(), self._in_offboard()

        if self.phase == 'stream':
            # PX4 only accepts Offboard once setpoints have been streaming for a while.
            self._send_heartbeat()
            self._send_position(self.origin[2])
            if elapsed >= self.cfg.stream_before_arm_s:
                self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info('Requested Offboard mode and arm')
                self._enter('wait_offboard')
            return

        if self.phase == 'wait_offboard':
            self._send_heartbeat()
            self._send_position(self.origin[2])
            if armed and offboard:
                self.commanded_z = self.origin[2]
                self.get_logger().info(
                    f'PX4 armed and in Offboard; climbing to {self.cfg.takeoff_altitude_m:.2f} m '
                    f'at {self.cfg.climb_speed_mps:.2f} m/s')
                self._enter('takeoff')
            elif elapsed > self.cfg.timeout_arm_and_offboard_s:
                if armed:
                    self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
                self._finish(
                    f'PX4 did not arm and switch to Offboard within '
                    f'{self.cfg.timeout_arm_and_offboard_s:.1f} s (armed={armed}, mode={self._mode()}). '
                    'Check the QGC messages for the reason.', error=True)
            return

        if self.phase in AIRBORNE_OFFBOARD_PHASES and not (armed and offboard):
            self._finish(
                f'PX4 left Offboard (now {self._mode()}, armed={armed}): QGC or a failsafe '
                'has control. Stopped sending setpoints.', error=True)
            return

        if self.phase == 'takeoff':
            step = self.cfg.climb_speed_mps / self.cfg.rate_hz
            self.commanded_z = max(self.target_z, self.commanded_z - step)  # NED: up is negative
            self._send_heartbeat()
            self._send_position(self.commanded_z)
            if abs(self.lpos.z - self.target_z) <= self.cfg.altitude_tolerance_m:
                self.hold_z = self.target_z
                self.max_drift = 0.0
                self.get_logger().info(
                    f'Reached {self.cfg.takeoff_altitude_m:.2f} m; holding for {self.cfg.hold_s:.1f} s')
                self._enter('hold')
            elif elapsed > self.cfg.timeout_takeoff_s:
                self.hold_z = self.commanded_z
                self.get_logger().warn(
                    f'Altitude not reached within {self.cfg.timeout_takeoff_s:.1f} s; landing')
                self.last_land_cmd = None
                self._enter('land_request')
            return

        if self.phase == 'hold':
            self._send_heartbeat()
            self._send_position(self.hold_z)
            drift = math.hypot(self.lpos.x - self.origin[0], self.lpos.y - self.origin[1])
            self.max_drift = max(self.max_drift, drift)
            if elapsed >= self.cfg.hold_s:
                self.get_logger().info(f'Hold done (largest horizontal drift {self.max_drift:.2f} m)')
                self._start_waypoint(0)
            return

        if self.phase == 'move':
            # The setpoint moves towards the waypoint at move_speed_mps; the altitude stays at hold_z
            n = self.wp_index + 1
            tx, ty = self.targets[self.wp_index]
            sx, sy = self.setpoint_xy
            gap = math.hypot(tx - sx, ty - sy)
            step = self.cfg.move_speed_mps / self.cfg.rate_hz
            if gap <= step:
                self.setpoint_xy = (tx, ty)
            else:
                self.setpoint_xy = (sx + (tx - sx) * step / gap, sy + (ty - sy) * step / gap)
            self._send_heartbeat()
            self._send_position(self.hold_z)
            error = math.hypot(self.lpos.x - tx, self.lpos.y - ty)
            if self.setpoint_xy == (tx, ty) and error <= self.cfg.waypoint_tolerance_m:
                self.max_drift = 0.0
                self.get_logger().info(
                    f'Reached waypoint {n} (error {error:.2f} m); holding for {self.cfg.waypoint_hold_s:.1f} s')
                self._enter('waypoint_hold')
            elif elapsed > self.cfg.timeout_waypoint_s:
                self.get_logger().warn(
                    f'Waypoint {n} not reached within {self.cfg.timeout_waypoint_s:.1f} s ({error:.2f} m away); '
                    'landing where it is')
                self.last_land_cmd = None
                self._enter('land_request')
            return

        if self.phase == 'waypoint_hold':
            n = self.wp_index + 1
            tx, ty = self.targets[self.wp_index]
            self._send_heartbeat()
            self._send_position(self.hold_z)
            self.max_drift = max(self.max_drift, math.hypot(self.lpos.x - tx, self.lpos.y - ty))
            if elapsed >= self.cfg.waypoint_hold_s:
                if n < len(self.targets):
                    self.get_logger().info(f'Waypoint {n} hold done (largest error {self.max_drift:.2f} m)')
                    self._start_waypoint(n)
                else:
                    self.get_logger().info(
                        f'Waypoint {n} hold done (largest error {self.max_drift:.2f} m); path done, requesting Land')
                    self.last_land_cmd = None
                    self._enter('land_request')
            return

        if self.phase == 'land_request':
            if not armed:
                self._finish(f'Disarmed (mode {self._mode()}). Stopped.')
                return
            if not offboard:
                # PX4 has switched mode. From here on this node sends nothing.
                if self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                    self.get_logger().info('PX4 is landing; stopped sending setpoints. Waiting for disarm.')
                    self._enter('wait_disarm')
                else:
                    self._finish(
                        f'PX4 switched to {self._mode()}, not Land: QGC or a failsafe has '
                        'control. Stopped sending setpoints.', error=True)
                return
            # Still in Offboard until PX4 acts on the Land command: keep holding, resend once a second.
            self._send_heartbeat()
            self._send_position(self.hold_z)
            if self.last_land_cmd is None or now - self.last_land_cmd >= 1.0:
                self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.last_land_cmd = now
            if elapsed > self.cfg.timeout_land_accepted_s:
                self._finish(
                    f'PX4 did not switch to Land within {self.cfg.timeout_land_accepted_s:.1f} s. '
                    'Stopped sending; PX4 leaves Offboard after COM_OF_LOSS_T. '
                    'Land it from QGC.', error=True)
            return

        if self.phase == 'wait_disarm':
            # Nothing is published in this phase; PX4's Land mode lands and disarms on its own.
            if not armed:
                self._finish('Disarmed. Hover test complete.')
            elif self.status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self._finish(
                    f'PX4 left Land (now {self._mode()}): QGC or a failsafe has control. '
                    'Nothing is being sent.', error=True)
            elif elapsed > self.cfg.timeout_disarm_after_land_s:
                self._finish(
                    f'Still armed {self.cfg.timeout_disarm_after_land_s:.0f} s after Land started. '
                    'If it is on the ground, disarm from QGC.', error=True)
            return

    def _start_waypoint(self, index: int) -> None:
        self.wp_index = index
        forward, right = self.cfg.waypoints[index]
        self.get_logger().info(
            f'Flying to waypoint {index + 1}/{len(self.targets)} ({forward:+.2f} m forward, {right:+.2f} m right) '
            f'at {self.cfg.move_speed_mps:.2f} m/s')
        self._enter('move')

    def _wait_telemetry(self) -> None:
        if self.lpos is None or self.status is None:
            self.get_logger().info(
                f'Waiting for {self.cfg.topic_vehicle_local_position} and '
                f'{self.cfg.topic_vehicle_status}', throttle_duration_sec=2.0)
            return
        if self._armed():
            self._finish('The vehicle is already armed. Start the hover test on the ground, '
                         'disarmed.', error=True)
            return
        if not (self.lpos.xy_valid and self.lpos.z_valid):
            self.get_logger().info(
                f'Waiting for a valid position estimate (xy_valid={self.lpos.xy_valid}, '
                f'z_valid={self.lpos.z_valid})', throttle_duration_sec=2.0)
            return

        p = self.lpos
        self.origin = (p.x, p.y, p.z)
        self.yaw = p.heading
        self.setpoint_xy = (p.x, p.y)
        # [forward, right] in the start heading's frame -> local NED (heading: from north, clockwise)
        c, s = math.cos(p.heading), math.sin(p.heading)
        self.targets = [(p.x + f * c - r * s, p.y + f * s + r * c) for f, r in self.cfg.waypoints]
        self.target_z = p.z - self.cfg.takeoff_altitude_m
        self.get_logger().info(
            f'Origin NED ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) m, heading {math.degrees(p.heading):.0f} deg, '
            f'mode {self._mode()}')
        self.get_logger().info(
            f'Plan: climb {self.cfg.takeoff_altitude_m:.2f} m at {self.cfg.climb_speed_mps:.2f} m/s, '
            f'hold {self.cfg.hold_s:.1f} s, then {len(self.targets)} waypoint(s) at {self.cfg.move_speed_mps:.2f} m/s, '
            f'holding {self.cfg.waypoint_hold_s:.1f} s at each, Land at the last one, wait for disarm')
        for i, ((f, r), (tx, ty)) in enumerate(zip(self.cfg.waypoints, self.targets)):
            self.get_logger().info(
                f'  waypoint {i + 1}: {f:+.2f} m forward, {r:+.2f} m right = NED ({tx:.2f}, {ty:.2f}) m')
        if self.dry_run:
            self._finish('Dry run: telemetry OK, nothing was sent to PX4.')
            return
        self._enter('stream')


def main() -> int:
    parser = argparse.ArgumentParser(
        description='PX4 hover-and-move test: take off, hold, fly the waypoints, land at the last one.')
    parser.add_argument('--config',
                        help="YAML settings file (default: this package's config/hover_and_move_sitl.yaml)")
    parser.add_argument('-w', '--waypoint', action='append', nargs=2, type=float, required=True,
                        metavar=('FORWARD', 'RIGHT'),
                        help='a point in metres from the take-off point: FORWARD along the start heading, RIGHT of '
                             'it (negative: back / left). Repeat for a path, flown in order; it lands at the last')
    parser.add_argument('--dry-run', action='store_true',
                        help='check telemetry and print the plan; send nothing to PX4')
    args, ros_args = parser.parse_known_args()
    cfg = Config(os.path.abspath(args.config or default_config()), args.waypoint)

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = HoverAndMove(cfg, args.dry_run)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.exit_code = 1
        if node.is_flying_phase():
            print('\nStopped with Ctrl-C while flying. PX4 leaves Offboard after COM_OF_LOSS_T '
                  'and applies COM_OBL_RC_ACT. Take over in QGC.',
                  file=sys.stderr)
        else:
            print('\nStopped with Ctrl-C.', file=sys.stderr)
    finally:
        code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
