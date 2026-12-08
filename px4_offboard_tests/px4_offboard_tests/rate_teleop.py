#!/usr/bin/env python3
"""cmd_vel teleoperation flown with body rates + collective thrust: PX4 takes off, then teleop_twist_keyboard (or
any geometry_msgs/Twist publisher) flies the drone through the body-rate controller, PX4 lands.

    teleop_twist_keyboard --/cmd_vel--> TwistSource --Reference--> controller --rates + thrust--> supervisor --> PX4

PX4 runs only its rate loop and the mixer: the velocity, attitude and thrust come from the config's controller
(px4_cascade by default), under rate_supervisor.py's safety checks, as in rate_hover_test.

cmd_vel is in the drone's body frame, ROS convention (REP 103, FLU):
    linear.x   forward          linear.y   left          linear.z   up      (m/s)
    angular.z  yaw rate, counter-clockwise seen from above                  (rad/s)
angular.x and angular.y are ignored: a multicopter tilts to accelerate, so roll and pitch are not separate axes.

Per axis group (horizontal, vertical, yaw), as the teleop node: a non-zero command flies that velocity, clamped to
the speed limits and ramped by the acceleration limits; a zero command, or none for cmd_vel.timeout_s, brakes to
a stop and then holds the position, altitude or heading. The yaw rate ramps too (limits.max_yaw_accel_radps2). While
turning and braking a turn, the controller gets the yaw rate alone (its heading reference is the current heading, so
nothing pulls the drone back); the heading is held only once the drone has stopped turning (hold.below_yaw_rate_dps,
measured from the heading), so a turn neither jerks at its start nor recoils at its end.
Commands sent before rate control starts are ignored. Soft limits (inside the abort limits) slow down motion toward
the edge of the fence or the height band at the acceleration limits, so it stops there and a held key doesn't end
the flight.

The session ends, rate control hands back to PX4 and PX4 lands, on the first of:
    ros2 topic pub --once /rate_teleop/land std_msgs/msg/Empty      (session.land_topic)
    session.max_s after rate control started
Ctrl-C in the air: position control at the current position, then PX4 leaves Offboard after COM_OF_LOSS_T.

    ros2 launch px4_offboard_tests rate_teleop.launch.py [config:=...] [dry_run:=true | monitor:=true]
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5   # own terminal

Runs without the package too (only px4_msgs sourced), with rate_supervisor.py and rate_control.py in its folder:
    python3 rate_teleop.py --config <yaml> [--dry-run | --monitor]
"""

import argparse
import math
import os
import sys

from geometry_msgs.msg import Twist, TwistStamped
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

if __package__:
    from .rate_control import Params, Reference, load_controller, wrap_pi
    from .rate_supervisor import SupervisorConfig, run_supervisor
else:  # run as a file next to rate_supervisor.py and rate_control.py
    from rate_control import Params, Reference, load_controller, wrap_pi
    from rate_supervisor import SupervisorConfig, run_supervisor


def default_config() -> str:
    """This package's config/rate_teleop_sitl.yaml, when no --config is given (looked up only then)."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', 'rate_teleop_sitl.yaml')
    except PackageNotFoundError:
        raise SystemExit('px4_offboard_tests is not installed here: give the settings file with --config <yaml>')


def ramp(current, target, max_step):
    """Moves the vector `current` toward `target` by at most `max_step` (Euclidean)."""
    delta = [t - c for c, t in zip(current, target)]
    dist = math.sqrt(sum(d * d for d in delta))
    if dist <= max_step:
        return list(target)
    return [c + d * max_step / dist for c, d in zip(current, delta)]


YAW_RATE_FILTER_S = 0.05   # time constant of the yaw rate measured from the heading (only decides when to hold)

class TwistSource:
    """Reference source: cmd_vel velocities while commanded, brake then hold when not. See the module docstring."""

    def __init__(self, p: Params, cfg: SupervisorConfig):
        c = p.section('cmd_vel')
        self.topic = str(c.get('topic'))
        self.stamped = c.flag('stamped')
        self.timeout_s = c.positive('timeout_s')
        self.deadband = c.not_negative('deadband')

        lim = p.section('limits')
        self.max_speed_xy = lim.positive('max_speed_xy_mps')
        self.max_speed_z = lim.positive('max_speed_z_mps')
        self.max_yaw_rate = lim.positive('max_yaw_rate_radps')
        self.max_yaw_accel = lim.positive('max_yaw_accel_radps2')
        self.max_accel_xy = lim.positive('max_accel_xy_mps2')
        self.max_accel_z = lim.positive('max_accel_z_mps2')

        h = p.section('hold')
        self.hold_below_speed_xy = h.positive('below_speed_xy_mps')
        self.hold_below_speed_z = h.positive('below_speed_z_mps')
        self.hold_below_yaw_rate = math.radians(h.positive('below_yaw_rate_dps'))
        self.hold_brake_timeout_s = h.positive('brake_timeout_s')

        s = p.section('soft_limits')
        self.soft_radius = s.positive('radius_m')
        self.soft_min_height = s.positive('min_height_m')
        self.soft_max_height = s.positive('max_height_m')
        if not self.soft_radius < cfg.abort_fence_radius_m:
            s.fail(('radius_m',), 'must be below abort.fence_radius_m')
        if cfg.takeoff_altitude_m is None:   # vel_to_rates: you take off from QGC
            if not cfg.abort_min_height_m < self.soft_min_height < self.soft_max_height < cfg.abort_max_height_m:
                raise SystemExit(f'{p.path}: need abort.min_height_m < soft_limits.min_height_m '
                                 '< soft_limits.max_height_m < abort.max_height_m')
        elif not cfg.abort_min_height_m < self.soft_min_height < cfg.takeoff_altitude_m < self.soft_max_height \
                < cfg.abort_max_height_m:
            raise SystemExit(f'{p.path}: need abort.min_height_m < soft_limits.min_height_m < takeoff_altitude_m '
                             '< soft_limits.max_height_m < abort.max_height_m')

        se = p.section('session')
        self.max_s = se.positive('max_s')
        self.land_topic = str(se.get('land_topic'))

        self.takeoff_altitude = cfg.takeoff_altitude_m
        self.log = None
        self.clock = None
        self.cmd = None                  # body FLU (vx, vy, vz, wz) after the deadband
        self.cmd_time = -math.inf
        self.cmd_active = False
        self.warned_angular = False
        self.node = None
        self.publishers_checked = -math.inf   # when count_publishers last ran (cmd_vel callbacks)
        self.land_requested = False
        self.limited = set()             # soft limits acting now, for the log
        self.started = False
        self.t0 = self.last = 0.0
        self.hover = (0.0, 0.0, 0.0)
        self.center = (0.0, 0.0)         # NED xy the soft fence is around
        self.origin_z = 0.0              # NED z heights are measured from
        # Per axis group: 'move' (flying a velocity), 'brake' (ramping to 0), 'hold'
        self.xy_mode, self.v_xy, self.xy_brake_start, self.hold_xy = 'hold', [0.0, 0.0], 0.0, (0.0, 0.0)
        self.z_mode, self.v_z, self.z_brake_start, self.hold_z = 'hold', 0.0, 0.0, 0.0
        self.yaw_mode, self.yawspeed, self.hold_yaw, self.yaw_brake_start = 'hold', 0.0, 0.0, 0.0
        self.prev_heading, self.yaw_rate = None, 0.0   # the measured yaw rate, from the heading (State has no rates)

    # ---------------------------------------------------------------- inputs (supervisor node's executor)

    def attach(self, node) -> None:
        self.node = node
        self.log = node.get_logger()
        self.clock = node.get_clock()
        # Best effort matches both reliable (teleop_twist_keyboard, ros2 topic pub) and best-effort publishers
        cmd_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(TwistStamped if self.stamped else Twist, self.topic, self._on_cmd, cmd_qos)
        land_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(Empty, self.land_topic, self._on_land, land_qos)

    def _now(self) -> float:
        return self.clock.now().nanoseconds * 1e-9

    def _on_cmd(self, msg) -> None:
        twist = msg.twist if self.stamped else msg
        values = [twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.z]
        if not all(math.isfinite(v) for v in values):
            self.log.warn('cmd_vel with NaN or inf ignored', throttle_duration_sec=2.0)
            return
        if not self.warned_angular and (twist.angular.x != 0.0 or twist.angular.y != 0.0):
            self.warned_angular = True
            self.log.warn('cmd_vel angular.x / angular.y are ignored: a multicopter tilts to accelerate, so roll '
                          'and pitch are not separate axes')
        self.cmd = tuple(0.0 if abs(v) <= self.deadband else v for v in values)
        self.cmd_time = self._now()
        if self.cmd_time - self.publishers_checked >= 1.0:
            # Two keyboards (or a keyboard + another teleop) on one topic take turns: the idle one sends zeros
            # between the other's commands, so the drone brakes and starts again every message (2026-12-07)
            self.publishers_checked = self.cmd_time
            n = self.node.count_publishers(self.topic)
            if n > 1:
                self.log.warn(f'{n} publishers on {self.topic}: their commands take turns, so the drone keeps '
                              'stopping. Close the extra one (a second twist_keys?): ros2 topic info -v '
                              f'{self.topic}', throttle_duration_sec=5.0)

    def _on_land(self, _msg) -> None:
        if self.started and not self.land_requested:
            self.land_requested = True
            self.log.info(f'Land requested on {self.land_topic}')
        elif not self.started:
            self.log.warn(f'{self.land_topic} ignored: rate control has not started', throttle_duration_sec=2.0)

    # ---------------------------------------------------------------- reference source

    def describe(self, hover, yaw0) -> list:
        return [f'Teleop from {self.topic} for at most {self.max_s:.0f} s, at most {self.max_speed_xy:.2f} m/s '
                f'horizontal, {self.max_speed_z:.2f} m/s vertical, {math.degrees(self.max_yaw_rate):.0f} deg/s yaw',
                f'  soft limits: {self.soft_radius:.1f} m from the take-off point, height '
                f'{self.soft_min_height:.1f}..{self.soft_max_height:.1f} m',
                f'  end: ros2 topic pub --once {self.land_topic} std_msgs/msg/Empty']

    def start(self, now: float, hover, yaw0: float, origin=None) -> None:
        """PX4 was holding the hover point: hold it until a command comes. origin (NED): the point the soft fence
        and heights are measured from; default the take-off point below the hover point."""
        self.started = True
        self.t0 = self.last = now
        self.hover = hover
        if origin is None:
            origin = (hover[0], hover[1], hover[2] + self.takeoff_altitude)
        self.center, self.origin_z = (origin[0], origin[1]), origin[2]
        self.cmd_active = False
        self.xy_mode, self.v_xy, self.hold_xy = 'hold', [0.0, 0.0], (hover[0], hover[1])
        self.z_mode, self.v_z, self.hold_z = 'hold', 0.0, hover[2]
        self.yaw_mode, self.yawspeed, self.hold_yaw = 'hold', 0.0, yaw0
        self.prev_heading, self.yaw_rate = None, 0.0
        self.log.info('Teleop: holding the hover point; cmd_vel now flies the drone')

    def reference(self, now: float, state):
        if self.land_requested:
            return None
        if now - self.t0 >= self.max_s:
            self.log.info(f'Teleop session reached session.max_s {self.max_s:.0f} s')
            return None
        dt = min(max(now - self.last, 0.0), 0.1)
        self.last = now
        self._step(self._soft_limits(self._target_ned(now, state), state), state, now, dt)

        position = [math.nan, math.nan, math.nan]
        velocity = [0.0, 0.0, 0.0]
        if self.xy_mode == 'hold':
            position[0], position[1] = self.hold_xy
        else:
            velocity[0], velocity[1] = self.v_xy
        if self.z_mode == 'hold':
            position[2] = self.hold_z
        else:
            velocity[2] = self.v_z
        if self.yaw_mode == 'hold':
            yaw, yawspeed = self.hold_yaw, 0.0
        else:
            # the yaw rate alone: the heading reference follows the drone, so nothing pulls it back
            yaw, yawspeed = state.heading, self.yawspeed
        return Reference(position=tuple(position), velocity=tuple(velocity), yaw=yaw, yawspeed=yawspeed), 'Teleop'

    # ---------------------------------------------------------------- internals (as teleop.py)

    def _target_ned(self, now: float, state):
        """The current command as (vN, vE, vD, yawspeed), clamped; zeros if there is none."""
        fresh = self.cmd is not None and now - self.cmd_time <= self.timeout_s and self.cmd_time >= self.t0
        moving = fresh and any(v != 0.0 for v in self.cmd)
        if self.cmd_active and not moving:
            self.log.info('cmd_vel stopped or zero: braking, then holding')
        elif moving and not self.cmd_active:
            self.log.info('cmd_vel active')
        self.cmd_active = moving
        if not moving:
            return 0.0, 0.0, 0.0, 0.0
        vx, vy, vz, wz = self.cmd
        speed = math.hypot(vx, vy)
        if speed > self.max_speed_xy:
            vx, vy = vx * self.max_speed_xy / speed, vy * self.max_speed_xy / speed
        vz = max(-self.max_speed_z, min(self.max_speed_z, vz))
        wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))
        # Body FLU -> local NED at the current heading (yaw from north, clockwise)
        psi = state.heading
        return (vx * math.cos(psi) + vy * math.sin(psi), vx * math.sin(psi) - vy * math.cos(psi), -vz, -wz)

    def _step(self, target, state, now: float, dt: float) -> None:
        t_north, t_east, t_down, t_yawspeed = target
        (x, y, z), (vn, ve, vd) = state.position, state.velocity

        if t_north != 0.0 or t_east != 0.0:
            if self.xy_mode == 'hold':
                self.v_xy = [vn, ve]
            self.xy_mode = 'move'
            self.v_xy = ramp(self.v_xy, [t_north, t_east], self.max_accel_xy * dt)
        else:
            if self.xy_mode == 'move':
                self.xy_mode, self.xy_brake_start = 'brake', now
            if self.xy_mode == 'brake':
                self.v_xy = ramp(self.v_xy, [0.0, 0.0], self.max_accel_xy * dt)
                slow = math.hypot(vn, ve) < self.hold_below_speed_xy
                if self.v_xy == [0.0, 0.0] and (slow or now - self.xy_brake_start > self.hold_brake_timeout_s):
                    self.xy_mode, self.hold_xy = 'hold', (x, y)

        if t_down != 0.0:
            if self.z_mode == 'hold':
                self.v_z = vd
            self.z_mode = 'move'
            self.v_z = ramp([self.v_z], [t_down], self.max_accel_z * dt)[0]
        else:
            if self.z_mode == 'move':
                self.z_mode, self.z_brake_start = 'brake', now
            if self.z_mode == 'brake':
                self.v_z = ramp([self.v_z], [0.0], self.max_accel_z * dt)[0]
                slow = abs(vd) < self.hold_below_speed_z
                if self.v_z == 0.0 and (slow or now - self.z_brake_start > self.hold_brake_timeout_s):
                    self.z_mode, self.hold_z = 'hold', z

        # Yaw: the yaw rate ramps by max_yaw_accel to the command and, when the command stops, back to 0; the
        # heading is held once the drone has stopped turning. Holding it when the reference reached 0 made the drone
        # recoil: PX4's yaw lags about 0.3 s, so it was still turning (3-11 deg back at up to 20 deg/s, 2026-11-30)
        if self.prev_heading is not None and dt > 0.0:
            raw = wrap_pi(state.heading - self.prev_heading) / dt
            self.yaw_rate += (raw - self.yaw_rate) * min(1.0, dt / YAW_RATE_FILTER_S)
        self.prev_heading = state.heading
        if t_yawspeed != 0.0:
            if self.yaw_mode == 'hold':
                self.yawspeed = 0.0
            self.yaw_mode = 'move'
            self.yawspeed = ramp([self.yawspeed], [t_yawspeed], self.max_yaw_accel * dt)[0]
        elif self.yaw_mode != 'hold':
            if self.yaw_mode == 'move':
                self.yaw_mode, self.yaw_brake_start = 'brake', now
            self.yawspeed = ramp([self.yawspeed], [0.0], self.max_yaw_accel * dt)[0]
            stopped = abs(self.yaw_rate) < self.hold_below_yaw_rate
            if self.yawspeed == 0.0 and (stopped or now - self.yaw_brake_start > self.hold_brake_timeout_s):
                self.yaw_mode, self.hold_yaw = 'hold', state.heading

    def _soft_limits(self, target, state):
        """The target velocity (vN, vE, vD, yawspeed) with its part toward the edge of the soft fence or height band
        cut to what can still stop there, braking at the acceleration limits (none beyond the edge). It is cut
        before the acceleration ramp, so the drone slows down at most at those limits."""
        t_north, t_east, t_down, t_yawspeed = target
        acting = set()
        dx, dy = state.position[0] - self.center[0], state.position[1] - self.center[1]
        r = math.hypot(dx, dy)
        if r > 1e-6 and (t_north != 0.0 or t_east != 0.0):
            ux, uy = dx / r, dy / r
            out = t_north * ux + t_east * uy
            allowed = math.sqrt(2.0 * self.max_accel_xy * max(self.soft_radius - r, 0.0))
            if out > allowed:
                cut = out - allowed
                t_north, t_east = t_north - cut * ux, t_east - cut * uy
                if abs(t_north) < 1e-9 and abs(t_east) < 1e-9:
                    t_north = t_east = 0.0
                acting.add(f'{self.soft_radius:.1f} m fence')
        height = self.origin_z - state.position[2]
        if t_down != 0.0:
            up_allowed = math.sqrt(2.0 * self.max_accel_z * max(self.soft_max_height - height, 0.0))
            down_allowed = math.sqrt(2.0 * self.max_accel_z * max(height - self.soft_min_height, 0.0))
            if -t_down > up_allowed:         # NED: up is negative
                t_down = -up_allowed
                acting.add(f'max height {self.soft_max_height:.1f} m')
            elif t_down > down_allowed:
                t_down = down_allowed
                acting.add(f'min height {self.soft_min_height:.1f} m')
        for name in sorted(acting - self.limited):
            self.log.warn(f'Soft limit: {name} ahead, slowing so that motion that way stops there')
        self.limited = acting
        return t_north, t_east, t_down, t_yawspeed


def main() -> int:
    parser = argparse.ArgumentParser(description='cmd_vel teleop flown with body rates + thrust: PX4 takes off, '
                                                 'cmd_vel flies through the rate controller, PX4 lands.')
    parser.add_argument('--config', help="YAML settings file (default: this package's config/"
                                         'rate_teleop_sitl.yaml, only when the package is installed)')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--dry-run', action='store_true',
                       help='check telemetry, print the plan and the controller sign check, exit; send nothing')
    group.add_argument('--monitor', action='store_true',
                       help='the dry run, then the controller output on the live state until Ctrl-C; send nothing')
    args, ros_args = parser.parse_known_args()

    p = Params.load(os.path.abspath(args.config or default_config()))
    cfg = SupervisorConfig(p)
    controller = load_controller(p.get('controller', 'type'), p.section('controller', 'params'), cfg.limits)
    source = TwistSource(p, cfg)
    mode = 'monitor' if args.monitor else 'dry_run' if args.dry_run else 'fly'
    return run_supervisor('rate_teleop', cfg, controller, source, mode, ros_args)


if __name__ == '__main__':
    sys.exit(main())
