"""Safety supervisor for PX4 Offboard body-rate control over uXRCE-DDS: the ROS 2 node around a rate controller.

It owns everything that keeps the drone safe while a controller (rate_control.py) flies it with
VehicleRatesSetpoint, and stays the same whatever the controller and the reference source are:

  1. PX4 takes off and holds in Offboard position control (TrajectorySetpoint). Start on the ground, disarmed.
  2. Handover: OffboardControlMode.body_rate. PX4's commander applies it at its next vehicle_control_mode
     publish (2 Hz in v1.17), so PX4 holds the hover point until it confirms rates-only control; no
     rates are sent before that (PX4's own attitude loop publishes the same uORB topic until then).
  3. Rate control: each tick the reference source gives a Reference, the controller turns it into body rates +
     thrust, the supervisor checks and clamps them and sends them with the heartbeat in the same tick. A source
     may give the body rates + thrust itself (a RateCommand, e.g. rate_manual): then no controller runs.
  4. Handback to PX4 position control, starting where the drone is (no jump), when the source is done or on any
     abort. return_to_takeoff false: PX4 holds that spot for handback_s and lands on it (PX4's Land lands where it
     is). true: the setpoint first moves to the hover altitude, then back above the take-off point, both at
     return_speed_mps, and PX4 lands there (clear of obstacles near the spot, e.g. the orchard's trees).
     Then wait for the disarm.

Checks during rate control (any one hands back at once, then Land, exit code 1): PX4 confirming rates-only
control in time, attitude / local position fresh, a valid estimate, a valid reference, the source and the
controller not raising, a finite output, tilt, distance from the reference position, height, fence.
Ctrl-C in the air sends position control at the current position before exiting. PX4 leaving Offboard (QGC,
failsafe) stops the node for good.

The stale-setpoint danger: mc_rate_control keeps the LAST rates and thrust until a new message, and PX4 judges
Offboard loss on the heartbeat only, after COM_OF_LOSS_T, so keep that parameter short.

Modes: fly; dry_run (telemetry, plan, controller sign check, exit); monitor (the same, then the controller's
output on the live state, printed until Ctrl-C, with the loop timing). The last two send nothing.

Reference source interface (rate_hover_test.StepSequence, rate_teleop.TwistSource, rate_manual.ManualRateSource):
    attach(node) -> None                      optional: called once with this node, to subscribe to topics
    describe(hover, yaw0) -> list[str]        plan lines for the log
    start(now, hover, yaw0) -> None           rate control starts; hover = the hover point NED, yaw0 its heading
    reference(now, state) -> (Reference | RateCommand, segment name) | None     None: done, hand back
        A Reference goes through the controller. A RateCommand (body rates FRD + thrust) is sent as it is, after
        the same checks and output limits; a source that only gives RateCommands runs with controller None.
        raise SourceAbort(reason): abort (handback, exit code 1).
    wait_text(now) -> str | None, wait_s      optional: after position_hold_s, PX4 keeps holding the hover point
        while wait_text gives a reason (e.g. no input yet), at most wait_s more, then lands without rate control
    monitor_text(now) -> str                  optional: the monitor's output column when there is no controller
    A new segment name starts a new summary block in the log.
"""

import math
import sys
import time

import rclpy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleAttitude, VehicleCommand,
                          VehicleControlMode, VehicleLocalPosition, VehicleRatesSetpoint, VehicleStatus)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

if __package__:
    from .rate_control import (OutputLimits, Params, RateCommand, Reference, SourceAbort, State, clamp, heading_of,
                               reference_problem, roll_pitch_of, tilt_of, wrap_pi)
else:  # run from a folder holding the three files (rate_hover_test.py, rate_supervisor.py, rate_control.py)
    from rate_control import (OutputLimits, Params, RateCommand, Reference, SourceAbort, State, clamp, heading_of,
                              reference_problem, roll_pitch_of, tilt_of, wrap_pi)

MODE_NAMES = {
    0: 'Manual', 1: 'Altitude', 2: 'Position', 3: 'Mission', 4: 'Hold', 5: 'Return',
    10: 'Acro', 12: 'Descend', 13: 'Termination', 14: 'Offboard', 15: 'Stabilized',
    17: 'Takeoff', 18: 'Land', 19: 'Follow target', 20: 'Precision land', 21: 'Orbit',
}

# Phases in the air; the first four must stay armed + Offboard (anything else = QGC or a failsafe took over).
FLYING_PHASES = ('takeoff', 'settle', 'rate', 'handback', 'land_request')
OFFBOARD_PHASES = ('takeoff', 'settle', 'rate', 'handback')
MODES = ('fly', 'dry_run', 'monitor')
# The reference of a tick whose source gave body rates + thrust directly: no position / yaw errors to check
NO_REFERENCE = Reference(position=(math.nan, math.nan, math.nan), velocity=(math.nan, math.nan, math.nan),
                         yaw=math.nan, yawspeed=math.nan)


class SupervisorConfig:
    """The supervisor's part of the YAML config (topics, flight, output limits, abort limits, timeouts)."""

    def __init__(self, p: Params):
        self.path = p.path
        t = p.section('px4_topics')
        self.topic_offboard_control_mode = str(t.get('offboard_control_mode'))
        self.topic_trajectory_setpoint = str(t.get('trajectory_setpoint'))
        self.topic_vehicle_rates_setpoint = str(t.get('vehicle_rates_setpoint'))
        self.topic_vehicle_command = str(t.get('vehicle_command'))
        self.topic_vehicle_local_position = str(t.get('vehicle_local_position'))
        self.topic_vehicle_attitude = str(t.get('vehicle_attitude'))
        self.topic_vehicle_status = str(t.get('vehicle_status'))
        self.topic_vehicle_control_mode = str(t.get('vehicle_control_mode'))
        self.target_system = int(p.number('target_system'))

        self.rate_hz = p.positive('rate_hz')
        self.takeoff_altitude_m = p.positive('takeoff_altitude_m')
        self.climb_speed_mps = p.positive('climb_speed_mps')
        self.altitude_tolerance_m = p.positive('altitude_tolerance_m')
        self.position_hold_s = p.positive('position_hold_s')
        self.handback_s = p.positive('handback_s')
        self.return_to_takeoff = p.flag('return_to_takeoff')
        self.return_speed_mps = p.positive('return_speed_mps')
        self.return_tolerance_m = p.positive('return_tolerance_m')
        self.stream_before_arm_s = p.positive('stream_before_arm_s')
        self.status_period_s = p.positive('status_period_s')

        o = p.section('output_limits')
        self.limits = OutputLimits(thrust_min=o.positive('thrust_min'), thrust_max=o.positive('thrust_max'),
                                   rate_max_rp=math.radians(o.positive('rate_max_dps', 'roll_pitch')),
                                   rate_max_yaw=math.radians(o.positive('rate_max_dps', 'yaw')))
        if not self.limits.thrust_min < self.limits.thrust_max <= 1.0:
            raise SystemExit(f'{p.path}: need output_limits.thrust_min < thrust_max <= 1')

        a = p.section('abort')
        self.abort_tilt = math.radians(a.positive('tilt_deg'))
        self.abort_position_error_m = a.positive('position_error_m')
        self.abort_altitude_error_m = a.positive('altitude_error_m')
        self.abort_min_height_m = a.positive('min_height_m')
        self.abort_max_height_m = a.positive('max_height_m')
        self.abort_fence_radius_m = a.positive('fence_radius_m')
        if not self.abort_min_height_m < self.takeoff_altitude_m < self.abort_max_height_m:
            raise SystemExit(f'{p.path}: need abort.min_height_m < takeoff_altitude_m < abort.max_height_m')

        to = p.section('timeouts_s')
        self.timeout_arm_and_offboard_s = to.positive('arm_and_offboard')
        self.timeout_takeoff_s = to.positive('takeoff')
        self.timeout_rate_mode_switch_s = to.positive('rate_mode_switch')
        if self.timeout_rate_mode_switch_s < 0.6:
            raise SystemExit(f'{p.path}: timeouts_s.rate_mode_switch must be at least 0.6 s: PX4 applies a new '
                             'OffboardControlMode only when it next publishes vehicle_control_mode (2 Hz)')
        self.timeout_rate_inputs_s = to.positive('rate_inputs')
        self.timeout_land_accepted_s = to.positive('land_accepted')
        self.timeout_disarm_after_land_s = to.positive('disarm_after_land')
        self.timeout_telemetry_s = to.positive('telemetry')

    def check_offset(self, where: str, forward: float, right: float, up: float) -> None:
        """For reference sources: an offset from the hover point must not trip the abort limits by itself (right
        after a step the error equals its size)."""
        dist = math.hypot(forward, right)
        if dist >= self.abort_position_error_m:
            raise SystemExit(f'{self.path}: {where} moves {dist:.2f} m, not below abort.position_error_m '
                             f'{self.abort_position_error_m:.2f}')
        if dist >= self.abort_fence_radius_m:
            raise SystemExit(f'{self.path}: {where} moves {dist:.2f} m, not inside abort.fence_radius_m')
        if abs(up) >= self.abort_altitude_error_m:
            raise SystemExit(f'{self.path}: {where} up {up:.2f} m is not below abort.altitude_error_m')
        if not self.abort_min_height_m < self.takeoff_altitude_m + up < self.abort_max_height_m:
            raise SystemExit(f'{self.path}: {where} leaves abort.min_height_m .. max_height_m')


def _fin(v, fallback: float) -> float:
    v = float(v)
    return v if math.isfinite(v) else fallback


def _num(v: float, spec: str) -> str:
    return format(v, spec) if math.isfinite(v) else '-'


def _error_text(state: State, ref: Reference, err_xy: float, err_z: float, err_yaw: float) -> str:
    """Tracking error per axis group: from the reference position / yaw, or (velocity-only groups) from the
    reference velocity, + = moving down faster than asked."""
    v = state.velocity
    xy = (f'err xy {err_xy:.2f} m' if math.isfinite(err_xy) else
          f'err v_xy {math.hypot(ref.velocity[0] - v[0], ref.velocity[1] - v[1]):.2f} m/s')
    z = f'z {err_z:+.2f} m' if math.isfinite(err_z) else f'v_z {v[2] - ref.velocity[2]:+.2f} m/s'
    yaw = (f'yaw {math.degrees(err_yaw):+.1f} deg' if math.isfinite(err_yaw) else
           f'yawspeed asked {math.degrees(ref.yawspeed):+.0f} deg/s')
    return f'{xy}, {z}, {yaw}'


def _flight_text(state: State, height: float, dist: float) -> str:
    """Attitude and motion, for ticks whose source gave the rates directly (nothing to compare with)."""
    roll, pitch = roll_pitch_of(state.q)
    v = state.velocity
    return (f'roll {math.degrees(roll):+.1f} pitch {math.degrees(pitch):+.1f} deg, heading '
            f'{math.degrees(state.heading):.0f} deg, height {height:.2f} m, speed {math.hypot(v[0], v[1]):.2f} m/s '
            f'horizontal, {-v[2]:+.2f} m/s up, {dist:.1f} m from take-off')


class RateSupervisor(Node):

    def __init__(self, name: str, cfg: SupervisorConfig, controller, source, mode: str):
        super().__init__(name)
        if mode not in MODES:
            raise ValueError(f'mode must be one of {MODES}')
        self.cfg = cfg
        self.ctrl = controller
        self.source = source
        self.mode = mode

        px4_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(VehicleLocalPosition, cfg.topic_vehicle_local_position, self._on_lpos, px4_qos)
        self.create_subscription(VehicleAttitude, cfg.topic_vehicle_attitude, self._on_attitude, px4_qos)
        self.create_subscription(VehicleStatus, cfg.topic_vehicle_status, self._on_status, px4_qos)
        self.create_subscription(VehicleControlMode, cfg.topic_vehicle_control_mode, self._on_control_mode, px4_qos)
        if mode == 'fly':  # the preview modes have no publishers at all
            self.offboard_pub = self.create_publisher(OffboardControlMode, cfg.topic_offboard_control_mode, px4_qos)
            self.setpoint_pub = self.create_publisher(TrajectorySetpoint, cfg.topic_trajectory_setpoint, px4_qos)
            self.rates_pub = self.create_publisher(VehicleRatesSetpoint, cfg.topic_vehicle_rates_setpoint, px4_qos)
            self.command_pub = self.create_publisher(VehicleCommand, cfg.topic_vehicle_command, px4_qos)

        attach = getattr(source, 'attach', None)
        if callable(attach):
            attach(self)   # the source's own subscriptions (cmd_vel, ...) run in this node's executor

        self.lpos: VehicleLocalPosition | None = None
        self.lpos_time = 0.0
        self.lpos_count = 0
        self.att: VehicleAttitude | None = None
        self.att_time = 0.0
        self.att_count = 0
        self.status: VehicleStatus | None = None
        self.status_time = 0.0
        self.cmode: VehicleControlMode | None = None

        self.phase = 'wait_telemetry'
        self.phase_start = self._now()
        self.origin = (0.0, 0.0, 0.0)
        self.yaw0 = 0.0
        self.hover = (0.0, 0.0, 0.0)  # NED: the origin, takeoff_altitude_m up
        self.commanded_z = 0.0
        self.handback_sp = (0.0, 0.0, 0.0, 0.0)  # x, y, z, yaw
        self.handback_target = (0.0, 0.0, 0.0)   # NED point the handback takes the drone to before Land
        self.handback_arrived = False
        self.handback_deadline = 0.0
        self.abort_reason: str | None = None
        self.last_land_cmd: float | None = None

        # rate phase
        self.mode_confirmed = False
        self.last_tick = 0.0
        self.segment: str | None = None
        self.seg_direct = False   # the segment's source gives rates + thrust directly
        self.last_err = (math.nan, math.nan, math.nan)  # xy, z, yaw of the latest tick
        self._reset_segment_stats()
        self._reset_period_stats(self._now())

        self.done = False
        self.exit_code = 0
        self.timer = self.create_timer(1.0 / cfg.rate_hz, self._tick)
        note = {'fly': '', 'dry_run': ' (dry run: nothing will be sent to PX4)',
                'monitor': ' (monitor: nothing will be sent to PX4)'}[mode]
        self.get_logger().info(f'Config {cfg.path}{note}')
        self.get_logger().info('Waiting for PX4 telemetry')

    # ---------------------------------------------------------------- inputs

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_lpos(self, msg) -> None:
        self.lpos, self.lpos_time = msg, self._now()
        self.lpos_count += 1

    def _on_attitude(self, msg) -> None:
        self.att, self.att_time = msg, self._now()
        self.att_count += 1

    def _on_status(self, msg) -> None:
        self.status, self.status_time = msg, self._now()

    def _on_control_mode(self, msg) -> None:
        self.cmode = msg

    def _q(self):
        return tuple(float(v) for v in self.att.q)

    def _state(self, now: float, fallback=None):
        """The current State. fallback (a NED position): used where the estimate is invalid, with zero velocity
        (preview modes only); returns the replaced parts too."""
        p, q = self.lpos, self._q()
        pos = [float(p.x), float(p.y), float(p.z)]
        vel = [float(p.vx), float(p.vy), float(p.vz)]
        replaced = []
        if fallback is not None:
            if not (p.xy_valid and math.isfinite(pos[0]) and math.isfinite(pos[1])):
                pos[0], pos[1] = fallback[0], fallback[1]
                replaced.append('xy')
            if not (p.z_valid and math.isfinite(pos[2])):
                pos[2] = fallback[2]
                replaced.append('z')
            if not (p.v_xy_valid and math.isfinite(vel[0]) and math.isfinite(vel[1])):
                vel[0] = vel[1] = 0.0
                replaced.append('v_xy')
            if not (p.v_z_valid and math.isfinite(vel[2])):
                vel[2] = 0.0
                replaced.append('v_z')
        state = State(t=now, position=tuple(pos), velocity=tuple(vel),
                      acceleration=(float(p.ax), float(p.ay), float(p.az)), q=q, heading=heading_of(q))
        return state, replaced

    def _telemetry_fresh(self, now: float) -> bool:
        limit = self.cfg.timeout_telemetry_s
        return (self.lpos is not None and self.status is not None and self.att is not None
                and now - self.lpos_time <= limit and now - self.status_time <= limit)

    def _estimate_valid(self) -> bool:
        p = self.lpos
        return bool(p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid)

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

    def _send_heartbeat(self, rates: bool) -> None:
        """rates False: position control (PX4's loops); True: body rates only (PX4's rate loop + mixer)."""
        msg = OffboardControlMode()
        msg.timestamp = self._now_us()
        msg.position = not rates
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = rates
        self.offboard_pub.publish(msg)

    def _send_position(self, x: float, y: float, z: float, yaw: float) -> None:
        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.jerk = [math.nan, math.nan, math.nan]
        msg.yaw = float(yaw)
        msg.yawspeed = math.nan
        self.setpoint_pub.publish(msg)

    def _send_rates(self, rates, thrust: float) -> None:
        msg = VehicleRatesSetpoint()
        msg.timestamp = self._now_us()
        msg.roll, msg.pitch, msg.yaw = (float(v) for v in rates)
        msg.thrust_body = [0.0, 0.0, -float(thrust)]  # body z is down: negative = up
        msg.reset_integral = False
        self.rates_pub.publish(msg)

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

    def _hold_here(self) -> None:
        """PX4 position control at handback_sp (used by the handback, Land request and Ctrl-C)."""
        x, y, z, yaw = self.handback_sp
        self._send_heartbeat(rates=False)
        self._send_position(x, y, z, yaw)

    def emergency_handback(self) -> bool:
        """Ctrl-C while flying: switch PX4 back to position control at the current position, a few times."""
        if self.mode != 'fly' or self.lpos is None or self.att is None or self.phase not in OFFBOARD_PHASES:
            return False
        z = self.hover[2] if self.phase in ('rate', 'handback') else float(self.lpos.z)
        self.handback_sp = (float(self.lpos.x), float(self.lpos.y), z, heading_of(self._q()))
        try:
            for _ in range(3):
                self._hold_here()
        except Exception:  # noqa: BLE001 (the context may be gone; nothing else to do)
            return False
        return True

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

    def _start_handback(self, reason: str | None) -> None:
        """Back to PX4 position control where the drone is (no jump). Without return_to_takeoff PX4 holds that spot
        for handback_s and lands on it; with it, the handback phase first moves the setpoint to the hover altitude
        and above the take-off point. reason: why rate control was aborted (None: completed)."""
        p, cfg = self.lpos, self.cfg
        x, y, z = float(p.x), float(p.y), float(p.z)
        self.handback_sp = (x, y, z, heading_of(self._q()))
        if cfg.return_to_takeoff:
            self.handback_target = (self.origin[0], self.origin[1], self.hover[2])
        else:
            self.handback_target = (x, y, z)
        self.handback_arrived = not cfg.return_to_takeoff   # landing on the spot: only the hold before Land
        tx, ty, tz = self.handback_target
        way = math.hypot(tx - x, ty - y) + abs(tz - z)
        self.handback_deadline = self._now() + 2.0 * way / cfg.return_speed_mps + 10.0
        if reason:
            self.abort_reason = reason
            self.get_logger().error(f'ABORT rate control: {reason}. Handing back to PX4 position control, then Land')
        else:
            self.get_logger().info('Rate control done; handing back to PX4 position control')
        if cfg.return_to_takeoff:
            self.get_logger().info(f'Handback: PX4 goes to the hover altitude, then back above the take-off point at '
                                   f'{cfg.return_speed_mps:.2f} m/s ({way:.1f} m), holds {cfg.handback_s:.1f} s, lands')
        else:
            self.get_logger().info(f'Handback: PX4 holds this spot {cfg.handback_s:.1f} s, then lands on it')
        self._hold_here()
        self._enter('handback')

    def _handback_step(self, now: float) -> None:
        """return_to_takeoff: moves the handback setpoint, altitude first, then horizontally, at return_speed_mps."""
        cfg = self.cfg
        x, y, z, yaw = self.handback_sp
        step = cfg.return_speed_mps / cfg.rate_hz
        tx, ty, tz = self.handback_target
        if z != tz:
            z = tz if abs(tz - z) <= step else z + math.copysign(step, tz - z)
        else:
            d = math.hypot(tx - x, ty - y)
            x, y = (tx, ty) if d <= step else (x + (tx - x) * step / d, y + (ty - y) * step / d)
        self.handback_sp = (x, y, z, yaw)
        p = self.lpos
        at_target = (x, y, z) == (tx, ty, tz)
        if (at_target and math.hypot(p.x - x, p.y - y) <= cfg.return_tolerance_m
                and abs(p.z - z) <= cfg.altitude_tolerance_m):
            self.handback_arrived = True
            self.get_logger().info(f'Handback: in place; PX4 holds {cfg.handback_s:.1f} s, then Land')
            self._enter('handback')   # restart the phase clock for the hold
        elif now > self.handback_deadline:
            self.handback_arrived = True
            self.get_logger().error('Handback: not in place in time; landing where the drone is. Watch it.')
            self.handback_sp = (float(p.x), float(p.y), float(p.z), yaw)
            self._enter('handback')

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
                self._finish('Lost PX4 telemetry. Stopped sending; PX4 leaves Offboard after COM_OF_LOSS_T. '
                             'Land it from QGC.', error=True)
            elif self.phase == 'wait_disarm':
                self._finish('Lost PX4 telemetry while PX4 was landing on its own.', error=True)
            else:
                self._finish('Lost PX4 telemetry. Stopped.', error=True)
            return

        if self.phase == 'monitor':
            self._monitor_tick(now)
            return

        armed, offboard = self._armed(), self._in_offboard()

        if self.phase == 'stream':
            self._send_heartbeat(rates=False)
            self._send_position(*self.origin, self.yaw0)
            if elapsed >= self.cfg.stream_before_arm_s:
                self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info('Requested Offboard mode and arm')
                self._enter('wait_offboard')
            return

        if self.phase == 'wait_offboard':
            self._send_heartbeat(rates=False)
            self._send_position(*self.origin, self.yaw0)
            if armed and offboard:
                self.commanded_z = self.origin[2]
                self.get_logger().info(f'PX4 armed and in Offboard; PX4 climbs to {self.cfg.takeoff_altitude_m:.2f} m '
                                       f'at {self.cfg.climb_speed_mps:.2f} m/s (position control)')
                self._enter('takeoff')
            elif elapsed > self.cfg.timeout_arm_and_offboard_s:
                if armed:
                    self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
                self._finish(f'PX4 did not arm and switch to Offboard within {self.cfg.timeout_arm_and_offboard_s:.1f} s '
                             f'(armed={armed}, mode={self._mode()}). Check the QGC messages.', error=True)
            return

        if self.phase in OFFBOARD_PHASES and not (armed and offboard):
            self._finish(f'PX4 left Offboard (now {self._mode()}, armed={armed}): QGC or a failsafe has '
                         'control. Stopped sending.', error=True)
            return

        if self.phase == 'takeoff':
            step = self.cfg.climb_speed_mps / self.cfg.rate_hz
            self.commanded_z = max(self.hover[2], self.commanded_z - step)  # NED: up is negative
            self._send_heartbeat(rates=False)
            self._send_position(self.origin[0], self.origin[1], self.commanded_z, self.yaw0)
            if abs(self.lpos.z - self.hover[2]) <= self.cfg.altitude_tolerance_m:
                self.get_logger().info(f'Reached {self.cfg.takeoff_altitude_m:.2f} m; PX4 holds for '
                                       f'{self.cfg.position_hold_s:.1f} s before the handover')
                self._enter('settle')
            elif elapsed > self.cfg.timeout_takeoff_s:
                self.get_logger().warn(f'Altitude not reached within {self.cfg.timeout_takeoff_s:.1f} s; landing '
                                       '(no rate control)')
                self.handback_sp = (self.origin[0], self.origin[1], self.commanded_z, self.yaw0)
                self.abort_reason = 'take-off timeout'
                self.last_land_cmd = None
                self._enter('land_request')
            return

        if self.phase == 'settle':
            self._send_heartbeat(rates=False)
            self._send_position(*self.hover, self.yaw0)
            if elapsed >= self.cfg.position_hold_s:
                wait_text = getattr(self.source, 'wait_text', None)
                why = wait_text(now) if callable(wait_text) else None
                if why is not None:
                    if elapsed > self.cfg.position_hold_s + self.source.wait_s:
                        self.handback_sp = (float(self.lpos.x), float(self.lpos.y), self.hover[2],
                                            heading_of(self._q()))
                        self.abort_reason = (f'the reference source was not ready within {self.source.wait_s:.0f} s '
                                             f'({why})')
                        self.get_logger().error(f'{self.abort_reason}; landing without rate control')
                        self.last_land_cmd = None
                        self._enter('land_request')
                    else:
                        self.get_logger().info(f'PX4 holds the hover point; waiting for the source: {why}',
                                               throttle_duration_sec=5.0)
                    return
                if not self._estimate_valid():
                    self.handback_sp = (float(self.lpos.x), float(self.lpos.y), self.hover[2], heading_of(self._q()))
                    self.abort_reason = 'position estimate invalid before the handover'
                    self.get_logger().error(f'{self.abort_reason}; landing without rate control')
                    self.last_land_cmd = None
                    self._enter('land_request')
                    return
                self.mode_confirmed = False
                self.get_logger().info('HANDOVER: OffboardControlMode.body_rate; PX4 holds the hover point until it '
                                       'reports rates-only control, then rate control starts')
                self._enter('rate')
                self._rate_tick(now)
            return

        if self.phase == 'rate':
            self._rate_tick(now)
            return

        if self.phase == 'handback':
            if not self.handback_arrived:
                self._handback_step(now)
                self._hold_here()
                return
            self._hold_here()
            if elapsed >= self.cfg.handback_s:
                self.get_logger().info('Requesting Land')
                self.last_land_cmd = None
                self._enter('land_request')
            return

        if self.phase == 'land_request':
            if not armed:
                self._finish(f'Disarmed (mode {self._mode()}). Stopped.', error=self.abort_reason is not None)
                return
            if not offboard:
                if self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                    self.get_logger().info('PX4 is landing; stopped sending setpoints. Waiting for disarm.')
                    self._enter('wait_disarm')
                else:
                    self._finish(f'PX4 switched to {self._mode()}, not Land: QGC or a failsafe has control. '
                                 'Stopped sending.', error=True)
                return
            self._hold_here()
            if self.last_land_cmd is None or now - self.last_land_cmd >= 1.0:
                self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.last_land_cmd = now
            if elapsed > self.cfg.timeout_land_accepted_s:
                self._finish(f'PX4 did not switch to Land within {self.cfg.timeout_land_accepted_s:.1f} s. Stopped '
                             'sending; PX4 leaves Offboard after COM_OF_LOSS_T. Take over in QGC.', error=True)
            return

        if self.phase == 'wait_disarm':
            if not armed:
                if self.abort_reason:
                    self._finish(f'Disarmed. Test ended early: {self.abort_reason}.', error=True)
                else:
                    self._finish('Disarmed. Test complete.')
            elif self.status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self._finish(f'PX4 left Land (now {self._mode()}): QGC or a failsafe has control.', error=True)
            elif elapsed > self.cfg.timeout_disarm_after_land_s:
                self._finish(f'Still armed {self.cfg.timeout_disarm_after_land_s:.0f} s after Land started. Disarm from '
                             'QGC.', error=True)
            return

    # ----------------------------------------------------------------- rate control

    def _reset_segment_stats(self) -> None:
        self.max_err_xy = self.max_err_z = self.max_tilt = 0.0
        self.thrust_sum = 0.0
        self.thrust_n = 0
        self.seg_max_age = self.seg_max_tick = self.seg_max_compute = 0.0

    def _reset_period_stats(self, now: float) -> None:
        self.last_status_log = now
        self.period_max_age = self.period_max_tick = self.period_max_compute = 0.0
        self.period_att_count, self.period_lpos_count = self.att_count, self.lpos_count

    def _segment_summary(self) -> None:
        if self.segment is None:
            return
        if self.seg_direct:
            self.get_logger().info(
                f'{self.segment} done: largest tilt {math.degrees(self.max_tilt):.1f} deg; mean thrust '
                f'{self.thrust_sum / max(1, self.thrust_n):.3f}; {self._timing_text(period=False)}')
            return
        e_xy, e_z, e_yaw = self.last_err
        mean_thrust = self.thrust_sum / max(1, self.thrust_n)
        self.get_logger().info(
            f'{self.segment} done: at the end err xy {_num(e_xy, ".2f")} m, z {_num(e_z, "+.2f")} m, yaw '
            f'{_num(math.degrees(e_yaw), "+.1f")} deg; '
            f'largest xy {self.max_err_xy:.2f} m, z {self.max_err_z:.2f} m, tilt {math.degrees(self.max_tilt):.1f} deg; '
            f'mean thrust {mean_thrust:.3f}; {self._timing_text(period=False)}')

    def _timing_text(self, period: bool) -> str:
        """Loop timing: the oldest attitude / local position used, the longest tick interval, the slowest
        controller update (the period since the last status line, or the segment)."""
        age, tick, compute = ((self.period_max_age, self.period_max_tick, self.period_max_compute) if period else
                              (self.seg_max_age, self.seg_max_tick, self.seg_max_compute))
        return (f'inputs <= {age * 1000:.0f} ms old, tick <= {tick * 1000:.0f} ms, controller <= '
                f'{compute * 1000:.1f} ms')

    def _begin_rate_control(self, now: float) -> bool:
        """PX4 runs only its rate loop from now on: start the controller and the reference source."""
        state, _ = self._state(now)
        try:
            if self.ctrl is not None:
                self.ctrl.reset(state)
            self.source.start(now, self.hover, self.yaw0)
        except Exception as exc:  # noqa: BLE001 (any failure in user code must end in a handback)
            self._start_handback(f'controller / reference source failed to start: {exc!r}')
            return False
        self.last_tick = now
        self.segment = None
        self.last_err = (math.nan, math.nan, math.nan)
        self._reset_segment_stats()
        self._reset_period_stats(now)
        return True

    def _rate_tick(self, now: float) -> None:
        cfg = self.cfg

        # Inputs: fresh and valid, or hand back at once
        age = max(now - self.att_time, now - self.lpos_time)
        if age > cfg.timeout_rate_inputs_s:
            self._start_handback(f'attitude / local position {age * 1000:.0f} ms old')
            return
        if not self._estimate_valid():
            self._start_handback('position / velocity estimate invalid')
            return

        # Wait for PX4 to apply the body_rate heartbeat. Its commander takes a new OffboardControlMode only when it
        # next publishes vehicle_control_mode (2 Hz, Commander.cpp, v1.17): until then PX4's position and
        # attitude loops still run and mc_att_control publishes vehicle_rates_setpoint itself, so rates sent now
        # would mix with PX4's on that topic. PX4 keeps holding the hover point meanwhile; after the switch
        # mc_rate_control keeps PX4's last rates until the controller's arrive (one tick).
        if not self.mode_confirmed:
            m = self.cmode
            if (m is not None and m.flag_control_offboard_enabled and m.flag_control_rates_enabled
                    and not m.flag_control_attitude_enabled and not m.flag_control_position_enabled):
                self.mode_confirmed = True
                self.get_logger().info(f'PX4 confirms rates-only control after {(now - self.phase_start) * 1000:.0f} ms '
                                       '(its position and attitude loops are off)')
                if not self._begin_rate_control(now):
                    return
            elif now - self.phase_start > cfg.timeout_rate_mode_switch_s:
                self._start_handback(f'PX4 did not switch to rates-only control within '
                                     f'{cfg.timeout_rate_mode_switch_s:.1f} s')
                return
            else:
                self._send_heartbeat(rates=True)
                self._send_position(*self.hover, self.yaw0)
                return

        tick = now - self.last_tick
        dt = clamp(tick, 0.0, 2.0 / cfg.rate_hz)
        self.last_tick = now
        state, _ = self._state(now)

        try:
            out = self.source.reference(now, state)
        except SourceAbort as exc:
            self._segment_summary()
            self._start_handback(str(exc))
            return
        except Exception as exc:  # noqa: BLE001
            self._start_handback(f'reference source raised {exc!r}')
            return
        if out is None:
            self._segment_summary()
            self._start_handback(None)
            return
        target, segment = out
        direct = isinstance(target, RateCommand)   # the source gave body rates + thrust: no controller
        ref = NO_REFERENCE if direct else target
        if not direct:
            if self.ctrl is None:
                self._start_handback('the source gave a Reference, but there is no controller')
                return
            problem = reference_problem(ref)
            if problem:
                self._start_handback(f'invalid reference ({problem})')
                return
        if segment != self.segment:
            self._segment_summary()
            self.segment = segment
            self.seg_direct = direct
            self._reset_segment_stats()
            self.get_logger().info(f'{segment}')

        t0 = time.perf_counter()
        try:
            cmd = target if direct else self.ctrl.update(state, ref, dt)
            rates, thrust = tuple(float(v) for v in cmd.rates), float(cmd.thrust)
        except Exception as exc:  # noqa: BLE001
            self._start_handback(f'{"rate command" if direct else "controller"} raised {exc!r}')
            return
        compute = time.perf_counter() - t0
        if len(rates) != 3 or not all(math.isfinite(v) for v in (*rates, thrust)):
            # PX4 would treat a NaN rate as "keep the current rate" and a NaN thrust is undefined: never send them
            self._start_handback(f'controller output not 3 finite rates + a finite thrust: {rates}, {thrust}')
            return
        out_cmd = cfg.limits.apply(RateCommand(rates, thrust))
        self._send_heartbeat(rates=True)   # the heartbeat and the setpoint always go together
        self._send_rates(out_cmd.rates, out_cmd.thrust)

        # Abort limits
        x, y, z = state.position
        tilt = tilt_of(state.q)
        err_xy = math.hypot(ref.position[0] - x, ref.position[1] - y)   # NaN without a position reference
        err_z = z - ref.position[2]                                      # + = below the reference
        err_yaw = wrap_pi(state.heading - ref.yaw) if math.isfinite(ref.yaw) else math.nan
        height = self.origin[2] - z
        dist = math.hypot(x - self.origin[0], y - self.origin[1])
        reason = None
        if tilt > cfg.abort_tilt:
            reason = f'tilt {math.degrees(tilt):.0f} deg > {math.degrees(cfg.abort_tilt):.0f}'
        elif err_xy > cfg.abort_position_error_m:
            reason = f'{err_xy:.2f} m from the reference > {cfg.abort_position_error_m:.2f}'
        elif abs(err_z) > cfg.abort_altitude_error_m:
            reason = f'altitude error {err_z:+.2f} m (+ = low) beyond {cfg.abort_altitude_error_m:.2f}'
        elif height < cfg.abort_min_height_m:
            reason = f'height {height:.2f} m < {cfg.abort_min_height_m:.2f}'
        elif height > cfg.abort_max_height_m:
            reason = f'height {height:.2f} m > {cfg.abort_max_height_m:.2f}'
        elif dist > cfg.abort_fence_radius_m:
            reason = f'{dist:.2f} m from the take-off point > fence {cfg.abort_fence_radius_m:.2f}'
        if reason:
            self._start_handback(reason)
            return

        # Stats (NaN errors, without a position / yaw reference, are left out)
        self.last_err = (err_xy, err_z, err_yaw)
        if math.isfinite(err_xy):
            self.max_err_xy = max(self.max_err_xy, err_xy)
        if math.isfinite(err_z):
            self.max_err_z = max(self.max_err_z, abs(err_z))
        self.max_tilt = max(self.max_tilt, tilt)
        self.thrust_sum += out_cmd.thrust
        self.thrust_n += 1
        self.seg_max_age = max(self.seg_max_age, age)
        self.period_max_age = max(self.period_max_age, age)
        self.seg_max_tick = max(self.seg_max_tick, tick)
        self.period_max_tick = max(self.period_max_tick, tick)
        self.seg_max_compute = max(self.seg_max_compute, compute)
        self.period_max_compute = max(self.period_max_compute, compute)

        if now - self.last_status_log >= cfg.status_period_s:
            r = out_cmd.rates
            what = _flight_text(state, height, dist) if direct else _error_text(state, ref, err_xy, err_z, err_yaw)
            self.get_logger().info(
                f'[rate] {what} | '
                f'tilt {math.degrees(tilt):.1f} deg | thrust {out_cmd.thrust:.3f} | '
                f'rates {r[0]:+.2f} {r[1]:+.2f} {r[2]:+.2f} rad/s | {self._timing_text(period=True)}')
            self._reset_period_stats(now)

    # ----------------------------------------------------------------- start, preview

    def _wait_telemetry(self) -> None:
        missing = [name for name, v in ((self.cfg.topic_vehicle_local_position, self.lpos),
                                        (self.cfg.topic_vehicle_attitude, self.att),
                                        (self.cfg.topic_vehicle_status, self.status),
                                        (self.cfg.topic_vehicle_control_mode, self.cmode)) if v is None]
        if missing:
            self.get_logger().info(f'Waiting for {", ".join(missing)}', throttle_duration_sec=2.0)
            return
        p = self.lpos
        valid_text = f'xy {p.xy_valid}, z {p.z_valid}, v_xy {p.v_xy_valid}, v_z {p.v_z_valid}'
        if self.mode == 'fly':
            if self._armed():
                self._finish('The vehicle is already armed. Start the test on the ground, disarmed.', error=True)
                return
            if not self._estimate_valid():
                self.get_logger().info(f'Waiting for a valid estimate ({valid_text})', throttle_duration_sec=2.0)
                return

        q = self._q()
        self.origin = (_fin(p.x, 0.0), _fin(p.y, 0.0), _fin(p.z, 0.0))
        self.yaw0 = heading_of(q)
        self.hover = (self.origin[0], self.origin[1], self.origin[2] - self.cfg.takeoff_altitude_m)
        c = self.cfg
        self.get_logger().info(f'Origin NED ({self.origin[0]:.2f}, {self.origin[1]:.2f}, {self.origin[2]:.2f}) m, '
                               f'heading {math.degrees(self.yaw0):.0f} deg, mode {self._mode()}, armed {self._armed()}')
        self.get_logger().info(f'Plan: PX4 climbs {c.takeoff_altitude_m:.2f} m and holds {c.position_hold_s:.1f} s; '
                               f'rate control at {c.rate_hz:.0f} Hz:')
        for line in self.source.describe(self.hover, self.yaw0):
            self.get_logger().info(f'  {line}')
        self.get_logger().info(f'  then PX4 position control: '
                               f'{"hover altitude, back above the take-off point, " if c.return_to_takeoff else ""}hold '
                               f'{c.handback_s:.1f} s, Land')
        self.get_logger().info(f'Controller {self.ctrl.describe()}' if self.ctrl is not None else
                               'No controller: the source gives the body rates + thrust, sent as they are (after '
                               'the output limits)')
        lim = c.limits
        self.get_logger().info(
            f'Output limits: thrust {lim.thrust_min:.2f}..{lim.thrust_max:.2f}, rates {math.degrees(lim.rate_max_rp):.0f} '
            f'/ {math.degrees(lim.rate_max_yaw):.0f} deg/s. Abort: tilt {math.degrees(c.abort_tilt):.0f} deg, '
            f'{c.abort_position_error_m:.2f} m, altitude {c.abort_altitude_error_m:.2f} m, height '
            f'{c.abort_min_height_m:.2f}..{c.abort_max_height_m:.2f} m, fence {c.abort_fence_radius_m:.2f} m')

        if self.mode == 'fly':
            self._enter('stream')
            return
        if not self._estimate_valid():
            self.get_logger().warn(f'Estimate not valid ({valid_text}): the preview replaces the invalid parts by the '
                                   'start position and zero velocity')
        ok = self._sign_check()
        if self.mode == 'dry_run' or not ok:
            self._finish('Dry run: nothing was sent to PX4.' if ok else 'Stopped: nothing was sent to PX4.',
                         error=not ok)
            return
        lines = (('MONITOR: shows the attitude and the rate input the source would send, every status period. '
                  'Nothing is sent. Ctrl-C to stop.',) if self.ctrl is None else
                 ('MONITOR: the controller runs on the live state every tick, holding the start position and '
                  'heading, without its integrators. Nothing is sent. Ctrl-C to stop.',
                  'Expected signs:',
                  '  nose down -> pitch rate > 0         right side down -> roll rate < 0',
                  '  turned clockwise (from above) -> yaw rate < 0',
                  '  carried forward -> pitch rate > 0   carried right -> roll rate < 0',
                  '  lifted -> thrust below its level value'))
        for line in lines:
            self.get_logger().info(line)
        self._reset_period_stats(self._now())
        self.last_tick = self._now()
        self._enter('monitor')

    def _evaluate(self, state: State, ref: Reference):
        """The controller's output for one state and reference, without integrating (reset, dt 0), clamped."""
        self.ctrl.reset(state)
        cmd = self.ctrl.update(state, ref, 0.0)
        rates, thrust = tuple(float(v) for v in cmd.rates), float(cmd.thrust)
        if len(rates) != 3 or not all(math.isfinite(v) for v in (*rates, thrust)):
            raise ValueError(f'output not 3 finite rates + a finite thrust: {rates}, {thrust}')
        return self.cfg.limits.apply(RateCommand(rates, thrust))

    def _sign_check(self) -> bool:
        """Runs the controller on the live state for test references and checks the signs of the output."""
        if self.ctrl is None:
            self.get_logger().info('No controller, so no sign check: the source\'s rates + thrust go to PX4 as they are')
            return True
        state, _ = self._state(self._now(), fallback=self.origin)
        x, y, z = state.position
        h = state.heading
        c, s = math.cos(h), math.sin(h)

        def ref(pos, yaw):
            return Reference(position=pos, velocity=(0.0, 0.0, 0.0), yaw=yaw, yawspeed=0.0)

        try:
            base = self._evaluate(state, ref((x, y, z), h))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Controller raised {exc!r}: do not fly this')
            return False
        self.get_logger().info(
            f'Controller on the current state, reference = here: rates {base.rates[0]:+.3f} {base.rates[1]:+.3f} '
            f'{base.rates[2]:+.3f} rad/s, thrust {base.thrust:.3f} (expect about 0 and the hover thrust)')
        cases = (('1 m forward', (x + c, y + s, z), h, 1, -1, 'pitch rate < 0 (nose down)'),
                 ('1 m right', (x - s, y + c, z), h, 0, +1, 'roll rate > 0 (right side down)'),
                 ('30 deg yaw right', (x, y, z), wrap_pi(h + math.radians(30)), 2, +1, 'yaw rate > 0'),
                 ('0.3 m up', (x, y, z - 0.3), h, 3, +1, 'thrust > the reference-here thrust'))
        all_ok = True
        for name, pos, yaw, axis, sign, expect in cases:
            try:
                out = self._evaluate(state, ref(pos, yaw))
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'Controller raised {exc!r}: do not fly this')
                return False
            delta = (out.thrust - base.thrust) if axis == 3 else (out.rates[axis] - base.rates[axis])
            ok = delta * sign > 0.0
            all_ok &= ok
            self.get_logger().info(
                f'  {name:16s}: rates {out.rates[0]:+.3f} {out.rates[1]:+.3f} {out.rates[2]:+.3f} rad/s, thrust '
                f'{out.thrust:.3f} -> expect {expect}: {"OK" if ok else "WRONG"}')
        if all_ok:
            self.get_logger().info('Sign check OK')
        else:
            self.get_logger().error('Sign check FAILED: do not fly this')
        return all_ok

    def _monitor_tick(self, now: float) -> None:
        """Runs the controller every tick, as in flight (so the timing is the real one), prints every status
        period."""
        tick = now - self.last_tick
        self.last_tick = now
        age = max(now - self.att_time, now - self.lpos_time)
        state, replaced = self._state(now, fallback=self.origin)
        t0 = time.perf_counter()
        if self.ctrl is None:
            monitor_text = getattr(self.source, 'monitor_text', None)
            out_text = monitor_text(now) if callable(monitor_text) else 'no controller'
        else:
            try:
                out = self._evaluate(state, Reference(position=self.origin, velocity=(0.0, 0.0, 0.0), yaw=self.yaw0,
                                                      yawspeed=0.0))
            except Exception as exc:  # noqa: BLE001
                self._finish(f'Controller failed: {exc!r}. Stopped: nothing was sent to PX4.', error=True)
                return
            out_text = (f'-> rates {out.rates[0]:+.2f} {out.rates[1]:+.2f} {out.rates[2]:+.2f} rad/s, thrust '
                        f'{out.thrust:.3f}')
        self.period_max_compute = max(self.period_max_compute, time.perf_counter() - t0)
        self.period_max_age = max(self.period_max_age, age)
        self.period_max_tick = max(self.period_max_tick, tick)
        if now - self.last_status_log < self.cfg.status_period_s:
            return
        roll, pitch = roll_pitch_of(state.q)
        dx, dy = state.position[0] - self.origin[0], state.position[1] - self.origin[1]
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        period = now - self.last_status_log
        att_hz = (self.att_count - self.period_att_count) / period
        lpos_hz = (self.lpos_count - self.period_lpos_count) / period
        self.get_logger().info(
            f'[monitor] roll {math.degrees(roll):+5.1f} pitch {math.degrees(pitch):+5.1f} deg, heading '
            f'{math.degrees(wrap_pi(state.heading - self.yaw0)):+5.1f} deg from start | moved fwd {dx * c + dy * s:+.2f} '
            f'right {-dx * s + dy * c:+.2f} up {self.origin[2] - state.position[2]:+.2f} m | {out_text} | attitude '
            f'{att_hz:.0f} Hz, local position {lpos_hz:.0f} Hz, {self._timing_text(period=True)}'
            + (f' | estimate replaced: {", ".join(replaced)}' if replaced else ''))
        self._reset_period_stats(now)


def run_supervisor(name: str, cfg: SupervisorConfig, controller, source, mode: str, ros_args) -> int:
    """Spins the supervisor until it is done or Ctrl-C; returns the exit code."""
    tilt_max = getattr(controller, 'tilt_max', None)
    if tilt_max is not None and not cfg.abort_tilt > tilt_max:
        raise SystemExit(f'{cfg.path}: abort.tilt_deg must be above the controller tilt limit '
                         f'({math.degrees(tilt_max):.0f} deg)')
    # Own SIGINT handling: the ROS context stays valid after Ctrl-C, so the handback can still be published.
    rclpy.init(args=[sys.argv[0]] + list(ros_args), signal_handler_options=SignalHandlerOptions.NO)
    node = RateSupervisor(name, cfg, controller, source, mode)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        if node.mode != 'fly':  # a preview stopped by hand (also while it waits for telemetry) is no failure
            print('\nStopped. Nothing was sent to PX4.', file=sys.stderr)
        elif node.is_flying_phase():
            node.exit_code = 1
            sent = node.emergency_handback()
            print('\nStopped with Ctrl-C while flying. ' + (
                'Sent PX4 position control at the current position; ' if sent else '') +
                'PX4 leaves Offboard after COM_OF_LOSS_T and applies COM_OBL_RC_ACT. Take over in QGC.',
                file=sys.stderr)
        else:
            node.exit_code = 1
            print('\nStopped with Ctrl-C.', file=sys.stderr)
    finally:
        code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code
