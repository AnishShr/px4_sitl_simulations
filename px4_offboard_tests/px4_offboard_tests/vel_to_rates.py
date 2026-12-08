#!/usr/bin/env python3
"""cmd_vel -> body rates + collective thrust, and nothing else: you take off, switch modes and land with QGC (or the
RC); while PX4 is in Offboard this node flies your velocity commands through the config's controller (px4_cascade).

    QGC: arm, Takeoff (MIS_TAKEOFF_ALT), then Offboard
    twist_keys (or any Twist publisher) --cmd_vel--> TwistSource --Reference--> controller --p, q, r, T--> PX4

    ros2 launch px4_offboard_tests vel_to_rates.launch.py [config:=vel_to_rates_carla.yaml] [dry_run:=true]
    ros2 run px4_offboard_tests twist_keys --config vel_to_rates_carla.yaml        # its own terminal

What it does, every 1 / rate_hz:
  - Ready (telemetry fresh, estimate valid, inside the abort height band and fence): it streams an
    OffboardControlMode heartbeat with body_rate only, so QGC can switch PX4 to Offboard. Not ready (on the ground,
    too low, outside the fence ...): no heartbeat, so PX4 refuses Offboard ("not available") and keeps its mode.
  - PX4 in Offboard with rates-only control (vehicle_control_mode, 50 Hz) and armed: it holds the position, height
    and heading where Offboard began, and flies cmd_vel (body FLU) from then on: move / brake / hold per axis group,
    speed and acceleration limits, smooth turns, soft limits that slow it to a stop at the edge of the height band
    and the fence (rate_teleop.py TwistSource). Rates + thrust go to PX4 with every heartbeat.
  - PX4 leaves Offboard (you pick another mode in QGC, or a failsafe): it stops sending rates at once, so PX4's own
    controllers fly. Switch to Offboard again to fly cmd_vel again.
  - Abort (tilt, height band, fence, error from a held position, stale or invalid inputs, controller failure) and
    session.land_topic (x in twist_keys): it asks PX4 for Hold (DO_SET_MODE, AUTO / LOITER) and keeps holding the
    spot itself (the controller, or PX4's position control if the controller failed) until PX4 has left Offboard.
    You land from QGC.
  - Ctrl-C while flying: Hold request + PX4 position control at the current spot, a few times, then exit.
Heights are above PX4's local origin (where its estimator started: the take-off spot in SITL); the fence is around
it too. It never arms, takes off, lands or disarms.

If this node dies while PX4 is in Offboard, PX4 keeps the last rates + thrust until COM_OF_LOSS_T (1 s) and then
takes its failsafe (Position or Hold): keep COM_OF_LOSS_T short.
"""

import argparse
import math
import os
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
    from .rate_control import (OutputLimits, Params, RateCommand, Reference, State, clamp, heading_of,
                               load_controller, reference_problem, tilt_of, wrap_pi)
    from .rate_keys import config_path
    from .rate_supervisor import MODE_NAMES, _error_text
    from .rate_teleop import TwistSource
else:  # run as a file next to rate_control.py, rate_keys.py, rate_supervisor.py and rate_teleop.py
    from rate_control import (OutputLimits, Params, RateCommand, Reference, State, clamp, heading_of,
                              load_controller, reference_problem, tilt_of, wrap_pi)
    from rate_keys import config_path
    from rate_supervisor import MODE_NAMES, _error_text
    from rate_teleop import TwistSource

NAV_OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
# MAV_CMD_DO_SET_MODE for PX4's Hold: custom mode, main mode AUTO (4), sub mode LOITER (3)
HOLD_MODE = (1.0, 4.0, 3.0)
HOLD_RESEND_S = 0.5
NOT_READY_REMINDER_S = 10.0   # an unchanged "not ready" is logged again this often


class VelConfig:
    """The node's part of the YAML config. The TwistSource reads its own sections (cmd_vel, limits, hold,
    soft_limits, session)."""

    def __init__(self, p: Params):
        self.path = p.path
        t = p.section('px4_topics')
        self.topics = {k: str(t.get(k)) for k in (
            'offboard_control_mode', 'trajectory_setpoint', 'vehicle_rates_setpoint', 'vehicle_command',
            'vehicle_local_position', 'vehicle_attitude', 'vehicle_status', 'vehicle_control_mode')}
        self.target_system = int(p.number('target_system'))
        self.rate_hz = p.positive('rate_hz')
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
        if not self.abort_min_height_m < self.abort_max_height_m:
            a.fail(('min_height_m',), 'must be below abort.max_height_m')
        to = p.section('timeouts_s')
        self.timeout_rate_inputs_s = to.positive('rate_inputs')
        self.timeout_control_mode_s = to.positive('control_mode')
        self.timeout_telemetry_s = to.positive('telemetry')
        self.takeoff_altitude_m = None   # for TwistSource: you take off from QGC


class VelToRates(Node):

    def __init__(self, cfg: VelConfig, controller, source: TwistSource, dry_run: bool):
        super().__init__('vel_to_rates')
        self.cfg, self.ctrl, self.source, self.dry_run = cfg, controller, source, dry_run
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        t = cfg.topics
        self.create_subscription(VehicleLocalPosition, t['vehicle_local_position'], self._on_lpos, qos)
        self.create_subscription(VehicleAttitude, t['vehicle_attitude'], self._on_att, qos)
        self.create_subscription(VehicleStatus, t['vehicle_status'], self._on_status, qos)
        self.create_subscription(VehicleControlMode, t['vehicle_control_mode'], self._on_cmode, qos)
        if not dry_run:
            self.offboard_pub = self.create_publisher(OffboardControlMode, t['offboard_control_mode'], qos)
            self.setpoint_pub = self.create_publisher(TrajectorySetpoint, t['trajectory_setpoint'], qos)
            self.rates_pub = self.create_publisher(VehicleRatesSetpoint, t['vehicle_rates_setpoint'], qos)
            self.command_pub = self.create_publisher(VehicleCommand, t['vehicle_command'], qos)
        source.attach(self)

        self.lpos = self.att = self.status = self.cmode = None
        self.lpos_t = self.att_t = self.status_t = self.cmode_t = -math.inf
        self.phase = 'idle'                 # idle | flying | holding
        self.ready_kind = None              # last logged readiness: ready / telemetry / estimate / height / fence
        self.ready_logged = -math.inf
        self.hold_sp = (0.0, 0.0, 0.0, 0.0)
        self.hold_ref = None                # the controller's reference while holding (None: controller failed)
        self.last_hold_cmd = -math.inf
        self.last_tick = 0.0
        self.last_status = 0.0
        self.max_age = self.max_tick = self.max_compute = 0.0
        self.done = False
        self.t_start = self._now()
        self.timer = self.create_timer(1.0 / cfg.rate_hz, self._tick)
        self.get_logger().info(f'Config {cfg.path}{" (dry run: nothing is sent to PX4)" if dry_run else ""}')

    # ---------------------------------------------------------------- inputs

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_lpos(self, msg):
        self.lpos, self.lpos_t = msg, self._now()

    def _on_att(self, msg):
        self.att, self.att_t = msg, self._now()

    def _on_status(self, msg):
        self.status, self.status_t = msg, self._now()

    def _on_cmode(self, msg):
        self.cmode, self.cmode_t = msg, self._now()

    def _state(self, now: float) -> State:
        p, q = self.lpos, tuple(float(v) for v in self.att.q)
        return State(t=now, position=(float(p.x), float(p.y), float(p.z)), velocity=(float(p.vx), float(p.vy),
                     float(p.vz)), acceleration=(float(p.ax), float(p.ay), float(p.az)), q=q, heading=heading_of(q))

    def _mode(self) -> str:
        return MODE_NAMES.get(self.status.nav_state, f'nav_state {self.status.nav_state}')

    def _rates_offboard(self, now: float) -> bool:
        """PX4 is armed, in Offboard and runs only its rate loop (our body_rate heartbeat applied)."""
        m = self.cmode
        return (m is not None and now - self.cmode_t <= self.cfg.timeout_control_mode_s and m.flag_armed
                and m.flag_control_offboard_enabled and m.flag_control_rates_enabled
                and not m.flag_control_attitude_enabled and not m.flag_control_position_enabled)

    def _offboard(self, now: float) -> bool:
        m = self.cmode
        fresh_mode = m is not None and now - self.cmode_t <= self.cfg.timeout_control_mode_s
        return (fresh_mode and m.flag_control_offboard_enabled) or \
            (self.status is not None and self.status.nav_state == NAV_OFFBOARD)

    def _ready(self, now: float):
        """(ready, why not, kind of reason): may PX4 switch to Offboard on our heartbeat?"""
        cfg = self.cfg
        lim = cfg.timeout_telemetry_s
        missing = [n for n, msg, t in (('local position', self.lpos, self.lpos_t), ('attitude', self.att, self.att_t),
                                       ('vehicle status', self.status, self.status_t),
                                       ('control mode', self.cmode, self.cmode_t)) if msg is None or now - t > lim]
        if missing:
            return False, f'no fresh {", ".join(missing)}', 'telemetry'
        p = self.lpos
        if not (p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid):
            return False, 'position / velocity estimate invalid', 'estimate'
        height, dist = -float(p.z), math.hypot(float(p.x), float(p.y))
        if not cfg.abort_min_height_m < height < cfg.abort_max_height_m:
            return False, (f'height {height:.1f} m outside {cfg.abort_min_height_m:g}..{cfg.abort_max_height_m:g} m '
                           f'(take off with QGC first)'), 'height'
        if dist > cfg.abort_fence_radius_m:
            return False, f'{dist:.1f} m from the origin, beyond the {cfg.abort_fence_radius_m:g} m fence', 'fence'
        return True, None, 'ready'

    # --------------------------------------------------------------- outputs

    def _us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def _heartbeat(self, rates: bool) -> None:
        msg = OffboardControlMode()
        msg.timestamp = self._us()
        msg.position, msg.body_rate = not rates, rates
        msg.velocity = msg.acceleration = msg.attitude = False
        self.offboard_pub.publish(msg)

    def _send_rates(self, cmd: RateCommand) -> None:
        msg = VehicleRatesSetpoint()
        msg.timestamp = self._us()
        msg.roll, msg.pitch, msg.yaw = (float(v) for v in cmd.rates)
        msg.thrust_body = [0.0, 0.0, -float(cmd.thrust)]
        msg.reset_integral = False
        self.rates_pub.publish(msg)

    def _send_position(self, x, y, z, yaw) -> None:
        msg = TrajectorySetpoint()
        msg.timestamp = self._us()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = msg.acceleration = msg.jerk = [math.nan] * 3
        msg.yaw, msg.yawspeed = float(yaw), math.nan
        self.setpoint_pub.publish(msg)

    def _send_hold_command(self) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._us()
        msg.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        msg.param1, msg.param2, msg.param3 = HOLD_MODE
        msg.target_system, msg.target_component = self.cfg.target_system, 1
        msg.source_system, msg.source_component = 1, 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def _fly(self, state: State, ref: Reference, dt: float):
        """The controller's command for ref, clamped; None if it failed (logged)."""
        try:
            cmd = self.ctrl.update(state, ref, dt)
            rates, thrust = tuple(float(v) for v in cmd.rates), float(cmd.thrust)
        except Exception as exc:  # noqa: BLE001 (any failure in user code must end in a hold)
            self.get_logger().error(f'controller raised {exc!r}')
            return None
        if len(rates) != 3 or not all(math.isfinite(v) for v in (*rates, thrust)):
            self.get_logger().error(f'controller output not 3 finite rates + a finite thrust: {rates}, {thrust}')
            return None
        return self.cfg.limits.apply(RateCommand(rates, thrust))

    # ----------------------------------------------------------------- flow

    def _engage(self, now: float) -> None:
        state = self._state(now)
        x, y, z = state.position
        try:
            self.ctrl.reset(state)
            self.source.start(now, (x, y, z), state.heading, origin=(0.0, 0.0, 0.0))
        except Exception as exc:  # noqa: BLE001
            self._start_hold(f'controller / source failed to start: {exc!r}', state, controller_ok=False)
            return
        self.phase, self.last_tick, self.last_status = 'flying', now, now
        self.max_age = self.max_tick = self.max_compute = 0.0
        self.get_logger().info(f'PX4 in Offboard (rates only): flying cmd_vel from here, height {-z:.1f} m, heading '
                               f'{math.degrees(state.heading):.0f} deg. Leave Offboard in QGC to hand back to PX4.')

    def _start_hold(self, reason: str, state: State, controller_ok: bool, error: bool = True) -> None:
        x, y, z = state.position
        self.hold_sp = (x, y, z, state.heading)
        self.hold_ref = Reference(position=(x, y, z), velocity=(0.0, 0.0, 0.0), yaw=state.heading,
                                  yawspeed=0.0) if controller_ok else None
        self.phase, self.last_hold_cmd = 'holding', -math.inf
        text = (f'{reason}. Asking PX4 for Hold here; holding until it takes over (then land from QGC, or switch to '
                'Offboard again).')
        if error:   # rclpy: one call site, one severity
            self.get_logger().error('ABORT: ' + text)
        else:
            self.get_logger().info(text)

    def _tick(self) -> None:
        now = self._now()
        if self.dry_run:
            self._dry_tick(now)
            return
        if self.phase == 'flying':
            self._flying_tick(now)
        elif self.phase == 'holding':
            self._holding_tick(now)
        else:
            self._idle_tick(now)

    def _idle_tick(self, now: float) -> None:
        ready, why, kind = self._ready(now)
        if kind != self.ready_kind or (not ready and now - self.ready_logged >= NOT_READY_REMINDER_S):
            self.get_logger().info('Ready: switch PX4 to Offboard in QGC to fly cmd_vel' if ready else
                                   f'Not ready ({why}): no heartbeat, PX4 will refuse Offboard')
            self.ready_kind, self.ready_logged = kind, now
        if not ready:
            return
        if self._rates_offboard(now):
            self._engage(now)
            if self.phase == 'flying':
                self._flying_tick(now)
            return
        self._heartbeat(rates=True)   # lets PX4 switch to Offboard (body rates); no setpoints outside Offboard

    def _flying_tick(self, now: float) -> None:
        cfg = self.cfg
        if not self._rates_offboard(now):
            # PX4 left Offboard (or rates-only control): its own controllers fly; never mix our rates with them
            mode = self._mode() if self.status is not None else '?'
            self.get_logger().info(f'PX4 left Offboard ({mode}): stopped sending rates')
            self.phase, self.ready_kind = 'idle', None
            return
        state = self._state(now)
        age = max(now - self.att_t, now - self.lpos_t)
        p = self.lpos
        if age > cfg.timeout_rate_inputs_s:
            self._start_hold(f'attitude / local position {age * 1000:.0f} ms old', state, controller_ok=True)
            return self._holding_tick(now)
        if not (p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid):
            self._start_hold('position / velocity estimate invalid', state, controller_ok=False)
            return self._holding_tick(now)
        tick = now - self.last_tick
        dt = clamp(tick, 0.0, 2.0 / cfg.rate_hz)
        self.last_tick = now
        try:
            ref = self.source.reference(now, state)
        except Exception as exc:  # noqa: BLE001
            self._start_hold(f'cmd_vel source raised {exc!r}', state, controller_ok=True)
            return self._holding_tick(now)
        if ref is None:
            self._start_hold(f'hold requested ({self.source.land_topic} or session.max_s)', state,
                             controller_ok=True, error=False)
            return self._holding_tick(now)
        ref = ref[0]
        problem = reference_problem(ref)
        if problem:
            self._start_hold(f'invalid reference ({problem})', state, controller_ok=True)
            return self._holding_tick(now)
        t0 = time.perf_counter()
        cmd = self._fly(state, ref, dt)
        compute = time.perf_counter() - t0
        if cmd is None:
            self._start_hold('controller failed', state, controller_ok=False)
            return self._holding_tick(now)
        self._heartbeat(rates=True)   # the heartbeat and the rates always go together
        self._send_rates(cmd)

        x, y, z = state.position
        tilt = tilt_of(state.q)
        err_xy = math.hypot(ref.position[0] - x, ref.position[1] - y)   # NaN while flying a velocity
        err_z = z - ref.position[2]
        err_yaw = wrap_pi(state.heading - ref.yaw) if math.isfinite(ref.yaw) else math.nan
        height, dist = -z, math.hypot(x, y)
        reason = None
        if tilt > cfg.abort_tilt:
            reason = f'tilt {math.degrees(tilt):.0f} deg > {math.degrees(cfg.abort_tilt):.0f}'
        elif err_xy > cfg.abort_position_error_m:
            reason = f'{err_xy:.2f} m from the held position > {cfg.abort_position_error_m:.2f}'
        elif abs(err_z) > cfg.abort_altitude_error_m:
            reason = f'altitude error {err_z:+.2f} m (+ = low) beyond {cfg.abort_altitude_error_m:.2f}'
        elif not cfg.abort_min_height_m < height < cfg.abort_max_height_m:
            reason = f'height {height:.2f} m outside {cfg.abort_min_height_m:g}..{cfg.abort_max_height_m:g}'
        elif dist > cfg.abort_fence_radius_m:
            reason = f'{dist:.2f} m from the origin > fence {cfg.abort_fence_radius_m:g}'
        if reason:
            self._start_hold(reason, state, controller_ok=True)
            return self._holding_tick(now)   # the Hold request goes out in this tick
        self.max_age, self.max_tick = max(self.max_age, age), max(self.max_tick, tick)
        self.max_compute = max(self.max_compute, compute)
        if now - self.last_status >= cfg.status_period_s:
            r = cmd.rates
            self.get_logger().info(
                f'[rate] {_error_text(state, ref, err_xy, err_z, err_yaw)} | height {height:.1f} m, {dist:.1f} m out | '
                f'tilt {math.degrees(tilt):.1f} deg | thrust {cmd.thrust:.3f} | rates {r[0]:+.2f} {r[1]:+.2f} '
                f'{r[2]:+.2f} rad/s | inputs <= {self.max_age * 1000:.0f} ms old, tick <= {self.max_tick * 1000:.0f} '
                f'ms, controller <= {self.max_compute * 1000:.1f} ms')
            self.last_status = now
            self.max_age = self.max_tick = self.max_compute = 0.0

    def _holding_tick(self, now: float) -> None:
        if not self._offboard(now):
            mode = self._mode() if self.status is not None else '?'
            self.get_logger().info(f'PX4 is in {mode}: it flies now. Land from QGC, or switch to Offboard again')
            self.phase, self.ready_kind = 'idle', None
            return
        if now - self.last_hold_cmd >= HOLD_RESEND_S:
            self._send_hold_command()
            self.last_hold_cmd = now
        cmd = None
        if self.hold_ref is not None and self._rates_offboard(now) and now - self.att_t <= 0.5 \
                and now - self.lpos_t <= 0.5:
            cmd = self._fly(self._state(now), self.hold_ref, clamp(now - self.last_tick, 0.0, 2.0 / self.cfg.rate_hz))
            self.last_tick = now
            if cmd is None:
                self.hold_ref = None
        if cmd is not None:
            self._heartbeat(rates=True)
            self._send_rates(cmd)
        else:   # PX4's position control at the hold point (it applies the switch at once with the Hold request)
            self._heartbeat(rates=False)
            self._send_position(*self.hold_sp)

    def emergency_hold(self) -> None:
        """Ctrl-C: if PX4 flies our commands, ask for Hold and give PX4 position control here, a few times."""
        if self.dry_run or self.phase == 'idle' or self.lpos is None or self.att is None:
            return
        q = tuple(float(v) for v in self.att.q)
        sp = (float(self.lpos.x), float(self.lpos.y), float(self.lpos.z), heading_of(q))
        try:
            for _ in range(3):
                self._send_hold_command()
                self._heartbeat(rates=False)
                self._send_position(*sp)
        except Exception:  # noqa: BLE001 (the context may be gone)
            pass

    def _dry_tick(self, now: float) -> None:
        """Dry run: once all four PX4 topics have arrived (or after 4 x timeouts_s.telemetry), say whether it would
        be ready, and stop."""
        have_all = all(m is not None for m in (self.lpos, self.att, self.status, self.cmode))
        if not have_all and now - self.t_start <= 4 * self.cfg.timeout_telemetry_s:
            return
        if self.lpos is not None:
            p = self.lpos
            self.get_logger().info(f'PX4: {self._mode() if self.status else "?"}, height {-p.z:.1f} m, '
                                   f'{math.hypot(p.x, p.y):.1f} m from the origin')
        ready, why, _ = self._ready(now)
        self.get_logger().info('Ready: it would stream the body-rate heartbeat now' if ready else f'Not ready: {why}')
        self.done = True


def main() -> int:
    parser = argparse.ArgumentParser(description='cmd_vel -> body rates + thrust while PX4 is in Offboard (you take '
                                                 'off and land with QGC).')
    parser.add_argument('--config', required=True, help="YAML settings: a bare file name is looked up in this "
                                                        "package's config folder, a path is used as given")
    parser.add_argument('--dry-run', action='store_true', help='check telemetry, print the plan and whether it '
                                                               'would be ready, exit; send nothing')
    args, ros_args = parser.parse_known_args()
    p = Params.load(config_path(args.config))
    cfg = VelConfig(p)
    source = TwistSource(p, cfg)
    controller = load_controller(p.get('controller', 'type'), p.section('controller', 'params'), cfg.limits)

    rclpy.init(args=[sys.argv[0]] + list(ros_args), signal_handler_options=SignalHandlerOptions.NO)
    node = VelToRates(cfg, controller, source, args.dry_run)
    log = node.get_logger()
    log.info(f'Controller: {controller.describe()}')
    for line in source.describe((0.0, 0.0, 0.0), 0.0)[:2]:
        log.info(line.strip() + ' (fence and heights from PX4\'s local origin)')
    log.info(f'Output limits: thrust {cfg.limits.thrust_min:.2f}..{cfg.limits.thrust_max:.2f}, rates '
             f'{math.degrees(cfg.limits.rate_max_rp):.0f} / {math.degrees(cfg.limits.rate_max_yaw):.0f} deg/s. Abort '
             f'(PX4 Hold): tilt {math.degrees(cfg.abort_tilt):.0f} deg, {cfg.abort_position_error_m:g} m, altitude '
             f'{cfg.abort_altitude_error_m:g} m, height {cfg.abort_min_height_m:g}..{cfg.abort_max_height_m:g} m, fence '
             f'{cfg.abort_fence_radius_m:g} m')
    log.info(f'Hold request: ros2 topic pub --once {source.land_topic} std_msgs/msg/Empty (x in twist_keys)')
    code = 0
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.emergency_hold()
        log.info('Ctrl-C: stopped' + ('' if node.phase == 'idle' else ' (asked PX4 for Hold at the current spot)'))
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
