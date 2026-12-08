#!/usr/bin/env python3
"""Manual body-rate flight: you send the body rates p, q, r and the collective thrust T, nothing else. PX4 takes
off, then every command you publish goes to PX4 as it is (after the supervisor's checks and output limits), and
PX4 lands at the end.

    rate_keys (keyboard) or your own node --VehicleRatesSetpoint on rate_input.topic--> ManualRateSource
        --> rate_supervisor (checks, output limits, heartbeat) --> /fmu/in/vehicle_rates_setpoint --> PX4

No controller runs here: no position, velocity or attitude loop. You fly it as in PX4's Acro mode. A rate turns
the drone while it is sent, and 0 stops the turn but keeps the tilt. T is the collective thrust (about 0.744 hovers
the x500_d435i: more climbs, less sinks, and a tilted drone needs more to hold its height).

Input: px4_msgs/msg/VehicleRatesSetpoint on rate_input.topic, with the fields PX4 itself uses:
    roll, pitch, yaw   body rates p, q, r [rad/s], FRD: + = right side down, nose up, nose right
    thrust_body        [0, 0, -T], T normalized 0..1 (the thrust points up, along body -z)
Publish it at a steady rate (rate_keys: keys.publish_hz). After PX4's take-off and settle, PX4 keeps holding the
hover point until commands arrive (at most rate_input.wait_s, else it lands). During rate control, commands older
than rate_input.timeout_s are an abort. A message with NaN / inf, a sideways thrust or T outside 0..1 is ignored,
so it counts as missing.

The session ends (PX4 holds the spot handback_s, then lands on it) on the first of:
    the land topic (session.land_topic, std_msgs/Empty; x in rate_keys)
    session.max_s after rate control started
Any abort limit (tilt, height, fence, stale input) hands back to PX4 the same way, with exit code 1. The position and
altitude error limits don't apply: there is no reference position.

    ros2 launch px4_offboard_tests rate_manual.launch.py [config:=...] [dry_run:=true | monitor:=true]
    ros2 run px4_offboard_tests rate_keys                   # own terminal: the keyboard (see rate_keys.py)
    # or by hand, e.g. level hover thrust, no turning:
    ros2 topic pub -r 50 /rate_manual/cmd px4_msgs/msg/VehicleRatesSetpoint "{thrust_body: [0.0, 0.0, -0.744]}"

Runs without the package too (only px4_msgs sourced), with rate_supervisor.py and rate_control.py in its folder:
    python3 rate_manual.py --config <yaml> [--dry-run | --monitor]
"""

import argparse
import math
import os
import sys

from px4_msgs.msg import VehicleRatesSetpoint
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

if __package__:
    from .rate_control import Params, RateCommand, SourceAbort
    from .rate_supervisor import SupervisorConfig, run_supervisor
else:  # run as a file next to rate_supervisor.py and rate_control.py
    from rate_control import Params, RateCommand, SourceAbort
    from rate_supervisor import SupervisorConfig, run_supervisor


def default_config() -> str:
    """This package's config/rate_manual_sitl.yaml, when no --config is given (looked up only then)."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', 'rate_manual_sitl.yaml')
    except PackageNotFoundError:
        raise SystemExit('px4_offboard_tests is not installed here: give the settings file with --config <yaml>')


def parse_rate_command(msg):
    """(rates (p, q, r), T) from a VehicleRatesSetpoint, or (None, why it can't be flown)."""
    rates = (float(msg.roll), float(msg.pitch), float(msg.yaw))
    tb = [float(v) for v in msg.thrust_body]
    if not all(math.isfinite(v) for v in (*rates, *tb)):
        return None, 'NaN or inf in it'
    if tb[0] != 0.0 or tb[1] != 0.0:
        return None, f'thrust_body x / y must be 0, got {tb[0]:.3f} / {tb[1]:.3f}'
    if not 0.0 < -tb[2] <= 1.0:
        return None, f'thrust_body z {tb[2]:.3f}: it must be -T with T in 0..1 (negative = up)'
    return (rates, -tb[2]), None


class ManualRateSource:
    """Reference source that gives body rates + thrust directly (RateCommand), so no controller runs. See the
    module docstring."""

    def __init__(self, p: Params, cfg: SupervisorConfig):
        r = p.section('rate_input')
        self.topic = str(r.get('topic'))
        self.timeout_s = r.positive('timeout_s')
        self.wait_s = r.positive('wait_s')     # the supervisor reads it (settle phase, see wait_text)
        if self.timeout_s < 2.0 / cfg.rate_hz:
            r.fail(('timeout_s',), f'must be at least two control ticks ({2.0 / cfg.rate_hz:.2f} s)')

        se = p.section('session')
        self.max_s = se.positive('max_s')
        self.land_topic = str(se.get('land_topic'))

        self.limits = cfg.limits
        self.log = None
        self.clock = None
        self.cmd = None                  # ((p, q, r), T) of the latest valid message
        self.cmd_time = -math.inf
        self.land_requested = False
        self.started = False
        self.t0 = 0.0

    # ---------------------------------------------------------------- inputs (supervisor node's executor)

    def attach(self, node) -> None:
        self.log = node.get_logger()
        self.clock = node.get_clock()
        # Best effort matches both reliable (ros2 topic pub) and best-effort (rate_keys) publishers
        cmd_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(VehicleRatesSetpoint, self.topic, self._on_cmd, cmd_qos)
        land_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(Empty, self.land_topic, self._on_land, land_qos)

    def _now(self) -> float:
        return self.clock.now().nanoseconds * 1e-9

    def _on_cmd(self, msg) -> None:
        cmd, problem = parse_rate_command(msg)
        if cmd is None:
            self.log.warn(f'{self.topic}: message ignored, {problem}', throttle_duration_sec=2.0)
            return
        self.cmd = cmd
        self.cmd_time = self._now()   # receive time: the publisher's stamp may be on another clock

    def _on_land(self, _msg) -> None:
        if self.started and not self.land_requested:
            self.land_requested = True
            self.log.info(f'Land requested on {self.land_topic}')
        elif not self.started:
            self.log.warn(f'{self.land_topic} ignored: rate control has not started', throttle_duration_sec=2.0)

    # ---------------------------------------------------------------- reference source

    def describe(self, hover, yaw0) -> list:
        lim = self.limits
        return [f'Manual body rates + thrust from {self.topic} (px4_msgs/VehicleRatesSetpoint), sent as they are, '
                f'for at most {self.max_s:.0f} s',
                f'  clamped to {math.degrees(lim.rate_max_rp):.0f} deg/s roll and pitch, '
                f'{math.degrees(lim.rate_max_yaw):.0f} deg/s yaw, thrust {lim.thrust_min:.2f}..{lim.thrust_max:.2f}',
                f'  PX4 holds the hover point until commands arrive (at most {self.wait_s:.0f} s); commands older '
                f'than {self.timeout_s:.2f} s during rate control = abort',
                f'  end: x in rate_keys, or ros2 topic pub --once {self.land_topic} std_msgs/msg/Empty']

    def wait_text(self, now: float):
        """None once fresh commands arrive; until then why the handover waits."""
        if self.cmd is None:
            return f'no command on {self.topic} yet (start rate_keys)'
        age = now - self.cmd_time
        if age > self.timeout_s:
            return f'the last command on {self.topic} is {age:.1f} s old'
        return None

    def start(self, now: float, hover, yaw0: float) -> None:
        self.started = True
        self.t0 = now
        self.log.info('Manual rates: your p, q, r and T fly the drone now (no controller)')

    def reference(self, now: float, state):
        if self.land_requested:
            return None
        if now - self.t0 >= self.max_s:
            self.log.info(f'Manual session reached session.max_s {self.max_s:.0f} s')
            return None
        age = now - self.cmd_time
        if self.cmd is None or age > self.timeout_s:
            raise SourceAbort(f'rate input on {self.topic} {age:.2f} s old (rate_input.timeout_s '
                              f'{self.timeout_s:.2f})')
        rates, thrust = self.cmd
        return RateCommand(rates, thrust), 'Manual rates'

    def monitor_text(self, now: float) -> str:
        if self.cmd is None:
            return f'input: none yet on {self.topic}'
        (p, q, r), t = self.cmd
        return (f'input p {p:+.2f} q {q:+.2f} r {r:+.2f} rad/s, T {t:.3f} '
                f'({(now - self.cmd_time) * 1000:.0f} ms old)')


def main() -> int:
    parser = argparse.ArgumentParser(description='Manual body rates + thrust: PX4 takes off, your p, q, r, T fly '
                                                 'the drone (no controller), PX4 lands.')
    parser.add_argument('--config', help="YAML settings file (default: this package's config/"
                                         'rate_manual_sitl.yaml, only when the package is installed)')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--dry-run', action='store_true', help='check telemetry, print the plan, exit; send nothing')
    group.add_argument('--monitor', action='store_true',
                       help='the dry run, then the attitude and your rate input until Ctrl-C; send nothing')
    args, ros_args = parser.parse_known_args()

    p = Params.load(os.path.abspath(args.config or default_config()))
    cfg = SupervisorConfig(p)
    source = ManualRateSource(p, cfg)
    mode = 'monitor' if args.monitor else 'dry_run' if args.dry_run else 'fly'
    return run_supervisor('rate_manual', cfg, None, source, mode, ros_args)


if __name__ == '__main__':
    sys.exit(main())
