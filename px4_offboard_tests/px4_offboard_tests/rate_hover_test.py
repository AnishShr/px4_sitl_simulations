#!/usr/bin/env python3
"""PX4 body-rate hover test over uXRCE-DDS: PX4 takes off, a body-rate controller hovers and flies setpoint steps
with body rates + collective thrust, PX4 lands.

The pieces:
  rate_supervisor.py  the safety supervisor node: take-off with PX4, handover to body_rate (waits for PX4 to
                      confirm), checks and abort limits, handback, Land, Ctrl-C. The same for every controller.
  rate_control.py     the controller interface, and px4_cascade (PX4's own loop structure and default gains).
                      config controller.type picks the controller: px4_cascade or "module:Class" of your own.
  this file           the reference source: hover at the hover point, then the config's steps (offsets forward
                      / right / up / yaw from the hover point), each held for its hold_s.

All settings live in a YAML file (no defaults in code).

    ros2 launch px4_offboard_tests rate_hover_test.launch.py [config:=...] [dry_run:=true | monitor:=true]
    ros2 run px4_offboard_tests rate_hover_test --config <yaml> [--dry-run | --monitor]

--dry-run: checks telemetry, prints the plan and runs the controller on the live state for a few test references
           (forward, right, up, yaw), printing whether the rates and thrust have the expected signs; exits.
--monitor: the same, then the controller's output on the live state, printed until Ctrl-C, with the loop timing.
Neither sends anything to PX4.

"""

import argparse
import math
import os
import sys

if __package__:
    from .rate_control import Params, Reference, load_controller, wrap_pi
    from .rate_supervisor import SupervisorConfig, run_supervisor
else:  # run as a file next to rate_supervisor.py and rate_control.py
    from rate_control import Params, Reference, load_controller, wrap_pi
    from rate_supervisor import SupervisorConfig, run_supervisor


def default_config() -> str:
    """This package's config/rate_hover_test_sitl.yaml, when no --config is given (looked up only then, so the files
    also run on their own)."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', 'rate_hover_test_sitl.yaml')
    except PackageNotFoundError:
        raise SystemExit('px4_offboard_tests is not installed here: give the settings file with --config <yaml>')


class StepSequence:
    """Reference source: the hover point for rate_hover_s, then each step for its hold_s. A step is an offset from
    the hover point (forward / right along the start heading, up, yaw_deg + = clockwise from above). References
    are positions at rest (zero velocity and yawspeed feed-forward)."""

    def __init__(self, p: Params, cfg: SupervisorConfig):
        hover_s = p.positive('rate_hover_s')
        raw = p.get('steps')
        if not isinstance(raw, list):
            raise SystemExit(f'{p.path}: "steps" must be a list ([] for a plain hover)')
        segments = [(f'Hover ({hover_s:.1f} s)', 0.0, 0.0, 0.0, 0.0, hover_s)]
        for i, s in enumerate(raw, 1):
            if not isinstance(s, dict):
                raise SystemExit(f'{p.path}: steps[{i}] must be a mapping')
            step = Params(s, p.path, f'steps[{i}]')
            f, r, u = step.number('forward'), step.number('right'), step.number('up')
            dyaw, hold = math.radians(step.number('yaw_deg')), step.positive('hold_s')
            cfg.check_offset(f'steps[{i}]', f, r, u)
            parts = [f'{v:+.2f} m {name}' for v, name in ((f, 'forward'), (r, 'right'), (u, 'up')) if v != 0.0]
            if dyaw != 0.0:
                parts.append(f'{math.degrees(dyaw):+.0f} deg yaw')
            what = ', '.join(parts) or 'back to the hover point'
            segments.append((f'Step {i}/{len(raw)} ({what}, {hold:.1f} s)', f, r, u, dyaw, hold))
        self.segments = segments
        self.n_steps = len(raw)
        self.t0 = 0.0
        self.hover = (0.0, 0.0, 0.0)
        self.yaw0 = 0.0

    def _point(self, hover, yaw0, f, r, u, dyaw):
        c, s = math.cos(yaw0), math.sin(yaw0)
        return (hover[0] + f * c - r * s, hover[1] + f * s + r * c, hover[2] - u), wrap_pi(yaw0 + dyaw)

    def describe(self, hover, yaw0) -> list:
        total = sum(seg[5] for seg in self.segments)
        lines = [f'{self.segments[0][0]} + {self.n_steps} steps ({total:.0f} s in all):']
        for name, f, r, u, dyaw, _ in self.segments:
            (x, y, z), yaw = self._point(hover, yaw0, f, r, u, dyaw)
            lines.append(f'  {name}: NED ({x:.2f}, {y:.2f}, {z:.2f}) m, yaw {math.degrees(yaw):.0f} deg')
        return lines

    def start(self, now: float, hover, yaw0: float) -> None:
        self.t0, self.hover, self.yaw0 = now, hover, yaw0

    def reference(self, now: float, state):
        end = self.t0
        for name, f, r, u, dyaw, length in self.segments:
            end += length
            if now < end:
                position, yaw = self._point(self.hover, self.yaw0, f, r, u, dyaw)
                return Reference(position=position, velocity=(0.0, 0.0, 0.0), yaw=yaw, yawspeed=0.0), name
        return None


def main() -> int:
    parser = argparse.ArgumentParser(description='PX4 body-rate hover test: PX4 takes off, a body-rate controller '
                                                 'hovers and flies steps, PX4 lands.')
    parser.add_argument('--config', help="YAML settings file (default: this package's config/"
                                         'rate_hover_test_sitl.yaml, only when the package is installed)')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--dry-run', action='store_true',
                       help='check telemetry, print the plan and the controller sign check, exit; send nothing')
    group.add_argument('--monitor', action='store_true',
                       help='the dry run, then the controller output on the live state until Ctrl-C; send nothing')
    args, ros_args = parser.parse_known_args()

    p = Params.load(os.path.abspath(args.config or default_config()))
    cfg = SupervisorConfig(p)
    controller = load_controller(p.get('controller', 'type'), p.section('controller', 'params'), cfg.limits)
    source = StepSequence(p, cfg)
    mode = 'monitor' if args.monitor else 'dry_run' if args.dry_run else 'fly'
    return run_supervisor('rate_hover_test', cfg, controller, source, mode, ros_args)


if __name__ == '__main__':
    sys.exit(main())
