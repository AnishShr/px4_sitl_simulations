#!/usr/bin/env python3
"""Checks the simulated D435i's streams: rates, gaps, stereo pairs and IMU sync.

Subscribes to infra1, infra2 and the camera IMU (topics from the d435i section of the
sitl config) and reports every d435i.check.report_s, for the frames since the last report:
  - each stream's rate from its stamps, and its smallest / largest gap between stamps
  - stereo pairs: infra1 frames with an infra2 frame at exactly the same stamp
  - IMU sync: infra1 frames with an IMU sample at exactly the same stamp, and the largest
    distance from a frame to its nearest IMU sample
and, once per stream, its frame_id.

A frame is judged once d435i.check.settle_s of newer IMU data has arrived, so its infra2
partner and IMU sample have had time to come in. Stamps are Gazebo's simulation time; the
check only compares stamps, so it doesn't need use_sim_time.

    ros2 run px4_offboard_tests stereo_imu_check --config sitl.yaml

--config: a bare file name is looked up in this package's config folder; a path is used as given.
"""

import argparse
import bisect
import os
import sys
from collections import deque

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu

NS = 1_000_000_000


def resolve_config(value):
    path = os.path.expanduser(value)
    if os.sep not in path:
        path = os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', path)
    if not os.path.isfile(path):
        raise SystemExit(f'config not found: {path}')
    return path


def get(raw, path, dotted):
    node = raw
    for key in dotted.split('.'):
        if not isinstance(node, dict) or key not in node:
            raise SystemExit(f'{path}: missing key "{dotted}"')
        node = node[key]
    return node


def stamp_ns(msg):
    return msg.header.stamp.sec * NS + msg.header.stamp.nanosec


def gaps_ms(stamps):
    d = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
    return (min(d), max(d)) if d else (float('nan'), float('nan'))


def rate_hz(stamps):
    if len(stamps) < 2 or stamps[-1] == stamps[0]:
        return float('nan')
    return (len(stamps) - 1) * NS / (stamps[-1] - stamps[0])


class StereoImuCheck(Node):

    def __init__(self, path):
        super().__init__('stereo_imu_check')
        with open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
        topics = {k: str(get(raw, path, f'd435i.ros.{k}')) for k in ('infra1_image', 'infra2_image', 'imu')}
        self.report_s = float(get(raw, path, 'd435i.check.report_s'))
        self.settle_ns = int(float(get(raw, path, 'd435i.check.settle_s')) * NS)

        self.infra1 = deque()      # stamps not judged yet
        self.infra2 = deque()      # recent stamps (for pairing)
        self.imu = deque()         # recent stamps, in arrival order
        self.seen = {}             # stream -> frame_id, logged once
        self.window = {'infra1': [], 'infra2': [], 'imu': []}   # stamps since the last report
        self.totals = {'frames': 0, 'paired': 0, 'imu_exact': 0}

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=50)
        self.create_subscription(Image, topics['infra1_image'], lambda m: self._on(m, 'infra1'), qos)
        self.create_subscription(Image, topics['infra2_image'], lambda m: self._on(m, 'infra2'), qos)
        imu_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=1000)
        self.create_subscription(Imu, topics['imu'], lambda m: self._on(m, 'imu'), imu_qos)
        self.create_timer(self.report_s, self._report)
        self.get_logger().info(f'Listening to {topics["infra1_image"]}, {topics["infra2_image"]}, '
                               f'{topics["imu"]}; report every {self.report_s:g} s')

    def _on(self, msg, stream):
        if stream not in self.seen:
            self.seen[stream] = msg.header.frame_id
            self.get_logger().info(f'{stream}: first message, frame_id "{msg.header.frame_id}"')
        t = stamp_ns(msg)
        buf = {'infra1': self.infra1, 'infra2': self.infra2, 'imu': self.imu}[stream]
        if buf and t < buf[-1]:
            self.get_logger().warn(f'{stream}: stamp went back {(buf[-1] - t) / 1e6:.1f} ms '
                                   f'(simulation restarted?); starting over')
            for b in (self.infra1, self.infra2, self.imu):
                b.clear()
            for w in self.window.values():
                w.clear()
        buf.append(t)
        self.window[stream].append(t)

    def _report(self):
        if not self.imu:
            self.get_logger().warn('No IMU messages yet')
            return
        newest = self.imu[-1]
        imu_sorted = list(self.imu)
        infra2 = set(self.infra2)
        judged = paired = exact = 0
        worst_ns = 0
        while self.infra1 and self.infra1[0] <= newest - self.settle_ns:
            t = self.infra1.popleft()
            judged += 1
            paired += t in infra2
            i = bisect.bisect_left(imu_sorted, t)
            near = min((abs(imu_sorted[j] - t) for j in (i - 1, i) if 0 <= j < len(imu_sorted)),
                       default=None)
            if near == 0:
                exact += 1
            elif near is not None:
                worst_ns = max(worst_ns, near)
        # Keep only what later frames can still be compared with.
        horizon = newest - 2 * self.settle_ns - NS
        for b in (self.infra2, self.imu):
            while b and b[0] < horizon:
                b.popleft()

        self.totals['frames'] += judged
        self.totals['paired'] += paired
        self.totals['imu_exact'] += exact
        parts = []
        for stream in ('infra1', 'infra2', 'imu'):
            s = self.window[stream]
            lo, hi = gaps_ms(s)
            parts.append(f'{stream} {rate_hz(s):.2f} Hz (gaps {lo:.1f}-{hi:.1f} ms)')
            self.window[stream] = s[-1:]     # the last stamp starts the next window's gaps
        tot = self.totals
        line = (f'sim {newest / NS:.3f} s | ' + ', '.join(parts)
                + f' | stereo pairs {paired}/{judged} | IMU sample at the frame stamp {exact}/{judged}'
                + (f' (worst offset {worst_ns / 1e6:.3f} ms)' if exact < judged else '')
                + f' | total {tot["paired"]}/{tot["frames"]} pairs, {tot["imu_exact"]}/{tot["frames"]} IMU')
        if judged and paired == judged and exact == judged:
            self.get_logger().info(line)
        else:
            self.get_logger().warn(line)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Check the simulated D435i: rates, stereo pairs, IMU sync.')
    parser.add_argument('--config', required=True, help='sitl config with a d435i section')
    args, ros_args = parser.parse_known_args(argv)
    path = resolve_config(args.config)
    rclpy.init(args=ros_args)
    node = StereoImuCheck(path)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
