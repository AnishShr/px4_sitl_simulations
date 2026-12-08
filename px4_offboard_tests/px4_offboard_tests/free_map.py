#!/usr/bin/env python3
"""An empty map for Nav2: every cell free, published once on a latched topic.

Used when there is no map yet (nav2.map_yaml empty): Nav2's planner then plans straight
lines, and the map's edges limit where goals are accepted. The map is size_m x size_m at
resolution_m, centred on the map frame's origin (where PX4's estimator started).

A plain node rather than Nav2's map_server: map_server is a lifecycle node, and on
2026-11-24 one lost lifecycle reply left Nav2 without a map. A
transient-local publisher has no reply to lose; Nav2's costmaps get the map whenever
they start.

Started by nav2.launch.py with --config <nav2 config>; it reads free_map and px4_tf.frames.map.
"""

import argparse
import array
import sys

import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)  # as map_server publishes


def get(raw, path, *keys):
    node = raw
    for key in keys:
        if not isinstance(node, dict) or key not in node:
            raise SystemExit(f'{path}: missing key "{".".join(keys)}"')
        node = node[key]
    return node


class FreeMap(Node):

    def __init__(self, topic: str, frame: str, size_m: float, resolution_m: float):
        super().__init__('free_map')
        cells = int(round(size_m / resolution_m))
        msg = OccupancyGrid()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = resolution_m
        msg.info.width = msg.info.height = cells
        msg.info.origin.position.x = msg.info.origin.position.y = -cells * resolution_m / 2.0
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', bytes(cells * cells))  # 0 = free
        self.publisher = self.create_publisher(OccupancyGrid, topic, MAP_QOS)
        self.publisher.publish(msg)
        self.get_logger().info(
            f'Empty map on {self.publisher.topic_name}: {cells} x {cells} cells of '
            f'{resolution_m} m ({cells * resolution_m:.1f} m square) in {frame}, centred on its origin')


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Empty latched map for Nav2.')
    parser.add_argument('--config', required=True, help='YAML with free_map and px4_tf.frames.map')
    args, ros_args = parser.parse_known_args(argv)
    try:
        with open(args.config, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    except OSError as exc:
        raise SystemExit(f'Cannot read config {args.config}: {exc}')
    topic = str(get(raw, args.config, 'free_map', 'topic'))
    frame = str(get(raw, args.config, 'px4_tf', 'frames', 'map'))
    size_m = float(get(raw, args.config, 'free_map', 'size_m'))
    resolution_m = float(get(raw, args.config, 'free_map', 'resolution_m'))
    if not (size_m > 0.0 and resolution_m > 0.0):
        raise SystemExit(f'{args.config}: free_map.size_m and resolution_m must be > 0')

    rclpy.init(args=ros_args)
    node = FreeMap(topic, frame, size_m, resolution_m)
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
