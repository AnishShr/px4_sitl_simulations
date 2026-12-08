#!/usr/bin/env python3
"""A fixed waypoint mission through Nav2's waypoint follower (FollowWaypoints).

Reads the waypoints from the YAML, publishes them as markers for RViz, waits until PX4 is armed
and in Offboard (you take off and switch mode in QGC, as for teleop), then sends them all as
one FollowWaypoints goal and logs each waypoint as it is reached. It never arms, takes off,
changes mode or lands.

- Waypoint yaw: given, or along the next leg (the last waypoint: along its own leg), so the drone
  turns at each corner.
- If PX4 leaves Offboard or disarms during the mission (a takeover in QGC), the
  goal is cancelled and the node exits; it is not resent.
- Ctrl+C cancels the goal too. The drone then holds (teleop brakes when cmd_vel stops).

    ros2 launch px4_offboard_tests mission.launch.py [config:=mission_orchard.yaml] [dry_run:=true]

--dry-run checks the waypoints, publishes the markers and logs the route, and sends nothing.
--config: a bare file name is looked up in this package's config folder; a path is used as given.
"""

import argparse
import math
import os
import sys
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import FollowWaypoints
from px4_msgs.msg import VehicleStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker, MarkerArray


def resolve_config(value):
    path = os.path.expanduser(value)
    if os.sep not in path:
        path = os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', path)
    if not os.path.isfile(path):
        raise SystemExit(f'config not found: {path}')
    return path


class Config:
    def __init__(self, path):
        self.path = path
        with open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
        self.raw = raw

    def get(self, dotted):
        node = self.raw
        for key in dotted.split('.'):
            if not isinstance(node, dict) or key not in node:
                raise SystemExit(f'{self.path}: missing key "{dotted}"')
            node = node[key]
        return node

    def number(self, dotted):
        v = self.get(dotted)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise SystemExit(f'{self.path}: "{dotted}" must be a number, got {v!r}')
        return float(v)


def route(cfg):
    """[(x, y, yaw rad)] from mission.waypoints, checked against mission.bounds_m."""
    raw = cfg.get('mission.waypoints')
    bounds = cfg.get('mission.bounds_m')
    if not isinstance(bounds, list) or len(bounds) != 4:
        raise SystemExit(f'{cfg.path}: mission.bounds_m must be [x min, x max, y min, y max]')
    xmin, xmax, ymin, ymax = map(float, bounds)
    if not isinstance(raw, list) or not raw:
        raise SystemExit(f'{cfg.path}: mission.waypoints must be a non-empty list of [x, y] or [x, y, yaw_deg]')
    pts = []
    for i, w in enumerate(raw):
        if (not isinstance(w, list) or len(w) not in (2, 3)
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in w)):
            raise SystemExit(f'{cfg.path}: waypoint {i}: {w!r} is not [x, y] or [x, y, yaw_deg]')
        x, y = float(w[0]), float(w[1])
        if not (xmin <= x <= xmax and ymin <= y <= ymax):
            raise SystemExit(f'{cfg.path}: waypoint {i} ({x}, {y}) is outside bounds_m {bounds}')
        pts.append((x, y, math.radians(float(w[2])) if len(w) == 3 else None))
    out = []
    for i, (x, y, yaw) in enumerate(pts):
        if yaw is None:
            a, b = (pts[i], pts[i + 1]) if i + 1 < len(pts) else (pts[i - 1] if i else None, pts[i])
            if a is None or math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-6:
                raise SystemExit(f'{cfg.path}: waypoint {i}: give a yaw (no leg to face along)')
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        out.append((x, y, yaw))
    return out


class Mission(Node):

    def __init__(self, cfg, waypoints, dry_run):
        super().__init__('waypoint_mission')
        self.cfg, self.waypoints, self.dry_run = cfg, waypoints, dry_run
        self.frame = str(cfg.get('mission.frame'))
        self.armed = self.offboard = False
        self.status_seen = False
        self.current = -1
        status_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(VehicleStatus, str(cfg.get('mission.vehicle_status_topic')),
                                 self._on_status, status_qos)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.markers = self.create_publisher(MarkerArray, str(cfg.get('mission.markers_topic')), latched)
        self.client = ActionClient(self, FollowWaypoints, str(cfg.get('mission.action')))

    def _on_status(self, msg):
        self.status_seen = True
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.offboard = msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def poses(self):
        out = []
        for x, y, yaw in self.waypoints:
            p = PoseStamped()
            p.header.frame_id = self.frame
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            out.append(p)
        return out

    def publish_markers(self):
        arr = MarkerArray()
        line = Marker(type=Marker.LINE_STRIP, action=Marker.ADD, id=0, ns='route')
        line.header.frame_id = self.frame
        line.scale.x = 0.05
        line.color.r, line.color.g, line.color.b, line.color.a = 0.9, 0.5, 0.0, 0.9
        line.pose.orientation.w = 1.0
        line.points = [Point(x=x, y=y, z=0.0) for x, y, _ in self.waypoints]
        arr.markers.append(line)
        for i, (x, y, yaw) in enumerate(self.waypoints):
            m = Marker(type=Marker.ARROW, action=Marker.ADD, id=i + 1, ns='waypoints')
            m.header.frame_id = self.frame
            m.pose.position.x, m.pose.position.y = x, y
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.scale.x, m.scale.y, m.scale.z = 0.6, 0.08, 0.08
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.5, 0.0, 1.0
            arr.markers.append(m)
            t = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, id=100 + i, ns='labels')
            t.header.frame_id = self.frame
            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y, 0.4
            t.pose.orientation.w = 1.0
            t.scale.z = 0.35
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = str(i + 1)
            arr.markers.append(t)
        self.markers.publish(arr)

    def wait(self, what, ready, timeout_s, every_s=5.0):
        start = last = time.monotonic()
        while rclpy.ok() and not ready():
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            if now - start > timeout_s:
                return False
            if now - last >= every_s:
                self.get_logger().info(f'waiting for {what} ({now - start:.0f} s)')
                last = now
        return ready()

    def _on_feedback(self, fb):
        i = fb.feedback.current_waypoint
        if i != self.current:
            self.current = i
            x, y, yaw = self.waypoints[i] if i < len(self.waypoints) else (math.nan,) * 3
            self.get_logger().info(f'flying to waypoint {i + 1}/{len(self.waypoints)}: '
                                   f'({x:.1f}, {y:.1f}), yaw {math.degrees(yaw):.0f} deg')

    def run(self):
        legs = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.waypoints, self.waypoints[1:]))
        self.get_logger().info(f'{len(self.waypoints)} waypoints in {self.frame}: {legs:.1f} m from the first to '
                               f'the last, plus the leg to the first; loops {int(self.cfg.number("mission.loops"))}')
        for i, (x, y, yaw) in enumerate(self.waypoints):
            self.get_logger().info(f'  {i + 1}: ({x:.2f}, {y:.2f}) yaw {math.degrees(yaw):.1f} deg')
        self.publish_markers()
        if self.dry_run:
            self.get_logger().info('dry run: markers published, nothing sent')
            end = time.monotonic() + 1.0          # let RViz get the latched markers
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
            return 0

        if not self.client.wait_for_server(timeout_sec=self.cfg.number('mission.server_timeout_s')):
            self.get_logger().error(f'no action server {self.cfg.get("mission.action")}: is nav2.launch.py '
                                    f'running with the waypoint follower active?')
            return 1
        self.get_logger().info('Waypoint follower ready. Take off, then switch PX4 to Offboard.')
        if not self.wait('PX4 armed and in Offboard', lambda: self.armed and self.offboard,
                         self.cfg.number('mission.wait_for_offboard_s')):
            if not self.status_seen:
                self.get_logger().error(f'no vehicle_status on {self.cfg.get("mission.vehicle_status_topic")}')
            self.get_logger().error('PX4 not armed and in Offboard in time: mission not sent')
            return 1

        goal = FollowWaypoints.Goal()
        goal.poses = self.poses()
        goal.number_of_loops = int(self.cfg.number('mission.loops'))
        send = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('the waypoint follower rejected the mission')
            return 1
        self.get_logger().info('Mission sent')
        result = handle.get_result_async()
        try:
            while rclpy.ok() and not result.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                if not (self.armed and self.offboard):
                    self.get_logger().warn('PX4 left Offboard or disarmed: cancelling the mission')
                    self._cancel(handle)
                    return 1
        except KeyboardInterrupt:
            self.get_logger().warn('Ctrl+C: cancelling the mission')
            self._cancel(handle)
            raise
        res = result.result()
        missed = list(res.result.missed_waypoints)
        if res.status == GoalStatus.STATUS_SUCCEEDED and not missed:
            self.get_logger().info('Mission done: every waypoint reached')
            return 0
        self.get_logger().error(f'Mission ended with status {res.status}, error {res.result.error_code} '
                                f'{res.result.error_msg!r}; missed waypoints '
                                f'{[m.index + 1 for m in missed]}')
        return 1

    def _cancel(self, handle):
        future = handle.cancel_goal_async()
        end = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Fixed waypoint mission through Nav2 FollowWaypoints.')
    parser.add_argument('--config', required=True, help='mission YAML')
    parser.add_argument('--dry-run', action='store_true', help='check and show the route, send nothing')
    args, ros_args = parser.parse_known_args(argv)
    cfg = Config(resolve_config(args.config))
    waypoints = route(cfg)
    # No rclpy SIGINT handler: Ctrl+C is a KeyboardInterrupt while ROS still runs, so the goal
    # can still be cancelled.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Mission(cfg, waypoints, args.dry_run)
    code = 1
    try:
        code = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        print('waypoint_mission stopped. Any mission sent was cancelled; the drone holds where it is.',
              file=sys.stderr)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
