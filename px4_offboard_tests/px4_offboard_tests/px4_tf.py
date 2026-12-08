#!/usr/bin/env python3
"""PX4's pose for Nav2 and RViz: TF and nav_msgs/Odometry from /fmu/out/vehicle_odometry.

For PX4 SITL v1.17 (px4_msgs release/1.17).

TF tree (frame names from the YAML, REP 105 / REP 120):
    map -> odom                    static identity: PX4's EKF is the localisation
    odom -> base_footprint         x, y and yaw from PX4, at z 0: the 2D pose Nav2 plans with
    base_footprint -> base_link    height, roll and pitch: the drone's body (FLU)
plus nav_msgs/Odometry (base_footprint in odom, twist in base_footprint) for Nav2's controller.

odom is PX4's local frame turned from NED to ENU (x east, y north, z up). Its origin is
where PX4's estimator started. base_link is PX4's body frame turned from FRD to FLU
(x forward, y left, z up).

Stamps are the ROS time each PX4 message arrived, not PX4's own timestamp, which counts
from PX4's boot.

Started by nav2.launch.py with --config <nav2 config>; it reads the px4_tf section.
"""

import argparse
import math
import sys

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

# Quaternions are (w, x, y, z).
SQRT_HALF = math.sqrt(0.5)
Q_ENU_FROM_NED = (0.0, SQRT_HALF, SQRT_HALF, 0.0)   # 180 deg about (1, 1, 0): x<->y, z flipped
Q_FRD_FROM_FLU = (0.0, 1.0, 0.0, 0.0)               # 180 deg about x: y and z flipped


def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def q_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def q_rotate(q, v):
    """Rotates vector v by unit quaternion q."""
    w, x, y, z = q_mul(q_mul(q, (0.0, v[0], v[1], v[2])), q_conj(q))
    return (x, y, z)


def q_normalized(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def q_from_yaw(yaw):
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


class Config:
    """The px4_tf section of the YAML file. Every key is required."""

    def __init__(self, path: str):
        self.path = path
        try:
            with open(path, encoding='utf-8') as f:
                self._raw = yaml.safe_load(f) or {}
        except OSError as exc:
            raise SystemExit(f'Cannot read config {path}: {exc}')
        self.odometry_topic = str(self._get('px4_tf', 'vehicle_odometry_topic'))
        self.odom_topic = str(self._get('px4_tf', 'odom_topic'))
        self.rate_hz = self._positive('px4_tf', 'publish_rate_hz')
        self.timeout_s = self._positive('px4_tf', 'odometry_timeout_s')
        self.frame_map = str(self._get('px4_tf', 'frames', 'map'))
        self.frame_odom = str(self._get('px4_tf', 'frames', 'odom'))
        self.frame_footprint = str(self._get('px4_tf', 'frames', 'base_footprint'))
        self.frame_base = str(self._get('px4_tf', 'frames', 'base_link'))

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


def enu_pose(msg: VehicleOdometry):
    """(position ENU, q ENU<-FLU) from a PX4 odometry message, or None if invalid."""
    if msg.pose_frame not in (VehicleOdometry.POSE_FRAME_NED, VehicleOdometry.POSE_FRAME_FRD):
        return None
    p = [float(v) for v in msg.position]
    q = [float(v) for v in msg.q]
    if not all(math.isfinite(v) for v in p + q):
        return None
    position = (p[1], p[0], -p[2])
    q_ned_frd = q_normalized(tuple(q))
    return position, q_mul(q_mul(Q_ENU_FROM_NED, q_ned_frd), Q_FRD_FROM_FLU)


def enu_velocity(msg: VehicleOdometry, q_enu_flu):
    """Linear velocity in ENU, or None if invalid or in an unsupported frame."""
    v = [float(c) for c in msg.velocity]
    if not all(math.isfinite(c) for c in v):
        return None
    if msg.velocity_frame in (VehicleOdometry.VELOCITY_FRAME_NED, VehicleOdometry.VELOCITY_FRAME_FRD):
        return (v[1], v[0], -v[2])
    if msg.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD:
        return q_rotate(q_enu_flu, (v[0], -v[1], -v[2]))
    return None


class Px4Tf(Node):

    def __init__(self, cfg: Config):
        super().__init__('px4_tf')
        self.cfg = cfg
        px4_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(VehicleOdometry, cfg.odometry_topic, self._on_odometry, px4_qos)
        self.odom_pub = self.create_publisher(Odometry, cfg.odom_topic, 10)
        self.tf_pub = TransformBroadcaster(self)

        static = TransformStamped()
        static.header.stamp = self.get_clock().now().to_msg()
        static.header.frame_id = cfg.frame_map
        static.child_frame_id = cfg.frame_odom
        static.transform.rotation.w = 1.0
        self.static_pub = StaticTransformBroadcaster(self)
        self.static_pub.sendTransform(static)

        self.min_period_ns = int(1e9 / cfg.rate_hz)
        self.last_pub_ns = 0
        self.last_rx_ns = 0
        self.publishing = False
        self.warned_frame = False
        self.create_timer(0.5, self._check_timeout)
        self.get_logger().info(
            f'{cfg.odometry_topic} -> TF {cfg.frame_map} -> {cfg.frame_odom} -> '
            f'{cfg.frame_footprint} -> {cfg.frame_base}, and {cfg.odom_topic}. Waiting for PX4.')

    def _check_timeout(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        if self.publishing and now_ns - self.last_rx_ns > self.cfg.timeout_s * 1e9:
            self.publishing = False
            self.get_logger().error(
                f'No valid PX4 odometry for {self.cfg.timeout_s} s: TF and odom stopped. '
                'Nav2 cannot follow a path until it is back.')

    def _on_odometry(self, msg: VehicleOdometry) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        pose = enu_pose(msg)
        if pose is None:
            self.get_logger().warn('PX4 odometry without a valid pose (frame '
                                   f'{msg.pose_frame}); skipped', throttle_duration_sec=5.0)
            return
        position, q_enu_flu = pose
        velocity = enu_velocity(msg, q_enu_flu)
        if velocity is None and not self.warned_frame:
            self.warned_frame = True
            self.get_logger().warn(f'PX4 odometry velocity invalid or in frame {msg.velocity_frame}; '
                                   'odom twist set to 0')
        self.last_rx_ns = now_ns
        if not self.publishing:
            self.publishing = True
            self.get_logger().info('PX4 odometry OK: publishing TF and odom')
        if now_ns - self.last_pub_ns < self.min_period_ns:
            return
        self.last_pub_ns = now_ns
        stamp = now.to_msg()

        yaw = yaw_of(q_enu_flu)
        q_yaw = q_from_yaw(yaw)
        q_tilt = q_normalized(q_mul(q_conj(q_yaw), q_enu_flu))

        footprint = TransformStamped()
        footprint.header.stamp = stamp
        footprint.header.frame_id = self.cfg.frame_odom
        footprint.child_frame_id = self.cfg.frame_footprint
        footprint.transform.translation.x = position[0]
        footprint.transform.translation.y = position[1]
        footprint.transform.translation.z = 0.0
        (footprint.transform.rotation.w, footprint.transform.rotation.x,
         footprint.transform.rotation.y, footprint.transform.rotation.z) = q_yaw

        body = TransformStamped()
        body.header.stamp = stamp
        body.header.frame_id = self.cfg.frame_footprint
        body.child_frame_id = self.cfg.frame_base
        body.transform.translation.z = position[2]
        (body.transform.rotation.w, body.transform.rotation.x,
         body.transform.rotation.y, body.transform.rotation.z) = q_tilt
        self.tf_pub.sendTransform([footprint, body])

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.cfg.frame_odom
        odom.child_frame_id = self.cfg.frame_footprint
        odom.pose.pose.position.x = position[0]
        odom.pose.pose.position.y = position[1]
        (odom.pose.pose.orientation.w, odom.pose.pose.orientation.x,
         odom.pose.pose.orientation.y, odom.pose.pose.orientation.z) = q_yaw
        if velocity is not None:
            # ENU -> base_footprint (yaw only)
            c, s = math.cos(yaw), math.sin(yaw)
            odom.twist.twist.linear.x = c * velocity[0] + s * velocity[1]
            odom.twist.twist.linear.y = -s * velocity[0] + c * velocity[1]
            odom.twist.twist.linear.z = velocity[2]
        w = [float(c) for c in msg.angular_velocity]
        if all(math.isfinite(c) for c in w):
            # body FRD rates -> FLU -> ENU; the z part is the yaw rate about the vertical
            odom.twist.twist.angular.z = q_rotate(q_enu_flu, (w[0], -w[1], -w[2]))[2]

        def var(values, i):
            v = float(values[i])
            return v if math.isfinite(v) and v >= 0.0 else 0.0
        pv, ov, vv = msg.position_variance, msg.orientation_variance, msg.velocity_variance
        odom.pose.covariance[0], odom.pose.covariance[7] = var(pv, 1), var(pv, 0)
        odom.pose.covariance[14] = var(pv, 2)
        odom.pose.covariance[35] = var(ov, 2)
        odom.twist.covariance[0] = odom.twist.covariance[7] = max(var(vv, 0), var(vv, 1))
        odom.twist.covariance[14] = var(vv, 2)
        self.odom_pub.publish(odom)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='PX4 odometry -> TF and nav_msgs/Odometry.')
    parser.add_argument('--config', required=True, help='YAML with a px4_tf section')
    args, ros_args = parser.parse_known_args(argv)
    cfg = Config(args.config)
    rclpy.init(args=ros_args)
    node = Px4Tf(cfg)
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
