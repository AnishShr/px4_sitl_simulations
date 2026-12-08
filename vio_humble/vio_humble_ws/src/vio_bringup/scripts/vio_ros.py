#!/usr/bin/env python3
"""rclpy helpers shared by record_poses.py and live_plot.py (not a node):
  LateSubscriber  subscribes to a topic once it has a publisher, with the publisher's message type and reliability
  PoseSubscriber  that for a pose topic (PoseStamped, Odometry, PoseWithCovarianceStamped), so it takes SuperVINS's
                  odometry, OpenVINS's poseimu and a ground-truth odometry alike, from a bag or live
  ground_truth    the gt launch arg: "" (none), a TUM file (t x y z qx qy qz qw, e.g. sim_bag_to_gt's gt_imu.txt) or a
                  pose topic
  time_offset     the time_offset param: seconds, or a SuperVINS config's path for its td
  ate             the ATE of a run against the ground truth, as evo_ape -a (and the Sim(3) fit)
  gt_from         the ground-truth rows from the gt_start_time param on (the evaluation's start)
  align_first_pose, anchored  a run put on the ground truth at its first pose inside it (both start at the same
                  pose), and its position errors from there
"""
import os
import re
import time

import numpy as np
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy

POSE_TYPES = {"geometry_msgs/msg/PoseStamped": PoseStamped, "nav_msgs/msg/Odometry": Odometry,
              "geometry_msgs/msg/PoseWithCovarianceStamped": PoseWithCovarianceStamped}  # the last: OpenVINS's poseimu


def stamp_sec(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class LateSubscriber:
    """callback(msg) for each message of `topic`, from when it first has a publisher: it is subscribed then, with the
    publisher's message type (one of `types`, {type name: class}) and reliability, so a reliable and a best-effort
    publisher, a node's or a bag's, are heard alike. Checked every 0.5 s of wall time, not ROS time: with
    use_sim_time there is no /clock until the bag plays, and the bag waits for these subscriptions (an estimator
    creates its publishers only once its models are loaded)."""

    def __init__(self, node, topic, types, callback, depth):
        self.node, self.topic, self.types, self.callback, self.depth = node, topic, types, callback, depth
        self.sub, self.warned = None, 0.0
        self.timer = node.create_timer(0.5, self.try_subscribe, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def try_subscribe(self):
        if self.sub is not None:
            return
        found = dict(self.node.get_topic_names_and_types()).get(self.topic, [])
        kinds = [t for t in found if t in self.types]
        if not kinds:
            if found and time.monotonic() - self.warned > 10.0:
                self.warned = time.monotonic()
                self.node.get_logger().error("%s is %s, not %s" % (self.topic, ", ".join(found), " or ".join(self.types)))
            return
        pubs = self.node.get_publishers_info_by_topic(self.topic)
        if not pubs:  # only other subscribers so far: the publisher's reliability isn't known yet
            return
        reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pubs)
        qos = QoSProfile(depth=self.depth,
                         reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.node.create_subscription(self.types[kinds[0]], self.topic, self.callback, qos)
        self.timer.cancel()
        self.node.get_logger().info("subscribed to %s (%s, %s)" % (self.topic, kinds[0],
                                                                    "reliable" if reliable else "best effort"))


class PoseSubscriber(LateSubscriber):
    """callback(t [s], pose) for each message of the pose topic `topic` (a POSE_TYPES type)"""

    def __init__(self, node, topic, callback, depth=1000):
        super().__init__(node, topic, POSE_TYPES, self.on_message, depth)
        self.on_pose = callback

    def on_message(self, msg):
        self.on_pose(stamp_sec(msg.header.stamp), msg.pose if isinstance(msg, PoseStamped) else msg.pose.pose)


def load_tum(path):
    """Rows t x y z qx qy qz qw of a TUM file, sorted by t"""
    rows = np.loadtxt(path, comments="#", ndmin=2)
    if rows.shape[1] != 8:
        raise ValueError("%s: %d columns, not TUM's 8 (t x y z qx qy qz qw)" % (path, rows.shape[1]))
    return rows[np.argsort(rows[:, 0], kind="stable")]


def ground_truth(value):
    """The gt arg: (None, None) for "", ("file", path) for an existing file, ("topic", name) for a /topic"""
    value = (value or "").strip()
    if not value:
        return None, None
    if os.path.isfile(value):
        return "file", value
    if value.startswith("/") and not value.endswith((".txt", ".tum", ".csv")):
        return "topic", value
    raise ValueError("gt %s: neither a file here nor a topic (in the container, files are under /root/data)" % value)


def time_offset(value, log=None):
    """The time_offset param in seconds: a number, or a SuperVINS config's path for its td"""
    value = str(value).strip()
    try:
        return float(value or 0.0)
    except ValueError:
        pass
    with open(value) as f:
        m = re.search(r"^td:\s*(\S+)", f.read(), re.M)
    if not m:
        raise ValueError("no td in %s (time_offset)" % value)
    if log:
        log("time offset %s s, the td of %s" % (m.group(1), value))
    return float(m.group(1))


def gt_from(rows, start):
    """rows (t ...) from `start` (s, the bag's clock) on; start 0: all. Stops if none are left"""
    if not start:
        return rows
    kept = rows[rows[:, 0] >= start]
    if not len(kept):
        raise ValueError("gt_start: no ground truth after t %.3f (it ends at %.3f)" % (start, rows[-1, 0]))
    return kept


def quat_matrix(q):
    """Rotation matrix of a quaternion (x, y, z, w)"""
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def align_first_pose(est, gt, yaw_only=True):
    """(first, rotation, offset, yaw, tilt [deg]) that put `first`, the first of the poses `est` (rows t x y z qx qy
    qz qw) inside the ground truth's time span, on the ground-truth pose at its stamp (position interpolated,
    orientation the nearest), turning about z only (yaw_only) or with the full rotation (the first poses then
    coincide); None while there is no such pose yet. The tilt is the angle between the two gravity directions (left
    out with yaw_only, applied otherwise; should be a few degrees)."""
    inside = est[(est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])] if len(gt) else est[:0]
    if not len(inside):
        return None
    first = inside[0]
    g = gt[np.argmin(np.abs(gt[:, 0] - first[0]))]
    p_gt = np.array([np.interp(first[0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)])
    R = quat_matrix(g[4:8]) @ quat_matrix(first[4:8]).T  # estimator world -> ground-truth world
    yaw = np.arctan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1])
    rot = np.array([[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]]) if yaw_only else R
    return first, rot, p_gt - rot @ first[1:4], np.degrees(yaw), np.degrees(np.arccos(np.clip(R[2, 2], -1.0, 1.0)))


def anchored(est, gt, yaw_only=True):
    """A run put on the ground truth at its first pose inside it (align_first_pose), and its position errors against
    the ground truth (interpolated) from there: no fit, so the error is the drift from the common start. None
    without such a pose"""
    found = align_first_pose(est, gt, yaw_only)
    if found is None:
        return None
    first, rot, offset, yaw, tilt = found
    e = est[(est[:, 0] >= first[0]) & (est[:, 0] <= gt[-1, 0])]
    p = e[:, 1:4] @ rot.T + offset
    err = np.linalg.norm(p - np.array([np.interp(e[:, 0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)]).T, axis=1)
    return {"t0": first[0], "yaw": yaw, "tilt": tilt, "n": len(e), "rmse": np.sqrt((err ** 2).mean()),
            "max": err.max(), "final": err[-1], "duration": e[-1, 0] - e[0, 0]}


def ate(est, gt, max_diff=0.01):
    """ATE of est against gt (rows t x y z, gt sorted by t), as evo_ape -a; None with fewer than 3 matches"""
    if len(est) == 0 or len(gt) < 2:
        return None
    i = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
    j = np.where(np.abs(gt[i - 1, 0] - est[:, 0]) <= np.abs(gt[i, 0] - est[:, 0]), i - 1, i)  # nearest in time
    ok = np.abs(gt[j, 0] - est[:, 0]) <= max_diff
    if ok.sum() < 3:
        return None
    a, b, t = est[ok, 1:4], gt[j[ok], 1:4], est[ok, 0]
    # Umeyama: the rotation R, translation and (Sim(3)) scale that best map a onto b
    ma, mb = a.mean(axis=0), b.mean(axis=0)
    U, S, Vt = np.linalg.svd((b - mb).T @ (a - ma))
    d = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ d @ Vt
    err = np.linalg.norm((a - ma) @ R.T + mb - b, axis=1)
    scale = np.trace(np.diag(S) @ d) / ((a - ma) ** 2).sum()
    err_sim3 = np.linalg.norm(scale * (a - ma) @ R.T + mb - b, axis=1)
    return {"n": len(a), "duration": t[-1] - t[0], "gt_path": np.linalg.norm(np.diff(b, axis=0), axis=1).sum(),
            "rmse": np.sqrt((err ** 2).mean()), "mean": err.mean(), "median": np.median(err), "max": err.max(),
            "sim3_rmse": np.sqrt((err_sim3 ** 2).mean()), "scale": scale}
