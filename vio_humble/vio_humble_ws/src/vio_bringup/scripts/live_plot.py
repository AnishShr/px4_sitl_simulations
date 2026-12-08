#!/usr/bin/env python3
"""Live view of a VIO run (SuperVINS, or OpenVINS: label) in one OpenCV window (ROS 2 version of supervins_uzhfpv's
live_plot.py; same window, logs and video):
  left   image_topic, the estimator's tracking image (the features it tracks); with feature_topic, that image
         (e.g. LET-NET2's output, the maps let_vins tracks on) under it
  right  top view (x-y, ground-truth frame) of the ground truth (black) and the estimator's pose (red); with view 3d
         a 3D view instead, from a fixed viewpoint, with grey shadows of both tracks on its floor and one scale on
         all axes. With the ground truth from a file the 3D space is fixed: the box around the whole ground truth, so
         it never rescales
The ground truth (gt) is a TUM file (t x y z qx qy qz qw, e.g. sim_bag_to_gt's gt_imu.txt), drawn up to the estimator's
latest pose, or a pose topic, drawn as it arrives.
The plot starts with the estimator's first pose inside the ground truth (once it is initialised). That pose is put on
the ground truth at the same stamp, turned about z only (align_yaw_only true: both worlds are gravity-aligned) or with
the full rotation (false: the first poses are then identical, position and orientation), and the ground truth is
drawn from that stamp on. So the two tracks start together, and their distance is the drift from there; the legend
shows it for the latest pose. Both must give the same body's pose (the IMU's): a tilt of more than a few degrees
between the two first poses means they don't (e.g. base_link's pose, gt_base.txt, instead of the IMU's, gt_imu.txt), and is
logged as an error. With gt "" it shows the estimator alone, in its own frame (gravity-aligned, z up) moved to start
at the origin, with its distance from the start.
Without a display there is no window, but video still works. q or Esc closes the window (the video keeps recording
until shutdown).

Params:
  gt           "" (default), a TUM file or a pose topic (PoseStamped, Odometry, PoseWithCovarianceStamped; an Odometry
               is given as the IMU's pose through /tf_static: vio_ros.ImuGroundTruth)
  odom_topic   default /supervins_estimator/odometry; OpenVINS: /ov_msckf/poseimu
  label        the estimator's name, for the window, legend and logs (default SuperVINS)
  image_topic  sensor_msgs/Image, bgr8, rgb8 or mono8 (default /supervins_estimator/image_track; OpenVINS:
               /ov_msckf/trackhist)
  feature_topic  "" (default) or a second sensor_msgs/Image shown under image_topic: LET-VINS's
               /let_vins_estimator/let_feature (the CNN's output, stereo: left | right)
  odom_topic2, label2, time_offset2   a second estimator (e.g. LET-VINS mono next to stereo), drawn in blue in the same
               plot; "" (default): none. It is put on the ground truth at its own first pose (its world frame is its
               own), as the first one; time_offset2 as time_offset
  image_labels, feature_labels  "" (default) or comma-separated names, one per camera side by side in that image
               (e.g. "left_cam,right_cam" and "left_cam_let_net,right_cam_let_net"), written on each part
  time_offset  added to the estimator's stamps to put them on the ground-truth clock (td, s; default "0"), as in
               record_poses.py; or a SuperVINS config's path, to take its td
  gt_start_time  the ground truth (a file) from this stamp on [s, the bag's clock]; 0 (default): all of it. The
               estimator runs before it (initialisation, bias convergence) but is drawn only from its first pose
               after it, put on the ground truth there; until then the window shows the images under a warm-up banner
               (no VIO track in the plot) and the video doesn't record
  align_yaw_only  true (default): the first pose is put on the ground truth turning about z only; false: with the
               full rotation, so the first poses are identical
  period       seconds between redraws of the plot (default 0.5); the window itself updates at 10 Hz
  view         top (default) or 3d
  view_elev, view_azim   with view 3d: the viewpoint, degrees (default 30, -60)
  video        if set (e.g. /root/data/sim/results/orchard_2026-11-26-14-32-51_stereo_view.mp4), the window is also
               recorded to this video from the estimator's first tracking image on (so also while it initialises;
               with gt_start_time: from its pose put on the ground truth on, the warm-up left out),
               to its last frame (on shutdown, the plot is redrawn once more with the last poses), saved then
  video_fps    frames per second of the video (default 10). A frame is written every 1/video_fps s of the data's
               time (the stamps of the tracking image and pose shown), so the video plays at the flight's real speed,
               neither sped up nor slowed down, whatever the play rate or the estimator's lag, and it goes on while
               the estimator works through its queued frames after the bag has ended
"""
import collections
import os
import signal
import subprocess
import sys
import threading
import time

import cv2
import matplotlib
matplotlib.use("Agg")  # the plot is drawn off-screen and shown with OpenCV
import matplotlib.pyplot as plt
import numpy as np
import rclpy
import rclpy.signals
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image

import vio_ros

HEIGHT = 600  # window height in pixels; the plot is HEIGHT x HEIGHT
MAX_IMAGE_WIDTH = 1200  # a wider tracking image (stereo: left and right side by side) is shrunk to this, with bars


class Track:
    """Poses, rows t x y z qx qy qz qw: a pose topic's as they arrive (t with offset added), or the fixed `rows` (a
    TUM file's)"""

    def __init__(self, node=None, topic=None, offset=0.0, rows=None, imu_pose=False):
        self.fixed, self.rows, self.offset, self.lock = rows, [], offset, threading.Lock()
        if rows is None:  # imu_pose: a ground truth, given as the IMU's pose (vio_ros.ImuGroundTruth)
            self.sub = (vio_ros.ImuGroundTruth if imu_pose else vio_ros.PoseSubscriber)(node, topic, self.callback)

    def callback(self, t, pose):
        p, q = pose.position, pose.orientation
        with self.lock:
            self.rows.append((t + self.offset, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def poses(self):
        if self.fixed is not None:
            return self.fixed
        with self.lock:
            return np.array(self.rows).reshape(-1, 8)


class LatestImage:
    """The latest image of a sensor_msgs/Image topic, as BGR, and its stamp [s]; keep > 0: also the last `keep` ones
    by stamp, for at(): the image of a given frame"""

    def __init__(self, node, topic, keep=0):
        self.image, self.stamp = None, None
        self.lock = threading.Lock()  # the callback (executor thread) vs the drawing loop
        self.recent = collections.deque(maxlen=keep) if keep else None  # (stamp, image)
        self.sub = vio_ros.LateSubscriber(node, topic, {"sensor_msgs/msg/Image": Image}, self.callback,
                                          depth=max(1, keep))

    def at(self, stamp):
        """The kept image whose stamp is nearest `stamp` (the latest without a stamp or kept images)"""
        with self.lock:
            recent = list(self.recent) if self.recent is not None else []
            if stamp is None or not recent:
                return self.image
        return min(recent, key=lambda r: abs(r[0] - stamp))[1]

    def callback(self, msg):
        channels = 1 if msg.encoding == "mono8" else 3
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
        img = img.reshape(msg.height, msg.width, channels)
        if msg.encoding == "rgb8":
            img = img[:, :, ::-1]
        elif channels == 1:
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        img = np.ascontiguousarray(img)
        with self.lock:
            self.image, self.stamp = img, msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if self.recent is not None:
                self.recent.append((self.stamp, self.image))

    def latest(self):
        """(image, stamp) of the latest message, together"""
        with self.lock:
            return self.image, self.stamp


def space_limits(lo, hi):
    """The fixed 3D space around the ground truth: 2 m + 5 % margin, and at least a quarter of its horizontal size
    in z, so the box isn't flat (one scale on all axes: the z range grows, it isn't stretched)"""
    margin = 2.0 + 0.05 * (hi - lo).max()
    lo, hi = lo - margin, hi + margin
    min_z = 0.25 * max(hi[0] - lo[0], hi[1] - lo[1])
    if hi[2] - lo[2] < min_z:
        c = 0.5 * (lo[2] + hi[2])
        lo[2], hi[2] = c - 0.5 * min_z, c + 0.5 * min_z
    return lo, hi


def path_length(p):
    return np.linalg.norm(np.diff(p, axis=0), axis=1).sum() if len(p) > 1 else 0.0


def main():
    # SIGINT (the launch's shutdown, Ctrl-C) and SIGTERM end the window loop here, so the video is closed properly
    rclpy.init(args=sys.argv, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    node = rclpy.create_node("live_plot")
    log = node.get_logger()

    def param(name, default):
        return node.declare_parameter(name, default).value

    label = param("label", "SuperVINS")  # the estimator's name: window, legend, logs
    kind, gt_source = vio_ros.ground_truth(param("gt", ""))
    odom_topic = param("odom_topic", "/supervins_estimator/odometry")
    image_topic = param("image_topic", "/supervins_estimator/image_track")
    feature_topic = param("feature_topic", "")
    image_labels = [x.strip() for x in param("image_labels", "").split(",") if x.strip()]
    feature_labels = [x.strip() for x in param("feature_labels", "").split(",") if x.strip()]
    period = param("period", 0.5)
    video_path, video_fps = param("video", ""), param("video_fps", 10.0)
    yaw_only = param("align_yaw_only", True)
    gt_start = float(param("gt_start_time", 0.0))
    view3d = param("view", "top") == "3d"
    view_elev, view_azim = param("view_elev", 30.0), param("view_azim", -60.0)
    stamp_offset = vio_ros.time_offset(param("time_offset", "0"), log.info)
    odom_topic2, label2 = param("odom_topic2", ""), param("label2", "")
    stamp_offset2 = vio_ros.time_offset(param("time_offset2", "0"), log.info) if odom_topic2 else 0.0

    gt = None
    if kind == "file":
        gt = Track(rows=vio_ros.gt_from(vio_ros.load_tum(gt_source), gt_start))
    elif kind == "topic":
        gt = Track(node, gt_source, imu_pose=True)
    est = Track(node, odom_topic, stamp_offset)
    est2 = Track(node, odom_topic2, stamp_offset2) if odom_topic2 else None
    align2 = None  # the second estimator's (rot, offset, t_start), from its own first pose
    waiting = "waiting for " + label + "'s first pose\n(it initialises once features are tracked\nover enough motion)"
    tracking = LatestImage(node, image_topic)
    # the feature image of the tracking image's frame (same stamp), not just the latest: they come from different
    # nodes or threads, a frame or more apart (2 s of them kept)
    features = LatestImage(node, feature_topic, keep=60) if feature_topic else None
    rot, offset, t_start = np.eye(3), np.zeros(3), None  # from the first pose; ground truth shown from t_start on

    def data_time(est_poses):
        """the stamp of the latest data shown (the tracking image's or the latest pose's, the bag's clock); None
        before any. The video's clock: ROS time runs ahead of a lagging estimator and stops at the bag's end"""
        _, stamp = tracking.latest()
        t = [x for x in (stamp, est_poses[-1, 0] - stamp_offset if len(est_poses) else None) if x is not None]
        return max(t) if t else None

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    space = None  # with view3d: fixed (lo, hi) corners of the plotted space
    if view3d and kind == "file":
        space = space_limits(gt.fixed[:, 1:4].min(axis=0), gt.fixed[:, 1:4].max(axis=0))
        log.info("3D space around the ground truth of %s: x %.1f..%.1f, y %.1f..%.1f, z %.1f..%.1f m"
                 % (gt_source, space[0][0], space[1][0], space[0][1], space[1][1], space[0][2], space[1][2]))
    elif view3d:
        log.warning("no fixed 3D space without a ground-truth file, it scales with the tracks")

    fig = plt.figure(figsize=(HEIGHT / 100.0, HEIGHT / 100.0), dpi=100)
    ax = fig.add_subplot(projection="3d") if view3d else fig.add_subplot()
    xyz = ([], [], []) if view3d else ([], [])
    gt_line, = ax.plot(*xyz, "k-", lw=1.5, label="ground truth" if gt else "_nolegend_")
    est_line, = ax.plot(*xyz, "r-", lw=1.2, zorder=3, label=label + " (initialising)")
    est2_line, = ax.plot(*xyz, "b-", lw=1.2, zorder=3, label=label2 + " (initialising)" if est2 else "_nolegend_")
    start_marker, = ax.plot(*xyz, "k*", ms=12)
    if view3d:  # shadows on the floor and the latest positions, to read the 3D view
        gt_shadow, = ax.plot(*xyz, "-", color="0.75", lw=1.0, label="_nolegend_")
        est_shadow, = ax.plot(*xyz, "-", color="#f2b8b8", lw=1.0, label="_nolegend_")
        gt_now, = ax.plot(*xyz, "ko", ms=4, label="_nolegend_")
        est_now, = ax.plot(*xyz, "ro", ms=4, label="_nolegend_")
        est2_shadow, = ax.plot(*xyz, "-", color="#b8c8f2", lw=1.0, label="_nolegend_")
        est2_now, = ax.plot(*xyz, "bo", ms=4, label="_nolegend_")
        ax.view_init(elev=view_elev, azim=view_azim)
        ax.set_zlabel("z [m]")
        if space is not None:
            ax.set_xlim(space[0][0], space[1][0])
            ax.set_ylim(space[0][1], space[1][1])
            ax.set_zlim(space[0][2], space[1][2])
            ax.set_box_aspect(space[1] - space[0])  # one scale on all axes
        status = ax.text2D(0.5, 0.5, waiting, transform=ax.transAxes, ha="center", va="center", fontsize=10)
    else:
        status = ax.text(0.5, 0.5, waiting, transform=ax.transAxes, ha="center", va="center", fontsize=10)
        ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True)
    ax.set_title("ground-truth frame; %s put on it at its first pose in it" % label if gt
                 else "%s frame (no ground truth), start at the origin" % label, fontsize=9)
    if view3d:
        fig.subplots_adjust(left=0.0, right=1.0, bottom=0.02, top=0.95)
    else:
        fig.tight_layout()

    def set_line(line, p, z=None):
        if view3d:
            line.set_data_3d(p[:, 0], p[:, 1], p[:, 2] if z is None else np.full(len(p), z))
        else:
            line.set_data(p[:, 0], p[:, 1])

    def draw_plot(p_gt, p_est, err, p_est2=np.zeros((0, 3)), err2=float("nan")):
        set_line(gt_line, p_gt)
        set_line(est_line, p_est)
        set_line(est2_line, p_est2)
        if view3d:
            if space is None and len(p_gt) + len(p_est) + len(p_est2):  # no fixed space: one scale, around the tracks
                p = np.vstack([p_gt, p_est, p_est2])
                lo, hi = space_limits(p.min(axis=0), p.max(axis=0))
                ax.set_xlim(lo[0], hi[0])
                ax.set_ylim(lo[1], hi[1])
                ax.set_zlim(lo[2], hi[2])
                ax.set_box_aspect(hi - lo)
            floor = ax.get_zlim()[0]
            set_line(gt_shadow, p_gt, floor)
            set_line(est_shadow, p_est, floor)
            set_line(gt_now, p_gt[-1:])
            set_line(est_now, p_est[-1:])
            set_line(est2_shadow, p_est2, floor)
            set_line(est2_now, p_est2[-1:])
        if t_start is not None and gt:
            gt_line.set_label("ground truth (path %.2f m)" % path_length(p_gt))
            est_line.set_label("%s (path %.2f m, error %.2f m)" % (label, path_length(p_est), err))
        elif t_start is not None:
            est_line.set_label("%s (path %.2f m, %.2f m from start)"
                               % (label, path_length(p_est), np.linalg.norm(p_est[-1] - p_est[0])))
        if est2 is not None and len(p_est2):
            est2_line.set_label("%s (path %.2f m, %s)" % (label2, path_length(p_est2), "error %.2f m" % err2 if gt else
                                                          "%.2f m from start" % np.linalg.norm(p_est2[-1] - p_est2[0])))
        ax.legend(loc="upper right", fontsize=8)
        if not view3d:
            ax.relim()
            ax.autoscale_view()
        fig.canvas.draw()
        img = cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba()), cv2.COLOR_RGBA2BGR)
        return cv2.resize(img, (HEIGHT, HEIGHT)) if img.shape[:2] != (HEIGHT, HEIGHT) else img

    def fit(img, topic, height, labels=()):
        """img (or a grey 'waiting for topic' placeholder) scaled into height x MAX_IMAGE_WIDTH, padded to height;
        labels: one per camera side by side in it (equal widths), written top left on each"""
        waiting = img is None
        if waiting:
            img = np.full((480, 640, 3), 64, np.uint8)
            cv2.putText(img, "waiting for " + topic, (20, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 1, cv2.LINE_AA)
        scale = min(float(height) / img.shape[0], float(MAX_IMAGE_WIDTH) / img.shape[1])
        w, h = int(round(img.shape[1] * scale)) // 2 * 2, int(round(img.shape[0] * scale))  # even width for the codec
        img = cv2.resize(img, (w, h))
        if labels and not waiting:
            for i, text in enumerate(labels):
                x = int(i * w / len(labels)) + 8
                for color, thick in (((0, 0, 0), 3), ((0, 255, 255), 1)):
                    cv2.putText(img, text, (x, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, thick, cv2.LINE_AA)
        top = (height - h) // 2
        return cv2.copyMakeBorder(img, top, height - h - top, 0, 0, cv2.BORDER_CONSTANT, value=(64, 64, 64))

    def left_image():
        if features is None:
            return fit(tracking.image, image_topic, HEIGHT, image_labels)
        # the tracking image over the feature image, each half the height, centred in the wider one's width
        image, stamp = tracking.latest()
        a = fit(image, image_topic, HEIGHT // 2, image_labels)
        b = fit(features.at(stamp), feature_topic, HEIGHT - HEIGHT // 2, feature_labels)
        w = max(a.shape[1], b.shape[1])
        a, b = [cv2.copyMakeBorder(x, 0, 0, (w - x.shape[1]) // 2, w - x.shape[1] - (w - x.shape[1]) // 2,
                                   cv2.BORDER_CONSTANT, value=(64, 64, 64)) for x in (a, b)]
        return np.vstack([a, b])

    # OpenCV's GTK can end the process if it can't open the display (e.g. X refuses root), so try it in a child first
    window = bool(os.environ.get("DISPLAY")) and subprocess.run(
        [sys.executable, "-c", "import cv2; cv2.namedWindow('probe')"], stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL).returncode == 0
    if window:
        cv2.namedWindow(label, cv2.WINDOW_NORMAL)
    else:
        log.warning("can't open display %s, no window%s. On the host run: xhost +si:localuser:root"
                    % (os.environ.get("DISPLAY", "(unset)"), " (still recording %s)" % video_path if video_path else ""))
    log.info("%s (left)%s, %s (black), %s (red)" % (image_topic, ", %s under it" % feature_topic if feature_topic else "",
                                                    gt_source or "no ground truth", odom_topic))

    video, video_size, next_frame = None, None, 0.0
    plot, last_plot = None, 0.0
    final = False  # the last pass, on shutdown: the plot redrawn with the last poses, the last frame written
    while True:
        if not rclpy.ok() or stop.is_set():
            if final or video is None:
                break
            final = True
        now = time.monotonic()  # wall time, also with use_sim_time
        est_poses = est.poses()
        if t_start is None and len(est_poses) and not gt:  # no ground truth: the estimator's frame, from the origin
            t_start, offset = est_poses[0, 0], -est_poses[0, 1:4]
            set_line(start_marker, np.zeros((1, 3)))
            start_marker.set_label("start")
            status.set_visible(False)
            log.info("first %s pose (t %.3f), no ground truth" % (label, t_start))
        elif t_start is None and len(est_poses):
            found = vio_ros.align_first_pose(est_poses, gt.poses(), yaw_only)
            if found:
                first, rot, offset, yaw, tilt = found
                t_start = first[0]
                p0 = rot @ first[1:4] + offset
                set_line(start_marker, p0[None, :])
                start_marker.set_label("start (%.2f, %.2f, %.2f)" % tuple(p0) if view3d else
                                       "start (%.2f, %.2f)" % (p0[0], p0[1]))
                status.set_visible(False)
                log.info("%s pose at t %.3f (its first: %.3f) put on the ground truth: yaw %.1f deg (tilt %s %.1f deg), "
                         "start (%.2f, %.2f, %.2f)" % (label, t_start, est_poses[0, 0], yaw,
                                                       "left out" if yaw_only else "applied", tilt, *p0))
                if tilt > 15.0:
                    log.error("the ground truth and %s are %.0f deg apart in tilt at the first pose, so they aren't the "
                              "same body's pose: %s must be the IMU's pose (e.g. sim_bag_to_gt's gt_imu.txt), not "
                              "base_link's" % (label, tilt, gt_source))
            else:
                status.set_text(label + " initialised\nwaiting for the ground truth")
                log.warning("%s initialised, waiting for the ground truth" % label, throttle_duration_sec=5.0)
        est2_poses = est2.poses() if est2 is not None else None
        if est2 is not None and align2 is None and len(est2_poses):
            if not gt:
                align2 = (np.eye(3), -est2_poses[0, 1:4], est2_poses[0, 0])
                log.info("first %s pose (t %.3f), no ground truth" % (label2, est2_poses[0, 0]))
            else:
                found = vio_ros.align_first_pose(est2_poses, gt.poses(), yaw_only)
                if found:
                    first2, rot2, offset2, yaw2, tilt2 = found
                    align2 = (rot2, offset2, first2[0])
                    log.info("%s pose at t %.3f put on the ground truth: yaw %.1f deg (tilt %s %.1f deg)"
                             % (label2, first2[0], yaw2, "left out" if yaw_only else "applied", tilt2))
        if plot is None or now - last_plot >= period or final:
            if t_start is None:
                p_gt = p_est = np.zeros((0, 3))
                err = 0.0
            elif not gt:
                p_gt, p_est, err = np.zeros((0, 3)), est_poses[:, 1:4] + offset, 0.0
            else:
                g = gt.poses()  # from the start pose to the latest pose: a file's ground truth grows with the run
                g = g[(g[:, 0] >= t_start) & (g[:, 0] <= est_poses[-1, 0] + 0.05)]
                p_gt, p_est = g[:, 1:4], est_poses[est_poses[:, 0] >= t_start, 1:4] @ rot.T + offset
                # error of the latest pose against the ground truth at its stamp
                err = (np.linalg.norm(p_est[-1] - [np.interp(est_poses[-1, 0], g[:, 0], g[:, i]) for i in (1, 2, 3)])
                       if len(g) else float("nan"))
            p_est2, err2 = np.zeros((0, 3)), float("nan")
            if align2 is not None:
                rot2, offset2, t2 = align2
                e2 = est2_poses[est2_poses[:, 0] >= t2]
                p_est2 = e2[:, 1:4] @ rot2.T + offset2
                if gt and len(e2):
                    g2 = gt.poses()
                    err2 = (np.linalg.norm(p_est2[-1] - [np.interp(e2[-1, 0], g2[:, 0], g2[:, i]) for i in (1, 2, 3)])
                            if len(g2) else float("nan"))
            plot, last_plot = draw_plot(p_gt, p_est, err, p_est2, err2), now
        left = left_image()
        if gt_start and t_start is None:  # the warm-up (initialisation, calibration): the images, with a banner; no
            left = left.copy()           # VIO track in the plot until the ground truth
            t = data_time(est_poses)
            line = "warm-up: %s initialising / calibrating, VIO starts with the ground truth %s" % (
                label, "in %.0f s" % (gt_start - t) if t is not None else "(waiting for data)")
            cv2.rectangle(left, (0, 0), (left.shape[1], 34), (32, 32, 32), -1)
            cv2.putText(left, line, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 1, cv2.LINE_AA)
        frame = np.hstack([left, plot])

        # from the first tracking image (or pose) on; with gt_start_time: from the pose put on the ground truth (the
        # warm-up before it is left out)
        if video_path and data_time(est_poses) is not None and (not gt_start or t_start is not None):
            if video is None:
                video_size = (frame.shape[1], frame.shape[0])
                video = cv2.VideoWriter(video_path, cv2.VideoWriter_fourcc(*"mp4v"), video_fps, video_size)
                if not video.isOpened():
                    log.error("can't write %s (does the folder exist? use /root/data/...)" % video_path)
                    video_path, video = "", None
                    continue
                log.info("recording %s (%dx%d, %.1f fps)" % (video_path, video_size[0], video_size[1], video_fps))
                next_frame = data_time(est_poses)
            if (frame.shape[1], frame.shape[0]) != video_size:
                frame = cv2.resize(frame, video_size)
            t = data_time(est_poses)
            if t < next_frame - 1.0 or t > next_frame + 5.0:  # the stamps jumped: no frames for the gap
                next_frame = t
            while t >= next_frame:  # one frame per 1/video_fps s of the data's time: the flight's speed
                video.write(frame)
                next_frame += 1.0 / video_fps
            if final:  # the end state (the data's last < 1/video_fps s), whose frame isn't due yet
                video.write(frame)
                break

        wait = max(0.001, 0.1 - (time.monotonic() - now))
        if window:
            cv2.imshow(label, frame)
            if cv2.waitKey(int(wait * 1000)) & 0xFF in (ord("q"), 27):
                cv2.destroyWindow(label)
                window = False
        else:
            time.sleep(wait)

    # Stopping now: a later SIGINT (the launch sends one more on each shutdown event, e.g. a required node's end)
    # would kill this during the teardown or Python's exit (exit code -2); ignored, it survives even that
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    if video is not None:
        video.release()
        log.info("saved %s" % video_path)
    executor.shutdown(timeout_sec=2.0)  # the spin thread ends before the node and context go (else: abort)
    spin_thread.join(timeout=2.0)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
