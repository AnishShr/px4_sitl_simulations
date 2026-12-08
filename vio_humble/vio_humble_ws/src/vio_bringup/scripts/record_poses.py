#!/usr/bin/env python3
"""Write an estimator's poses (SuperVINS's, or OpenVINS's: label) and the ground truth of a run to TUM files
(t x y z qx qy qz qw) as they arrive, so evo and vio_vs_gt.py can score them (ROS 2 version of supervins_uzhfpv's
record_poses.py; same files and logs):
    <prefix>_gt.txt         the ground truth (gt param): a copy of the TUM file, or the gt topic as it arrives; not
                            with gt ""
    <prefix>_supervins.txt  odom_topic (nav_msgs/Odometry, PoseStamped or PoseWithCovarianceStamped): the IMU (body)
                            pose; <prefix>_<label in lower case>.txt
A prefix ending in / is a folder: the files go in it as gt.txt and supervins.txt.
SuperVINS stamps a pose with its image's time, but the state is at image time + td on the IMU clock
(VINS-Fusion's Estimator::processMeasurements). time_offset (td, s, or the SuperVINS config's path for its td) is
added to the stamps to put them on the ground-truth clock.
When the run ends (the bag is done, or Ctrl-C) it logs, and writes to <prefix>_<label>_summary.txt (YAML), the ATE against the ground truth, as
evo_ape tum <prefix>_gt.txt <prefix>_supervins.txt -a would: each pose matched with the ground-truth pose nearest in
time (within 10 ms), the rigid transform (SE(3), Umeyama) that fits all of them best, and the position errors after
it: RMSE, mean, median and max in metres. Also the Sim(3) fit's RMSE and scale. And how far the poses were behind
the ROS clock (with a bag and use_sim_time, the bag's): a run that keeps up stays near one frame's time.

Params:
  prefix       e.g. /root/data/sim/results/orchard_2026-11-26-14-32-51_stereo, or a folder: .../run1/ (required)
  odom_topic   default /supervins_estimator/odometry; OpenVINS: /ov_msckf/poseimu
  label        default SuperVINS: the estimator's name, in the logs and the file name
  gt           "" (default), a TUM file (e.g. sim_bag_to_gt's gt_imu.txt, IMU pose on the camera clock) or a pose topic
               (an Odometry is given as the IMU's pose through /tf_static: vio_ros.ImuGroundTruth)
  time_offset  default "0"; or a SuperVINS config's path, to take its td
  gt_start_time  the ground truth (a file) from this stamp on [s, the bag's clock]; 0 (default): all of it. The
               estimator runs before it (initialisation, bias convergence), but its file, _gt.txt, the lag and
               the ATE start at the first ground-truth pose from there (the warm-up poses are only counted); the summary adds the anchored error: the run put on the ground
               truth at its first pose after gt_start_time (align_yaw_only: turned about z only), no fit
  align_yaw_only  default false: the anchoring as the live plot's
  ate          default true; false: no ATE at the end (e.g. with a ground truth of another body or on another
               clock, so the number would mean little)
"""
import os
import signal
import sys

import numpy as np
import rclpy
import rclpy.signals
from rclpy.executors import ExternalShutdownException

import vio_ros


class TumWriter:
    def __init__(self, path, offset=0.0, start=None):
        self.path, self.offset, self.start, self.count, self.skipped = path, offset, start, 0, 0
        self.file = open(path, "w", buffering=1)  # line-buffered: each pose is on disk once written
        self.rows = []  # t x y z qx qy qz qw, for the ATE at the end

    def write(self, t, pose):
        p, q = pose.position, pose.orientation
        t += self.offset
        if self.start is not None and t < self.start:  # before the ground truth starts (the warm-up): left out
            self.skipped += 1
            return False
        self.file.write("%.6f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n" % (t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self.rows.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self.count += 1
        return True


def say(msg):
    """To the launch's screen, also after rclpy's shutdown (the summary comes after Ctrl-C)"""
    print("[record_poses] " + msg, flush=True)


def main():
    # Ctrl-C (or the launch's SIGINT, SIGTERM) only ends the spinning, so a second one doesn't cut the summary short:
    # Ctrl-C in a terminal reaches every node, and ros2 launch sends each another SIGINT after it
    rclpy.init(args=sys.argv, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append(True))
    node = rclpy.create_node("record_poses")
    prefix = node.declare_parameter("prefix", "").value
    if not prefix:
        say("the prefix param is required")
        sys.exit(1)
    label = node.declare_parameter("label", "SuperVINS").value
    odom_topic = node.declare_parameter("odom_topic", "/supervins_estimator/odometry").value
    kind, gt_source = vio_ros.ground_truth(node.declare_parameter("gt", "").value)
    offset = vio_ros.time_offset(node.declare_parameter("time_offset", "0").value, say)

    do_ate = node.declare_parameter("ate", True).value
    gt_start = float(node.declare_parameter("gt_start_time", 0.0).value)
    yaw_only = node.declare_parameter("align_yaw_only", False).value
    if gt_start and kind != "file":
        say("gt_start_time needs the ground truth from a file")
        sys.exit(1)

    def path(name):
        return prefix + name + ".txt" if prefix.endswith("/") else "%s_%s.txt" % (prefix, name)

    gt = None
    start = None
    if kind == "file":
        g = vio_ros.gt_from(vio_ros.load_tum(gt_source), gt_start)
        if gt_start:
            if not len(g):
                say("no ground truth after gt_start_time %.3f in %s" % (gt_start, gt_source))
                sys.exit(1)
            start = g[0, 0]  # the estimator's file starts with the ground truth's first pose
        np.savetxt(path("gt"), g, fmt="%.6f" + " %.9f" * 7)
        gt_rows = g
        say("ground truth: %d poses from %s%s, copied to %s" % (len(g), gt_source, " from t %.3f" % gt_start
                                                              if gt_start else "", path("gt")))
    est = TumWriter(path(label.lower()), offset, start)
    if kind == "topic":
        gt = TumWriter(path("gt"))
        vio_ros.ImuGroundTruth(node, gt_source, gt.write)
    lags = []  # how far each pose is behind the ROS clock when it arrives (s)

    def on_pose(t, pose):
        if est.write(t, pose):
            lags.append(node.get_clock().now().nanoseconds * 1e-9 - t)

    vio_ros.PoseSubscriber(node, odom_topic, on_pose)
    say("writing %s%s" % (est.path, {"file": " (ground truth from the file)", "topic": " and " + path("gt"),
                                     None: " (no ground truth)"}[kind]))
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    # Stopping now: a later SIGINT (the launch sends one more on each shutdown event, e.g. a required node's end)
    # would kill this during the teardown or Python's exit (exit code -2); ignored, it survives even that
    signal.signal(signal.SIGINT, signal.SIG_IGN)

    say("%d %s poses%s%s" % (est.count, label, " (and %d in the warm-up before the ground truth, left out)" % est.skipped
                             if start is not None else "", ", %d ground-truth" % gt.count if gt else ""))
    # the run's numbers, for plotting runs together later (YAML)
    summary = {"label": label, "trajectory": os.path.abspath(est.path), "poses": est.count}
    if start is not None:
        summary.update(trajectory_from_t=float(start), warmup_poses_left_out=est.skipped)
    if kind:
        summary["ground_truth"] = os.path.abspath(path("gt"))
    if lags:
        say("lag behind the ROS clock: mean %.3f s, max %.3f s, last pose %.3f s" % (np.mean(lags), np.max(lags),
                                                                                     lags[-1]))
        summary.update(lag_mean_s=float(np.mean(lags)), lag_max_s=float(np.max(lags)), lag_last_s=float(lags[-1]))
    if kind and do_ate:
        g = np.array(gt.rows).reshape(-1, 8) if gt else gt_rows
        g = g[np.argsort(g[:, 0], kind="stable")]
        e = np.array(est.rows).reshape(-1, 8)
        r = vio_ros.ate(e[:, :4], g[:, :4])
        if r is None:
            say("no ATE: fewer than 3 %s poses with ground truth within 10 ms" % label)
        else:
            say("ATE (SE(3)-aligned, as evo_ape -a): RMSE %.3f m, mean %.3f m, median %.3f m, max %.3f m"
                % (r["rmse"], r["mean"], r["median"], r["max"]))
            say("  over %d %s poses with ground truth (%.1f s, ground-truth path %.1f m); Sim(3): RMSE %.3f m, "
                "scale %.4f" % (r["n"], label, r["duration"], r["gt_path"], r["sim3_rmse"], r["scale"]))
            summary.update({"ate_se3_" + k: float(r[k]) for k in ("rmse", "mean", "median", "max")})
            summary.update(ate_sim3_rmse=float(r["sim3_rmse"]), sim3_scale=float(r["scale"]), matched_poses=int(r["n"]),
                           duration_s=float(r["duration"]), gt_path_m=float(r["gt_path"]))
        an = vio_ros.anchored(e, g, yaw_only)
        if an is not None:
            say("anchored at its first pose with ground truth (t %.3f, %s): error RMSE %.3f m, max %.3f m, at the end "
                "%.3f m over %.1f s" % (an["t0"], "yaw only" if yaw_only else "full pose", an["rmse"], an["max"],
                                        an["final"], an["duration"]))
            summary.update(anchor_t=float(an["t0"]), anchored_rmse=float(an["rmse"]), anchored_max=float(an["max"]),
                           anchored_final=float(an["final"]), anchor_yaw_only=bool(yaw_only))
    out = path(label.lower() + "_summary")
    with open(out, "w") as f:
        f.writelines("%s: %s\n" % (k, ("%.6g" % v) if isinstance(v, float) else
                                    ('"%s"' % v if isinstance(v, str) else v)) for k, v in summary.items())
    say("wrote " + out)


if __name__ == "__main__":
    main()
