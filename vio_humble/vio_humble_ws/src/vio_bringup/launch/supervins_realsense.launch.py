"""SuperVINS (SuperPoint + LightGlue features, VINS-Fusion back end; the ROS 2 port in this workspace) on a RealSense
D435i ROS 2 bag, in one of three setups, all with the IMU /camera/imu (ROS 2 version of supervins_uzhfpv's
realsense_bag.launch; the bag is played as it is, no conversion):
  ros2 launch vio_bringup supervins_realsense.launch.py bag:=/root/data/sim/orchard_2026-11-26-14-32-51   (colour + IMU)
  ... stereo:=false    infra1 + IMU (or color:=false)
  ... stereo:=true    infra1 + infra2 + IMU
  ... stereo:=true gt:=/root/data/sim/orchard_2026-11-26-14-32-51_gt/gt_imu.txt    with ground truth
  ... images:=let    on LET-NET2's output images instead of the camera's: let_vins' let_image_node runs LET-NET2 on
                     each camera image and publishes the map as one channel (let_output) on /let_net/<camera topic>;
                     SuperPoint detects and LightGlue matches on those (vio_realsense.launch.py detector:=superpoint
                     matcher:=lightglue front_end:=let). Results <bag>_letimg_<setup>_*
  ros2 launch vio_bringup supervins_realsense.launch.py live:=true    live on the running simulation's camera and
      IMU, as config/live_sim.yaml says (stereo + IMU)
  ros2 launch vio_bringup supervins_realsense.launch.py --show-args         all args
The cameras and their extrinsics come from the bag, or with live:=true from the live topics:
scripts/realsense_to_vins.py reads camera_info and /tf_static and writes SuperVINS's config (<results_prefix>_vins.yaml,
_vins_cam0.yaml, _vins_cam1.yaml) from them, config/supervins_realsense_settings.yaml and the args below, before any
node starts, and logs what it took (live: it waits for the topics first).
Mono + IMU initialises from motion. Stereo + IMU takes gravity from the accelerometer at the first frame, so start
with the camera still (bag_start).
Writes <results_prefix>_supervins.txt (TUM, IMU pose), _gt.txt (with gt), _timing.txt and _view.mp4 (a results_prefix
ending in /: the folder they go in, as supervins.txt, gt.txt ... vins.yaml). With gt the recorder logs the ATE when
the run ends. (config_dir: the config goes there instead.)
Live (live:=true) the simulation publishes the camera and IMU on this container's DDS domain under the names
live_config (default config/live_sim.yaml) gives; the cameras come from their camera_info and /tf_static, the setup
(stereo, infra1 or color) from live_config's cameras, nothing is played, and the results go to the run's own folder
/root/data/live/results/live_<date>_<time>_<setup>/, named without the prefix (supervins.txt, gt.txt, view.mp4 ...).
With bag:=... play:=false the bag gives only the cameras.
"""
import os
import re
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, Shutdown
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vio_run  # noqa: E402 (this folder's)

ARGS = vio_run.ARGS + vio_run.LET_ARGS + [
    ("settings", os.path.join(get_package_share_directory("vio_bringup"), "config", "supervins_realsense_settings.yaml"),
     "the rest of SuperVINS's config"),
    # Features
    ("max_features", "600", "the strongest keypoints per frame that LightGlue gets; 0: all"),
    ("min_dist", "20", "min distance between features [px], for 640 px wide images (scaled to the camera's width)"),
    ("match_threshold", "0.5", "LightGlue keeps matches with score > this; scores are <= 1"),
    ("lightglue_model", "../supervins_estimator/weights_dpl/superpoint_lightglue_fused.onnx",
     "LightGlue ONNX model: relative to SuperVINS's supervins_estimator folder, or absolute"),
    ("stereo_matcher", "lightglue", "stereo only, how the left features are found in the right image. lightglue: "
                                    "SuperPoint + LightGlue on the right image too; klt: optical flow, as VINS-Fusion"),
    ("stereo_klt_max_dy", "2.5", "klt: results more than this [px] off the left feature's row are dropped; 0: no check"),
    ("timing", "true", "per-frame front-end timing to <results_prefix>_timing.txt"),
    # Back end
    ("multiple_thread", "2", "2: every frame, in its own thread, outliers fed back; 1: every second frame; 0: every "
                             "frame, in the image thread"),
    ("max_solver_time", "1.0", "[s], bounds a stuck solve"),
    ("max_num_iterations", "8", "solver iterations per frame"),
    ("keyframe_parallax", "5.0", "keyframe selection threshold [px]"),
    # IMU and camera-IMU
    ("estimate_extrinsic", "0", "0 (default, static): trust body_T_cam0/1 from /tf_static (or camchain), 1: refine them online"),
    ("estimate_td", "0", "0 (default, static): fix td, 1: refine it online"),
    ("td", "0.0", "[s]; image clock + td = IMU clock"),
    ("acc_n", "0.1", "accelerometer white noise"),
    ("gyr_n", "0.01", "gyroscope white noise"),
    ("acc_w", "0.001", "accelerometer bias random walk"),
    ("gyr_w", "0.0001", "gyroscope bias random walk"),
    # QoS of the node's subscriptions (a bag recorded from the RealSense driver: IMU best effort, images reliable)
    ("imu_reliable", "false", "false: the IMU is subscribed best effort (hears both kinds of publisher)"),
    ("image_reliable", "true", "true: the images are subscribed reliable; false for a best-effort camera"),
]
RATE = {"stereo": "0.25"}  # stereo with lightglue runs both networks a second time per frame; otherwise 0.5


def setup(context):
    a = vio_run.values(context, ARGS)
    vio_run.check(a)
    if a["stereo_matcher"] not in ("lightglue", "klt"):
        raise RuntimeError("stereo_matcher %s: use lightglue or klt" % a["stereo_matcher"])
    vio_run.check_let(a, False)
    let_images = a["images"] == "let"
    camera = vio_run.camera(a)
    prefix = vio_run.results_prefix(a, ("letimg_" if let_images else "") + camera)
    sets = {"max_keypoints": a["max_features"], "min_dist": a["min_dist"], "matche_score_threshold": a["match_threshold"],
            "matcher_weight_path": a["lightglue_model"],
            "timing_path": vio_run.result(prefix, "timing.txt") if vio_run.flag(a["timing"]) else "",
            "stereo_klt": int(a["stereo_matcher"] == "klt"), "stereo_klt_max_dy": a["stereo_klt_max_dy"]}
    sets.update({k: a[k] for k in ("multiple_thread", "max_solver_time", "max_num_iterations", "keyframe_parallax",
                                   "estimate_extrinsic", "estimate_td", "td", "acc_n", "gyr_n", "acc_w", "gyr_w")})
    config = os.path.abspath(vio_run.result(vio_run.config_prefix(a, prefix), "vins.yaml"))

    def start(context):
        """SuperVINS and the nodes around it, once realsense_to_vins.py has written its config"""
        text = open(config).read()  # the topics the estimator will subscribe to
        topics = [re.search(r'^%s:\s*"(.*)"' % key, text, re.M).group(1)
                  for key in ["image0_topic", "image1_topic"][:int(re.search(r"^num_of_cam:\s*(\d+)", text,
                                                                             re.M).group(1))]
                  + ["imu_topic"]]
        play = vio_run.flag(a["play"])
        nodes, wait_also, view = [], {}, {}
        if let_images:  # SuperVINS reads /let_net/<camera topic>; let_image_node turns each camera topic into that
            width = int(re.search(r"^image_width:\s*(\d+)", text, re.M).group(1))
            height = int(re.search(r"^image_height:\s*(\d+)", text, re.M).group(1))
            node, cams, wait_also, view = vio_run.let_images(a, topics[:-1], width, height, prefix, camera)
            nodes.append(node)
            topics = cams + topics[-1:]
        estimator = Node(package="supervins", executable="supervins_node", name="supervins_estimator",
                         arguments=[config],
                         parameters=[{"use_sim_time": play, "imu_reliable": vio_run.flag(a["imu_reliable"]),
                                      "image_reliable": vio_run.flag(a["image_reliable"])}],
                         output="screen", emulate_tty=True, on_exit=Shutdown(reason="SuperVINS has ended"))
        # time_offset: the config, for its td. SuperVINS stamps a pose with its image's time; the state is at that + td
        e = vio_run.ESTIMATORS["supervins"]
        return nodes + [estimator] + vio_run.around(a, e["label"], prefix, a["rate"] or RATE.get(camera, "0.5"),
                                                    e["pose"], e["image"], config, topics, wait_also=wait_also, **view)

    source = ["--live"] if vio_run.flag(a["live"]) else ["--bag", a["bag"]]
    return vio_run.config_writer(
        "realsense_to_vins.py", source + ["--camera", camera, "--settings", a["settings"], "--out", config,
                                          "--camchain=" + a["camchain"]]
        + (["--image-topic-prefix", vio_run.LET_PREFIX] if let_images else [])
        + [x for kv in sets.items() for x in ("--set", "%s=%s" % kv)], start)


def generate_launch_description():
    return LaunchDescription(vio_run.declare(ARGS) + [OpaqueFunction(function=setup)])
