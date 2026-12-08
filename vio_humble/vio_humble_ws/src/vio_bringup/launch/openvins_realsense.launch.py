"""OpenVINS (MSCKF, ov_msckf v2.7) on a RealSense D435i ROS 2 bag, in one of three setups, all with the IMU
/camera/imu (ROS 2 version of supervins_uzhfpv's openvins_realsense_bag.launch; same recorder and live plot as
supervins_realsense.launch.py, so the numbers compare):
  ros2 launch vio_bringup openvins_realsense.launch.py bag:=/root/data/sim/orchard_2026-11-26-14-32-51   (colour + IMU)
  ... stereo:=false    infra1 + IMU (or color:=false)
  ... stereo:=true    infra1 + infra2 + IMU
  ... tracker:=orb    ORB descriptors instead of KLT
  ... images:=let     stock OpenVINS on LET-NET2's output images instead of the camera's: let_vins' let_image_node runs
                      LET-NET2 on each camera image and publishes the map, reduced to one channel (let_output), as
                      /let_net/<camera topic> with the same stamp; OpenVINS (its KLT, tracker klt) detects, tracks and
                      estimates on those, with histogram_method NONE. vio_realsense.launch.py back_end:=openvins
                      front_end:=let runs this
  ... tracker:=let    (openvins_letnet.patch) instead: KLT on LET-NET2's 3-channel maps inside OpenVINS, corners
                      detected on the grey camera image, as LET-NET2's own VINS does. The tracking image (live
                      window, _view.mp4) shows the tracks on LET-NET2's maps, what KLT tracks on, not the camera
                      images; with tracker klt or orb it shows them on the camera images
  ... stereo:=true gt:=/root/data/sim/orchard_2026-11-26-14-32-51_gt/gt_imu.txt    with ground truth
  ros2 launch vio_bringup openvins_realsense.launch.py live:=true    live on the running simulation's camera and
      IMU, as config/live_sim.yaml says (stereo + IMU)
The cameras come from the bag, or with live:=true from the live topics: scripts/openvins_config.py copies
config/openvins_realsense (OpenVINS's rs_d455 config, dynamic initialisation on) to <results_prefix>_ov/, writes
kalibr_imucam_chain.yaml there from camera_info and /tf_static (the same cameras as SuperVINS gets) and sets the args
below in estimator_config.yaml, before any node starts (live: it waits for the topics first). The extrinsics,
intrinsics and td stay as given (static, the default); with an estimate_* arg 1 that one is refined online from there. acc_n, gyr_n, acc_w, gyr_w
(Kalibr's continuous-time densities, as OpenVINS reads them) replace the template's IMU noise in the copied
kalibr_imu_chain.yaml (e.g. a simulator's IMU); the VINS launches' args of the same names are VINS-Fusion's, a
different convention.
Writes <results_prefix>_openvins.txt (TUM, IMU pose from /ov_msckf/poseimu, IMU clock), _gt.txt (with gt),
_let_timing.txt (images let: let_image_node's per-image times),
_timing.txt (OpenVINS's per-frame timing), _view.mp4 and the config folder _ov/ (a results_prefix ending in /: the
folder they go in, as openvins.txt, gt.txt ... ov/). With gt the recorder logs the ATE when the run ends. (config_dir:
the config folder goes there instead.)
Live (live:=true) the simulation publishes the camera and IMU on this container's DDS domain under the names
live_config (default config/live_sim.yaml) gives; the cameras come from their camera_info and /tf_static, the setup
(stereo, infra1 or color) from live_config's cameras, nothing is played, and the results go to the run's own folder
/root/data/live/results/live_<date>_<time>_<setup>/, named without the prefix (openvins.txt, gt.txt, view.mp4, ov/ ...).
With bag:=... play:=false the bag gives only the cameras.
"""
import os
import re
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, Shutdown
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vio_run  # noqa: E402 (this folder's)

ARGS = vio_run.ARGS + vio_run.LET_ARGS + [
    ("template", os.path.join(get_package_share_directory("vio_bringup"), "config", "openvins_realsense"),
     "OpenVINS config folder to start from (without kalibr_imucam_chain.yaml: the cameras come from the bag or live)"),
    ("td", "0.0", "[s] (with estimate_td 1: the start of the online estimate); image stamp + td = IMU clock"),
    ("estimate_extrinsic", "0", "0 (default, static): keep the camera-IMU extrinsics, 1: refine them online (calib_cam_extrinsics)"),
    ("estimate_td", "0", "0 (default, static): keep td, 1: refine it online (calib_cam_timeoffset)"),
    ("estimate_intrinsics", "0", "0 (default, static): keep the camera intrinsics, 1: refine them online (calib_cam_intrinsics)"),
    ("tracker", "klt", "klt, orb (ORB descriptors + ratio test), or let (KLT on LET-NET2's feature maps, detection on "
                       "the grey image)"),
    ("num_pts", "200", "features per camera"),
    ("fast_threshold", "", "FAST corner threshold (lower: more corners, e.g. on LET-NET2's low-contrast grey maps). "
                           "Empty: the template's (30)"),
    ("min_px_dist", "", "min distance between features [px]. Empty: the template's (15)"),
    ("max_slam", "", "features kept in the state (SLAM features). Empty: the template's (50)"),
    ("max_msckf_in_update", "", "MSCKF features per update. Empty: the template's (40)"),
    ("zupt", "", "zero-velocity updates (try_zupt). Empty: the template's (off): the static initialisation waits for a "
                 "jerk (init_imu_thresh) after a still period. start: on until the first motion only, so OpenVINS "
                 "initialises at rest without a jerk (e.g. a bag started while hovering); always: whenever still"),
    ("acc_n", "", "[m/s^2/sqrt(Hz)] accelerometer white noise density (Kalibr's accelerometer_noise_density), empty: "
                  "the template's kalibr_imu_chain.yaml (D435i: 0.00208)"),
    ("gyr_n", "", "[rad/s/sqrt(Hz)] gyroscope white noise density (gyroscope_noise_density), empty: the template's "
                  "(0.000205)"),
    ("acc_w", "", "[m/s^3/sqrt(Hz)] accelerometer bias random walk (accelerometer_random_walk), empty: the template's "
                  "(0.000413)"),
    ("gyr_w", "", "[rad/s^2/sqrt(Hz)] gyroscope bias random walk (gyroscope_random_walk), empty: the template's "
                  "(0.0000111)"),
    ("verbosity", "INFO", "ALL, DEBUG, INFO (the state after every image), WARNING, ERROR, SILENT"),
    ("timing", "true", "OpenVINS's per-frame timing to <results_prefix>_timing.txt"),
    ("rviz", "false", "OpenVINS's own rviz2 view"),
]


def kalibr(path):
    """A Kalibr file of the config folder (OpenCV YAML: first line %YAML:1.0)"""
    return yaml.safe_load(re.sub(r"\A%YAML:1.0[^\n]*\n", "", open(path).read()))


def setup(context):
    a = vio_run.values(context, ARGS)
    vio_run.check(a)
    if a["tracker"] not in ("klt", "orb", "let"):
        raise RuntimeError("tracker %s: use klt, orb or let" % a["tracker"])
    let = a["tracker"] == "let"
    vio_run.check_let(a, let)
    let_images = a["images"] == "let"
    if let_images and let:
        raise RuntimeError("images:=let with tracker:=let would run LET-NET2 on its own output: use tracker klt or orb")
    camera = vio_run.camera(a)
    stereo = camera == "stereo"
    # images let: results/<bag>_ov_<setup>_<tracker>_letimg_*
    prefix = vio_run.results_prefix(a, "ov_%s_%s%s" % (camera, a["tracker"], "_letimg" if let_images else ""))

    def true(value):
        return "true" if value else "false"

    sets = {"max_cameras": 2 if stereo else 1, "use_stereo": true(stereo), "use_klt": true(a["tracker"] in ("klt", "let")),
            "num_pts": a["num_pts"], "verbosity": a["verbosity"],
            "record_timing_information": true(vio_run.flag(a["timing"])),
            "record_timing_filepath": vio_run.result(prefix, "timing.txt"),
            "calib_cam_extrinsics": true(vio_run.flag(a["estimate_extrinsic"])),
            "calib_cam_timeoffset": true(vio_run.flag(a["estimate_td"])),
            "calib_cam_intrinsics": true(vio_run.flag(a["estimate_intrinsics"]))}
    sets.update({k: a[k] for k in ("fast_threshold", "min_px_dist", "max_slam", "max_msckf_in_update") if a[k] != ""})
    if a["zupt"] not in ("", "start", "always"):
        raise RuntimeError("zupt %s: empty (the template's), start or always" % a["zupt"])
    if a["zupt"]:  # with ZUPT, OpenVINS's static initialisation needs stillness instead of a jerk (VioManagerHelper)
        sets.update({"try_zupt": "true", "zupt_only_at_beginning": true(a["zupt"] == "start")})
    if let:
        sets.update({"let_model": os.path.abspath(a["let_model"]), "let_device": a["let_device"],
                     "let_threads": a["let_threads"]})
    imu_sets = {key: a[arg] for arg, key in (("acc_n", "accelerometer_noise_density"), ("gyr_n", "gyroscope_noise_density"),
                                             ("acc_w", "accelerometer_random_walk"), ("gyr_w", "gyroscope_random_walk"))
                if a[arg] != ""}
    if let_images:
        sets["histogram_method"] = "NONE"  # the maps as LET-NET2 makes them, not equalised
    folder = os.path.abspath(vio_run.result(vio_run.config_prefix(a, prefix), "ov"))
    config = os.path.join(folder, "estimator_config.yaml")  # openvins_config.py's CONFIG in the folder

    def start(context):
        """OpenVINS and the nodes around it, once openvins_config.py has written its config folder"""
        cams = kalibr(os.path.join(folder, "kalibr_imucam_chain.yaml"))  # the topics OpenVINS will subscribe to
        topics = [cams["cam%d" % i]["rostopic"] for i in range(sets["max_cameras"])]
        imu = kalibr(os.path.join(folder, "kalibr_imu_chain.yaml"))["imu0"]["rostopic"]
        play = vio_run.flag(a["play"])
        nodes, wait_also, view = [], {}, {}
        if let_images:
            # OpenVINS reads /let_net/<camera topic>; let_image_node turns each camera topic into that
            width, height = cams["cam0"]["resolution"]
            node, topics, wait_also, view = vio_run.let_images(a, topics, width, height, prefix, camera)
            nodes.append(node)
        topics.append(imu)
        nodes += [Node(package="ov_msckf", executable="run_subscribe_msckf", namespace="ov_msckf",
                      name="run_subscribe_msckf", parameters=[{"use_sim_time": play, "config_path": config}],
                      output="screen", emulate_tty=True, on_exit=Shutdown(reason="OpenVINS has ended"))]
        if vio_run.flag(a["rviz"]):
            nodes.append(Node(package="rviz2", executable="rviz2", parameters=[{"use_sim_time": play}],
                              arguments=["-d", os.path.join(get_package_share_directory("ov_msckf"), "launch",
                                                            "display_ros2.rviz")]))
        # /ov_msckf/poseimu is stamped on the IMU clock (image time + its td), as the ground truth: no time offset
        e = vio_run.ESTIMATORS["openvins"]
        return nodes + vio_run.around(a, e["label"], prefix, a["rate"] or "0.5", e["pose"], e["image"], "0", topics,
                                      wait_also=wait_also, **view)

    source = ["--realsense-live"] if vio_run.flag(a["live"]) else ["--realsense-bag", a["bag"]]
    return vio_run.config_writer(
        "openvins_config.py", ["--template", a["template"], "--out", folder] + source
        + ["--camera", camera, "--camchain=" + a["camchain"], "--td", a["td"]]
        + (["--image-topic-prefix", vio_run.LET_PREFIX] if let_images else [])
        + [x for kv in sets.items() for x in ("--set", "%s=%s" % kv)]
        + [x for kv in imu_sets.items() for x in ("--imu-set", "%s=%s" % kv)], start)


def generate_launch_description():
    return LaunchDescription(vio_run.declare(ARGS) + [OpaqueFunction(function=setup)])
