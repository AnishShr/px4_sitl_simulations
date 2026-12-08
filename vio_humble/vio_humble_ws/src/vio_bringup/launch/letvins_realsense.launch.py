"""LET-VINS: LET-NET2 (linyicheng1/LET-NET2, a learned 3-channel feature map that VINS-Fusion's pyramidal LK tracks
GFTT corners on) with VINS-Fusion's back end, the ROS 2 port let_vins in this workspace (vio_bringup patch
letvins_ros2.patch; LET-NET2 runs in ONNX Runtime, CUDA or CPU, instead of TensorRT). On a RealSense D435i ROS 2 bag
in one of three setups, all with the IMU /camera/imu, with the same config writer, recorder and live plot as
supervins_realsense.launch.py and openvins_realsense.launch.py, so the numbers compare:
  ros2 launch vio_bringup letvins_realsense.launch.py bag:=/root/data/sim/orchard_2026-11-26-14-32-51   (colour + IMU)
  ... stereo:=false    infra1 + IMU (or color:=false)
  ... stereo:=true    infra1 + infra2 + IMU
  ... stereo:=true gt:=/root/data/sim/orchard_2026-11-26-14-32-51_gt/gt_imu.txt    with ground truth
  ... stereo:=true    also runs mono (infra1 + IMU) alongside, both tracks in one live plot; with_mono:=false: not
  ... flow_type:=0    VINS-Fusion's own KLT on the images, no network (the same back end: a plain VINS-Fusion run)
  ... let_device:=cpu    LET-NET2 on the CPU (~7 ms per 848x480 image with 4 threads)
  ... detector:=superpoint    new features from SuperPoint (SuperVINS's weights_dpl/superpoint.onnx) instead of
                              GFTT, on detect_on's image, tracked with KLT as before (flow_type)
  ... images:=let flow_type:=0    let_image_node runs LET-NET2 on the camera images and this gets only its maps
                          (bgr8): KLT on them, detection on their grey, tracks drawn on them; no network in let_vins
                          (vio_realsense.launch.py front_end:=let). Results _letmap_<gftt|sp>_<setup>_*
  ... detect_on:=image    flow_type 2 detects on the camera image, as LET-NET2's own VINS (default with flow_type 2:
                          let, LET-NET2's map as grey, so detection, tracking, stereo matching and the drawn tracks
                          are all on LET-NET2's output). Results _letvins_<gftt|sp>-<let|img>_<setup>_*
  ros2 launch vio_bringup letvins_realsense.launch.py live:=true    live on the running simulation's camera and
      IMU, as config/live_sim.yaml says (stereo + IMU)
  ros2 launch vio_bringup letvins_realsense.launch.py --show-args         all args
The model is LET-NET2's published weights (LET-NET2/weight/letnet2.pth) as ONNX, exported with
scripts/export_letnet2_onnx.py: vio_bringup/models/letnet2_desc.onnx, which setup_workspace.py copies to
LET-NET2/weight/letnet2_desc.onnx.
The cameras and their extrinsics come from the bag (or live topics): scripts/realsense_to_vins.py writes the VINS config
(<results_prefix>_vins.yaml, _vins_cam0.yaml, _vins_cam1.yaml) from camera_info and /tf_static,
config/letvins_realsense_settings.yaml and the args below, before any node starts.
Mono + IMU initialises from motion. Stereo + IMU takes gravity from the accelerometer at the first frame, so start
with the camera still (bag_start).
With stereo and with_mono (default) two estimators run: let_vins_estimator (stereo) and let_vins_mono (infra1 + IMU),
labels LetVINS_stereo and LetVINS_mono, results results/<bag>_letvins_stereo_* and results/<bag>_letvins_mono_* (live:
the folders live_<date>_<time>_letvins_stereo/ and _letvins_mono/), each
with its ATE; each logs its own [timing] line (LET-NET2 inference per frame and per image).
Writes <results_prefix>_letvins.txt (TUM, IMU pose; _vinsfusion.txt with flow_type 0; with_mono: _letvins_stereo.txt), _gt.txt (with gt),
_timing.txt (per frame: network and front-end time, features), _view.mp4 (tracking image, LET-NET2's output under
it with show_cnn, and the track). With gt the recorder logs the ATE when the
run ends. Results prefix default: results/<bag>_letvins_<setup> (flow_type 0: _vinsklt_<setup>) next to the bag;
live, the run's own folder /root/data/live/results/live_<date>_<time>_letvins_<setup>/ with the files named without the
prefix (letvins.txt, gt.txt, view.mp4 ...), as with any results_prefix ending in /.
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

ARGS = vio_run.ARGS + [a for a in vio_run.LET_ARGS if a[0] not in ("let_model", "let_device", "let_threads",
                                                                   "show_cnn")] + [
    ("settings", os.path.join(get_package_share_directory("vio_bringup"), "config", "letvins_realsense_settings.yaml"),
     "the rest of the VINS config"),
    # Front end
    ("flow_type", "2", "2: LK on LET-NET2's feature maps (LET-VINS); 0: LK on the images (plain VINS-Fusion)"),
    ("let_model", "weight/letnet2_desc.onnx", "LET-NET2 ONNX model (export_letnet2_onnx.py): relative to the LET-NET2 "
                                              "repository, or absolute"),
    ("let_device", "cuda", "cuda or cpu: ONNX Runtime's execution provider for LET-NET2"),
    ("let_threads", "0", "CPU threads of ONNX Runtime (let_device cpu); 0: its default"),
    ("max_cnt", "150", "max features tracked (GFTT tops up to this); LET-NET2's EuRoC config has 100 at 752x480"),
    ("min_dist", "30", "min distance between features [px], for 640 px wide images (scaled to the camera's width)"),
    ("detector", "gftt", "new features: gftt (cv::goodFeaturesToTrack, VINS-Fusion's) or superpoint (SuperPoint "
                         "keypoints, strongest first, min_dist apart)"),
    ("detect_on", "", "the image the detector runs on: let (LET-NET2's map as grey) or image (the grey camera image). "
                      "Empty: let with flow_type 2 (everything on LET-NET2's output), image with 0. LET-NET2's own "
                      "VINS detects on the image: detect_on:=image"),
    ("superpoint_model", os.path.join(os.environ.get("WS", "/root/vio_humble_ws"), "src", "SuperVINS",
                                      "supervins_estimator", "weights_dpl", "superpoint.onnx"),
     "detector superpoint: the SuperPoint ONNX model (SuperVINS's); runs on let_device"),
    ("superpoint_size", "512", "detector superpoint: the image's longer side for SuperPoint [px] (SuperVINS's 512); "
                               "0: full size"),
    ("timing", "true", "per-frame front-end timing to <results_prefix>_timing.txt"),
    ("with_mono", "true", "stereo only: also run LET-VINS on the left camera (infra1) + IMU alone, on the same playback, "
                          "as node let_vins_mono: its own results (<results_prefix>_mono, default _letvins_mono), "
                          "ATE and timing, its track in blue in the same live plot. false: stereo alone"),
    ("draw_on", "", "what the tracking image (live window, _view.mp4) draws the tracks on: let (LET-NET2's 3-channel "
                    "maps, what KLT tracks on; flow_type 2) or image (the grey camera images). Empty: let with flow_type "
                    "2, image with 0"),
    ("show_cnn", "", "true: the live window also shows LET-NET2's maps (without tracks) under the tracking image "
                     "(flow_type 2). Empty: true when draw_on is image, false when the tracks are on the maps already"),
    # Back end (VINS-Fusion's, unchanged by LET-NET2)
    ("multiple_thread", "1", "1: the back end in its own thread, on every second frame (VINS-Fusion's and LET-NET2's "
                             "configs); 0: every frame, in the image thread"),
    ("max_solver_time", "0.04", "[s] per solve, as LET-NET2's configs (real time)"),
    ("max_num_iterations", "8", "solver iterations per frame"),
    ("keyframe_parallax", "10.0", "keyframe selection threshold [px]"),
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


def setup(context):
    a = vio_run.values(context, ARGS)
    vio_run.check(a)
    if a["flow_type"] not in ("0", "2"):
        raise RuntimeError("flow_type %s: use 2 (LET-NET2) or 0 (KLT on the images); LET-NET2's 1 and 3 need "
                           "networks it doesn't publish" % a["flow_type"])
    if a["let_device"] not in ("cuda", "cpu"):
        raise RuntimeError("let_device %s: use cuda or cpu" % a["let_device"])
    let = a["flow_type"] == "2"
    # let_model relative to the LET-NET2 repository (as let_vins resolves it); let_image_node needs it absolute
    a_let = dict(a, let_model=a["let_model"] if os.path.isabs(a["let_model"]) else os.path.join(
        os.environ.get("WS", "/root/vio_humble_ws"), "src", "LET-NET2", a["let_model"]))
    vio_run.check_let(a_let, let)
    let_images = a["images"] == "let"  # the input images are let_image_node's maps
    if let_images and let:
        raise RuntimeError("images:=let with flow_type 2 would run LET-NET2 on its own output: flow_type:=0")
    if let_images and a["let_output"] != "bgr":
        raise RuntimeError("images:=let: LET-VINS tracks on the 3-channel maps, let_output bgr")
    if let_images and a["detect_on"] not in ("", "image"):
        raise RuntimeError("images:=let: the detector runs on the maps it gets (detect_on image)")
    draw_on = a["draw_on"] or ("let" if let or let_images else "image")
    if draw_on not in ("let", "image") or (draw_on == "let" and not (let or let_images)):
        raise RuntimeError("draw_on %s: use image, or let with flow_type 2 or images let" % draw_on)
    show_cnn = vio_run.flag(a["show_cnn"]) if a["show_cnn"] else draw_on == "image"
    if a["detector"] not in ("gftt", "superpoint"):
        raise RuntimeError("detector %s: use gftt or superpoint" % a["detector"])
    detect_on = "image" if let_images else (a["detect_on"] or ("let" if let else "image"))
    if detect_on not in ("image", "let"):
        raise RuntimeError("detect_on %s: use let or image" % detect_on)
    if a["detector"] == "superpoint" and not os.path.isfile(a["superpoint_model"]):
        raise RuntimeError("superpoint_model %s not found" % a["superpoint_model"])
    needs_let = let or detect_on == "let"  # LET-NET2 runs for the tracking or the detection
    camera = vio_run.camera(a)
    with_mono = camera == "stereo" and vio_run.flag(a["with_mono"])
    if with_mono and let_images:
        raise RuntimeError("images:=let runs stereo alone: with_mono:=false")
    name = "letvins" if let else "vinsklt"
    if let_images:  # e.g. letmap_gftt: everything on let_image_node's maps
        name = "letmap_" + ("sp" if a["detector"] == "superpoint" else "gftt")
    elif a["detector"] == "superpoint" or detect_on == "let":  # e.g. letvins_sp-let, letvins_gftt-let; GFTT on the image: none
        name += "_%s-%s" % ("sp" if a["detector"] == "superpoint" else "gftt", "let" if detect_on == "let" else "img")
    prefix = vio_run.results_prefix(a, name + "_" + camera)
    # the mono run's results: <results_prefix>_mono, or by default results/<bag>_letvins_mono next to _letvins_stereo
    # (a folder prefix, ending in /: the folder <results_prefix without />_mono/, or live_<stamp>_letvins_mono/)
    prefix_mono = ""
    if with_mono:
        base = prefix.rstrip("/")
        prefix_mono = (base if a["results_prefix"] else base[:-len("_stereo")]) + "_mono" \
            + ("/" if prefix.endswith("/") else "")

    def sets_for(run_prefix):
        sets = {"flow_type": a["flow_type"], "max_cnt": a["max_cnt"], "min_dist": a["min_dist"],
                "timing_path": vio_run.result(run_prefix, "timing.txt") if vio_run.flag(a["timing"]) else ""}
        if needs_let or a["detector"] == "superpoint":  # SuperPoint runs on let_device too
            sets.update({"let_model": a["let_model"], "let_device": a["let_device"], "let_threads": a["let_threads"]})
        sets.update({"detector": a["detector"], "detect_on": detect_on, "draw_on": draw_on})
        if a["detector"] == "superpoint":
            sets.update({"superpoint_model": os.path.abspath(a["superpoint_model"]),
                         "superpoint_size": a["superpoint_size"]})
        sets.update({k: a[k] for k in ("multiple_thread", "max_solver_time", "max_num_iterations", "keyframe_parallax",
                                       "estimate_extrinsic", "estimate_td", "td", "acc_n", "gyr_n", "acc_w", "gyr_w")})
        return sets

    config = os.path.abspath(vio_run.result(vio_run.config_prefix(a, prefix), "vins.yaml"))
    config_mono = os.path.abspath(vio_run.result(vio_run.config_prefix(a, prefix_mono), "vins.yaml")) \
        if with_mono else ""
    e = vio_run.ESTIMATORS["letvins"]
    label = e["label"] if let else "VINSFusion"
    # two runs: LetVINS_stereo and LetVINS_mono (the recorders' files, the plot's legend, the logs)
    label_main, label_mono = (label + "_stereo", label + "_mono") if with_mono else (label, "")
    play = vio_run.flag(a["play"])

    def topics_of(cfg):
        """The bag topics the estimator with config `cfg` subscribes to"""
        text = open(cfg).read()
        n = int(re.search(r"^num_of_cam:\s*(\d+)", text, re.M).group(1))
        return [re.search(r'^%s:\s*"(.*)"' % key, text, re.M).group(1)
                for key in ["image0_topic", "image1_topic"][:n] + ["imu_topic"]]

    def estimator(node_name, cfg, what):
        return Node(package="let_vins", executable="let_vins_node", name=node_name, arguments=[cfg],
                    parameters=[{"use_sim_time": play, "imu_reliable": vio_run.flag(a["imu_reliable"]),
                                 "image_reliable": vio_run.flag(a["image_reliable"])}],
                    output="screen", emulate_tty=True, on_exit=Shutdown(reason="let_vins (%s) has ended" % what))

    def start(context):
        """let_vins (and the mono one) and the nodes around them, once realsense_to_vins.py has written the configs"""
        nodes = [estimator("let_vins_estimator", config, camera)]
        topics = topics_of(config)
        cams = {"stereo": ["left_cam", "right_cam"], "infra1": ["left_cam"], "color": ["color_cam"]}[camera]
        if let_images:
            # let_vins reads /let_net/<camera topic> (the maps, bgr8); let_image_node makes them from the camera topics.
            # The tracks are drawn on the maps; show_cnn true: let_image_node's maps under them too
            text = open(config).read()
            node, cam_topics, wait_also, view = vio_run.let_images(
                a_let, topics[:-1], int(re.search(r"^image_width:\s*(\d+)", text, re.M).group(1)),
                int(re.search(r"^image_height:\s*(\d+)", text, re.M).group(1)), prefix, camera, drawn_on="_let_net",
                show=show_cnn)
            return [node] + nodes + vio_run.around(a, label_main, prefix, a["rate"] or "0.5", e["pose"], e["image"],
                                                   config, cam_topics + topics[-1:], wait_also=wait_also, **view)
        second = None
        if with_mono:
            nodes.append(estimator("let_vins_mono", config_mono, "mono"))
            # its topics are under its node name; time_offset: its config, for its td
            second = {"label": label_mono, "prefix": prefix_mono, "pose": "/let_vins_mono/odometry",
                      "time_offset": config_mono, "bag_topics": topics_of(config_mono)}
        # time_offset: the config, for its td. VINS-Fusion stamps a pose with its image's time; the state is at that + td
        # the live window (and _view.mp4) shows LET-NET2's output under the tracking image (show_cnn), each camera
        # labelled: left_cam | right_cam over left_cam_let_net | right_cam_let_net (mono: the one camera). The images
        # are the stereo run's; the mono run's track is the plot's second (blue) one
        # draw_on let: the tracks on LET-NET2's maps, labelled <cam>_let_net (show_cnn: the maps alone under them)
        feature = e["feature"] if let and show_cnn else ""
        return nodes + vio_run.around(a, label_main, prefix, a["rate"] or "0.5", e["pose"], e["image"], config,
                                      topics, feature,
                                      ",".join(c + ("_let_net" if draw_on == "let" else "") for c in cams),
                                      ",".join(c + "_let_net" for c in cams) if feature else "", second)

    source = ["--live"] if vio_run.flag(a["live"]) else ["--bag", a["bag"]]

    def writer(camera_setup, cfg, sets, then):
        return vio_run.config_writer(
            "realsense_to_vins.py", source + ["--camera", camera_setup, "--settings", a["settings"], "--out", cfg,
                                              "--camchain=" + a["camchain"]]
            + (["--image-topic-prefix", vio_run.LET_PREFIX] if let_images else [])
            + [x for kv in sets.items() for x in ("--set", "%s=%s" % kv)], then)

    if with_mono:  # the stereo config, then the mono one (infra1), then the nodes
        return writer(camera, config, sets_for(prefix),
                                          lambda context: writer("infra1", config_mono, sets_for(prefix_mono), start))
    return writer(camera, config, sets_for(prefix), start)


def generate_launch_description():
    return LaunchDescription(vio_run.declare(ARGS) + [OpaqueFunction(function=setup)])
