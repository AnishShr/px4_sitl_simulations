"""What supervins_realsense.launch.py, openvins_realsense.launch.py and letvins_realsense.launch.py share (not a launch file): the launch args of a
RealSense-style run (a bag, or live from the simulation), the camera setup and results prefix they name, the config
writers, and the nodes around the estimator: the pose recorder, the live plot and the bag player.
A launch starts the config writer, and once that has written the config, the estimator and the nodes around it.
(The writer is a process of its own: live, it waits for the simulation's topics.)"""
import os
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VIDEO_DEFAULT = "<results_prefix>_view.mp4"
CLOCK_HZ = 100  # /clock rate of the bag player, as rosbag play's in ROS 1
LIVE_RESULTS = "/root/data/live/results"  # live runs' results without a results_prefix
# Each estimator's launch file, name in the logs, pose topic (the IMU's pose) and tracking image
ESTIMATORS = {
    "openvins": {"launch": "openvins_realsense.launch.py", "label": "OpenVINS", "pose": "/ov_msckf/poseimu",
                 "image": "/ov_msckf/trackhist"},
    "supervins": {"launch": "supervins_realsense.launch.py", "label": "SuperVINS",
                  "pose": "/supervins_estimator/odometry", "image": "/supervins_estimator/image_track"},
    # LET-NET2 + VINS-Fusion (let_vins). The label is also the recorder's file and node name: no "-"
    "letvins": {"launch": "letvins_realsense.launch.py", "label": "LetVINS",
                "pose": "/let_vins_estimator/odometry", "image": "/let_vins_estimator/image_track",
                "feature": "/let_vins_estimator/let_feature"},  # LET-NET2's output, under the tracking image
}

# (name, default, description); default None: required. The estimator's own args come after these in its launch file
ARGS = [
    ("bag", "", "the bag's folder, e.g. /root/data/sim/orchard_2026-11-26-14-32-51: the cameras come from it and it is "
                "played (play). Empty with live"),
    ("live", "false", "true: the running simulation's camera and IMU topics (live_config): the cameras from their "
                      "camera_info and /tf_static (waiting for them), the setup from live_config's cameras; no bag, "
                      "nothing played"),
    ("live_config", os.path.join(get_package_share_directory("vio_bringup"), "config", "live_sim.yaml"),
     "live: the simulation's topics: the ROS domain, the cameras (infra1 + infra2: stereo), the IMU, /tf_static"),
    ("stereo", "", "true: the two infrared cameras (infra1 + infra2) + IMU; false: one camera + IMU, infra1 unless "
                   "color:=true. Empty: as color says (both empty: colour + IMU). live: live_config's cameras (checked "
                   "against this)"),
    ("color", "", "true: colour camera + IMU, false: infra1 + IMU. Empty: infra1 with stereo:=false, colour with "
                  "stereo empty. Not with stereo:=true. live: live_config's cameras (checked against this)"),
    ("camchain", "", "Kalibr camchain-imucam file of infra1 + IMU: its T_cam_imu replaces the driver's design value and "
                     "its timeshift replaces td. Empty: the bag's /tf_static and the td arg"),
    ("rate", "", "play rate of the bag. Empty: the estimator's default (below)"),
    ("bag_start", "0", "seconds into the bag to start at"),
    ("bag_duration", "", "seconds of the bag to play. Empty: to the end"),
    ("play", "true", "false: the bag isn't played and only gives the cameras; the topics come from elsewhere. "
                     "Ignored with live"),
    ("results_prefix", "", "results are <results_prefix>_*, or with a prefix ending in / the files in that folder "
                           "(<results_prefix>openvins.txt, gt.txt, view.mp4 ...). Empty: results/ next to the bag "
                           "(below), or with live the folder " + LIVE_RESULTS + "/live_<date>_<time>_<setup>/"),
    ("config_dir", "", "the folder for the estimator's config, written at the start. Empty: with the results "
                       "(<results_prefix>_*, or in its folder)"),
    ("gt", "", "ground truth, the IMU's pose on the bag's clock: a TUM file (sim_bag_to_gt's gt_imu.txt) or a pose topic "
               "(an Odometry, e.g. the sim's /ground_truth/odom, is turned into the IMU's pose through /tf_static). "
               "Empty: none. With it the live plot shows the drift and the recorder logs the ATE at the end"),
    ("gt_start", "", "seconds into the bag (as bag_start) where the ground truth starts: the estimator runs from "
                     "bag_start (initialisation, bias convergence on the excitation) but the live plot, _gt.txt and "
                     "the ATE start here, each run put on the ground truth at its first pose after it (the same "
                     "start pose; summary: anchored_*). Needs gt from a file. Empty: all of the ground truth"),
    ("align_yaw_only", "false", "live plot. false: the first pose is put on the ground truth's; true: turned about z only"),
    ("record", "true", "the pose recorder (<results_prefix>_<estimator>.txt, _gt.txt). false: none"),
    ("live_plot", "true", "OpenCV window: tracking image + top view"),
    ("view", "top", "top, or 3d"),
    ("video", VIDEO_DEFAULT, "the live window as a video (default: <results_prefix>_view.mp4, or view.mp4 in a "
                             "results folder). Empty: none"),
]


def declare(args):
    return [DeclareLaunchArgument(name, description=text) if default is None else
            DeclareLaunchArgument(name, default_value=default, description=text) for name, default, text in args]


def values(context, args):
    """{name: value} of the launch args, as strings"""
    return {name: LaunchConfiguration(name).perform(context).strip() for name, _, _ in args}


def flag(value):
    return str(value).lower() in ("1", "true")


def camera(a):
    """color, infra1 or stereo (stereo+color isn't a setup, the config writers stop with the reason): from the stereo
    and color args, or live from live_config's cameras (stereo:=true or a color arg must then say the same)"""
    for name in ("stereo", "color"):
        if str(a[name]).lower() not in ("", "true", "false", "1", "0"):
            raise RuntimeError("%s:=%s: use true, false or leave it out" % (name, a[name]))
    stereo = flag(a["stereo"])
    # color empty: colour only when neither is given (the colour camera + IMU setup, as before); stereo:=false or
    # stereo:=true alone: the infrared camera(s)
    color = flag(a["color"]) if a["color"] else not a["stereo"]
    setup = {(False, True): "color", (False, False): "infra1", (True, False): "stereo", (True, True): "stereo+color"}[
        (stereo, color)]
    if not flag(a["live"]):
        return setup
    live = live_setup(a["live_config"])
    if (a["stereo"] or a["color"]) and setup != live:
        raise RuntimeError("live: the cameras are %s's: %s, but stereo:=%s color:=%s say %s. Change its cameras, or "
                           "leave out stereo and color" % (a["live_config"], live, a["stereo"], a["color"], setup))
    return live


def scripts():
    """Puts this package's scripts (installed) on the import path, for what the launch shares with them"""
    path = os.path.join(get_package_prefix("vio_bringup"), "lib", "vio_bringup")
    if path not in sys.path:
        sys.path.insert(0, path)


def live_setup(path):
    """The camera setup (realsense_to_vins.py's CAMERAS) of the live YAML `path` (config/live_sim.yaml), from its
    cameras. Stops if a key is missing, its domain isn't the DDS domain this launch runs on (the estimators wouldn't
    hear the simulation), or it names other topics than the config writers and estimators read.
    YAML: domain_id (int), localhost_only (bool), cameras (list of {image, camera_info}: one for mono, two for
    stereo), imu, tf_static"""
    scripts()
    import yaml
    import realsense_to_vins as rs
    try:
        with open(path) as f:
            cfg = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as e:
        raise RuntimeError("live_config %s: %s" % (path, e))
    keys = ("domain_id", "localhost_only", "cameras", "imu", "tf_static")
    if not isinstance(cfg, dict) or any(k not in cfg for k in keys):
        raise RuntimeError("%s: needs %s" % (path, ", ".join(keys)))
    if not isinstance(cfg["cameras"], list) or not cfg["cameras"] or any(
            not isinstance(c, dict) or "image" not in c or "camera_info" not in c for c in cfg["cameras"]):
        raise RuntimeError("%s: cameras is a list of {image, camera_info}" % path)
    here = (int(os.environ.get("ROS_DOMAIN_ID", "0") or 0), os.environ.get("ROS_LOCALHOST_ONLY", "0") == "1")
    if (int(cfg["domain_id"]), bool(cfg["localhost_only"])) != here:
        raise RuntimeError("%s: domain %s, localhost only %s, but this launch runs on ROS_DOMAIN_ID %d, localhost "
                           "only %s: the estimators wouldn't hear the simulation. Start the container with "
                           "VIO_DOMAIN_ID=%s and launch from a shell without exports"
                           % (path, cfg["domain_id"], cfg["localhost_only"], here[0], here[1], cfg["domain_id"]))
    stream_of = {topic: s for s, topic in rs.IMAGE_TOPICS.items()}
    streams = []
    for cam in cfg["cameras"]:
        s = stream_of.get(cam["image"])
        if s is None or cam["camera_info"] != "/camera/%s/camera_info" % s:
            raise RuntimeError("%s: a camera %s with %s; the estimators read one of %s, with its "
                               "/camera/<stream>/camera_info" % (path, cam["image"], cam["camera_info"],
                                                                 ", ".join(rs.IMAGE_TOPICS.values())))
        streams.append(s)
    if cfg["imu"] != rs.IMU_TOPIC or cfg["tf_static"] != "/tf_static":
        raise RuntimeError("%s: imu %s, tf_static %s; the estimators read %s and /tf_static"
                           % (path, cfg["imu"], cfg["tf_static"], rs.IMU_TOPIC))
    for setup, setup_streams in rs.CAMERAS.items():
        if setup_streams == streams:
            return setup
    raise RuntimeError("%s: cameras %s; the estimators take infra1 + infra2 (stereo), infra1, or color"
                       % (path, " + ".join(streams)))


def results_prefix(a, name):
    """a["results_prefix"]; else <the bag's parent>/results/<bag name>_<name>, or live the folder
    LIVE_RESULTS/live_<date>_<time>_<name>/ (one per run, all its files in it). See result()"""
    if a["results_prefix"]:
        return a["results_prefix"]
    if flag(a["live"]):
        return os.path.join(LIVE_RESULTS, time.strftime("live_%Y%m%d_%H%M%S_") + name) + "/"
    bag = a["bag"].rstrip("/")
    return os.path.join(os.path.dirname(bag), "results", os.path.basename(bag) + "_" + name)


def result(prefix, name):
    """A run's file or folder `name` (e.g. timing.txt): <prefix>_<name>, or in the folder `prefix` (ending in /)
    <prefix><name>"""
    return prefix + name if prefix.endswith("/") else prefix + "_" + name


def config_prefix(a, prefix):
    """Where the estimator's config goes: `prefix` (see result()), or with config_dir <config_dir>/<prefix's name>
    (a folder prefix: the folder <config_dir>/<its name>/)"""
    if not a["config_dir"]:
        return prefix
    folder = prefix.endswith("/")
    return os.path.join(a["config_dir"], os.path.basename(prefix.rstrip("/"))) + ("/" if folder else "")


def check(a):
    """Stops on args that don't go together. With live, play is set false: there is nothing to play"""
    if flag(a["live"]):
        if a["bag"]:
            raise RuntimeError("live:=true takes the cameras from the live topics, so no bag. For a bag's cameras with "
                               "live topics: bag:=... play:=false")
        a["play"] = "false"
    elif not a["bag"]:
        raise RuntimeError("bag:=<the bag's folder>, or live:=true for the running simulation's camera (live_config)")
    if a["gt"] and not os.path.isfile(a["gt"]) and (not a["gt"].startswith("/") or a["gt"].endswith((".txt", ".tum", ".csv"))):
        raise RuntimeError("gt %s: neither a file here nor a topic (in the container, files are under /root/data)" % a["gt"])
    if a["gt_start"]:
        if not a["gt"] or not os.path.isfile(a["gt"]):
            raise RuntimeError("gt_start:=%s needs gt:=<a TUM file>" % a["gt_start"])
        try:
            if float(a["gt_start"]) < float(a["bag_start"] or 0):
                raise RuntimeError("gt_start %s is before bag_start %s" % (a["gt_start"], a["bag_start"]))
        except ValueError:
            raise RuntimeError("gt_start %s: seconds into the bag" % a["gt_start"])
    if a["view"] not in ("top", "3d"):
        raise RuntimeError("view %s: use top or 3d" % a["view"])


def config_writer(script, args, start):
    """[the config writer `script` of this package as a process (its logs go to the screen), and a handler that once it
    has ended adds start(context)'s actions (the estimator and the nodes around it) if it wrote the config, or else
    shuts the launch down]"""
    path = os.path.join(get_package_prefix("vio_bringup"), "lib", "vio_bringup", script)
    writer = ExecuteProcess(cmd=[sys.executable, path] + [str(x) for x in args], name=os.path.splitext(script)[0],
                            output="screen")

    def on_exit(event, context):
        if context.is_shutdown:  # e.g. Ctrl-C while it waited for the live topics
            return None
        if event.returncode:
            return [Shutdown(reason="%s stopped, see its message above" % script)]
        return start(context)
    return [writer, RegisterEventHandler(OnProcessExit(target_action=writer, on_exit=on_exit))]


# images:=let (LET-VINS, OpenVINS, SuperVINS): let_vins' let_image_node runs LET-NET2 on each camera topic and publishes
# the map as LET_PREFIX + that topic (same header; bgr8, the 3-channel map, by default), and the maps side by side as
# LET_FEATURE (bgr8, for the plot). The estimator gets only these: OpenVINS and SuperVINS read them as grey (cv_bridge's
# BGR2GRAY, all they take), LET-VINS tracks on the 3 channels
LET_PREFIX = "/let_net"
LET_FEATURE = "/let_image_node/feature"
LET_MODEL = os.path.join(os.environ.get("WS", "/root/vio_humble_ws"), "src", "LET-NET2", "weight", "letnet2_desc.onnx")
LET_ARGS = [
    ("images", "camera", "camera: the estimator on the camera images; let: on LET-NET2's maps of them only "
                         "(let_image_node, /let_net/<camera topic>, let_output)"),
    ("let_model", LET_MODEL, "LET-NET2's ONNX model (export_letnet2_onnx.py)"),
    ("let_device", "cuda", "cuda or cpu, ONNX Runtime's execution provider for LET-NET2"),
    ("let_threads", "0", "ONNX Runtime CPU threads for LET-NET2; 0: its default"),
    ("let_output", "bgr", "images let: what let_image_node publishes: bgr (the 3-channel map; read as grey by the "
                          "estimators that take one channel), or one channel: gray (BGR2GRAY), mean, c0, c1, c2"),
    ("show_cnn", "false", "images let: true: the live window (and _view.mp4) also shows LET-NET2's 3-channel maps "
                          "under the estimator's tracking image (which is drawn on the images it gets); default: only "
                          "the tracking image"),
]


def check_let(a, needs_model):
    """The LET_ARGS values; needs_model: LET-NET2 runs (images let, or a front end of its own)"""
    if a["images"] not in ("camera", "let"):
        raise RuntimeError("images %s: use camera or let" % a["images"])
    if a["images"] == "let" and a["let_output"] not in ("bgr", "gray", "mean", "c0", "c1", "c2"):
        raise RuntimeError("let_output %s: use bgr, gray, mean, c0, c1 or c2" % a["let_output"])
    if needs_model or a["images"] == "let":
        if not os.path.isfile(a["let_model"]):
            raise RuntimeError("let_model %s not found (export it with export_letnet2_onnx.py)" % a["let_model"])
        if a["let_device"] not in ("cuda", "cpu"):
            raise RuntimeError("let_device %s: use cuda or cpu" % a["let_device"])


def let_images(a, topics, width, height, prefix, camera, drawn_on="", show=None):
    """images let, once the estimator's config names LET_PREFIX + <camera topic> for each camera (`topics`):
    (let_image_node, the camera topics it reads, wait_also for around(), the live plot's view for around()).
    drawn_on: the estimator's tracking image labels' suffix for the image it draws on (default: the grey map,
    _let_net_gray; LET-VINS: _let_net, the 3-channel map); show: the maps under it (default: show_cnn)"""
    play = flag(a["play"])
    cam_topics = [t[len(LET_PREFIX):] if t.startswith(LET_PREFIX + "/") else t for t in topics]
    node = Node(package="let_vins", executable="let_image_node", name="let_image_node",
                parameters=[{"use_sim_time": play, "model": os.path.abspath(a["let_model"]), "device": a["let_device"],
                             "threads": int(a["let_threads"]), "input_topics": cam_topics, "output_prefix": LET_PREFIX,
                             "output": a["let_output"], "warmup_width": int(width), "warmup_height": int(height),
                             "timing_path": result(prefix, "let_timing.txt") if flag(a["timing"]) else ""}],
                output="screen", emulate_tty=True, on_exit=Shutdown(reason="let_image_node has ended"))
    cams = ["left_cam", "right_cam"] if camera == "stereo" else [{"infra1": "left_cam", "color": "color_cam"}[camera]]
    drawn = drawn_on or "_let_net_" + ("gray" if a["let_output"] == "bgr" else a["let_output"])
    view = {"image_labels": ",".join(c + drawn for c in cams)}
    if flag(a["show_cnn"]) if show is None else show:
        view.update({"feature_topic": LET_FEATURE, "feature_labels": ",".join(c + "_let_net" for c in cams)})
    # the player starts once the estimator is on let_image_node's output too
    return node, cam_topics, {t: 1 for t in topics}, view


def around(a, label, prefix, rate, pose_topic, image_topic, time_offset, bag_topics, feature_topic="",
           image_labels="", feature_labels="", second=None, wait_also=None):
    """The nodes around an estimator: the pose recorder (<prefix>_<label>.txt, _gt.txt, the ATE at the end; a folder
    prefix: <label>.txt, gt.txt in it), the live plot (its video <prefix>_view.mp4, or view.mp4 in it, by default;
    feature_topic: a second image under the tracking image;
    image_labels, feature_labels: comma-separated camera names written on them) and, with play, the bag player. The
    player starts once the estimator has subscribed to `bag_topics` (the bag's topics it uses; only those are played)
    and the recorder and the live plot to `pose_topic`; when the bag has been played and the estimators have worked
    through their queued frames (no pose for a few s), the launch shuts down.
    second: a second estimator on the same bag, {"label", "prefix", "pose", "time_offset", "bag_topics"}: its own
    recorder (its prefix), its track in the same live plot (blue), and the player waits for its subscriptions too.
    wait_also: {topic: subscribers} not in the bag that the player waits for too (e.g. the estimator on
    let_image_node's output, while let_image_node is on the bag's images)."""
    play, name = flag(a["play"]), label.lower()
    record, plot = flag(a["record"]), flag(a["live_plot"])
    video = (result(prefix, "view.mp4") if a["video"] == VIDEO_DEFAULT else a["video"]) if plot else ""
    prefixes = [prefix] + ([second["prefix"]] if second else [])
    for path in (prefixes if record else []) + ([video] if video else []):
        # with config_dir no one else makes them. A folder prefix (ending in /) is itself the folder
        os.makedirs(path if path.endswith("/") else os.path.dirname(os.path.abspath(path)), exist_ok=True)
    listeners, nodes = {}, []  # {pose topic: its recorder + live plot}
    gt_start = 0.0  # the ground truth's start on the bag's clock (gt_start: seconds into the bag)
    if a["gt_start"] and a["bag"]:
        scripts()
        import bag_tools
        gt_start = bag_tools.start_time(a["bag"]) + float(a["gt_start"])
        print("[vio_run] ground truth from %s s into the bag (t %.3f); the estimator runs from bag_start %s s"
              % (a["gt_start"], gt_start, a["bag_start"] or "0"))
    estimators = [(label, prefix, pose_topic, time_offset)]
    if second:
        estimators.append((second["label"], second["prefix"], second["pose"], second["time_offset"]))
    if record:
        for e_label, e_prefix, e_pose, e_offset in estimators:
            listeners[e_pose] = listeners.get(e_pose, 0) + 1
            nodes.append(Node(package="vio_bringup", executable="record_poses.py",
                              name=e_label.lower() + "_record_poses", output="screen",
                              parameters=[{"use_sim_time": play, "prefix": e_prefix, "label": e_label,
                                           "odom_topic": e_pose, "gt": a["gt"], "time_offset": e_offset,
                                           "gt_start_time": gt_start,
                                           "align_yaw_only": flag(a["align_yaw_only"])}]))
    if plot:
        for _, _, e_pose, _ in estimators:
            listeners[e_pose] = listeners.get(e_pose, 0) + 1
        params = {"use_sim_time": play, "label": label, "odom_topic": pose_topic,
                  "image_topic": image_topic, "feature_topic": feature_topic,
                  "image_labels": image_labels, "feature_labels": feature_labels, "gt": a["gt"],
                  "time_offset": time_offset, "align_yaw_only": flag(a["align_yaw_only"]), "gt_start_time": gt_start,
                  "view": a["view"], "video": video}
        if second:
            params.update({"odom_topic2": second["pose"], "label2": second["label"],
                           "time_offset2": second["time_offset"]})
        nodes.append(Node(package="vio_bringup", executable="live_plot.py", name=name + "_live_plot", output="screen",
                          parameters=[params]))
    if play:
        # each bag topic as many subscribers as estimators read it (two estimators: e.g. infra1 and the IMU twice)
        wanted = {}
        for t in bag_topics + (second["bag_topics"] if second else []):
            wanted[t] = wanted.get(t, 0) + 1
        args = ["--bag", a["bag"], "--rate", rate, "--start", a["bag_start"], "--clock", str(CLOCK_HZ)]
        args += ["--duration", a["bag_duration"]] if a["bag_duration"] else []
        args += ["--wait"] + ["%s=%d" % kv for kv in list(wanted.items()) + list(listeners.items())
                              + list((wait_also or {}).items())]
        args += ["--topics"] + list(wanted)
        args += ["--drain"] + [e[2] for e in estimators]  # the launch ends once the estimators have caught up
        nodes.append(Node(package="vio_bringup", executable="play_when_subscribed.py", name=name + "_bag_player",
                          output="screen", arguments=args, on_exit=Shutdown(reason="the bag has been played")))
    return nodes
