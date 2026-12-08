#!/usr/bin/env python3
"""Write SuperVINS's config for a RealSense D435i ROS 2 bag from what the driver recorded in it, or for a live D435i
(--live) from what it publishes, so the calibration comes from the driver and not from numbers copied into a config.
Run by launch/supervins_realsense.launch.py before any node starts; it prints the config path and logs what it read
to stderr. (ROS 2 version of supervins_uzhfpv's realsense_to_vins.py: the bag is read with rosbag2_py, no conversion
to ROS 1; the output is the same.)

--camera picks the setup, all with the IMU /camera/imu:
  color    /camera/color/image_raw        + IMU
  infra1   /camera/infra1/image_rect_raw  + IMU
  stereo   /camera/infra1/image_rect_raw + /camera/infra2/image_rect_raw + IMU
From the bag, or with --live from the live topics (the simulation's, on this ROS domain: the first message of
each, /tf_static latched; it waits for them):
  /camera/<stream>/camera_info   image_width, image_height; <out>_cam0.yaml, _cam1.yaml (PINHOLE, factory intrinsics)
  the images                     the camera's frame (not camera_info's: infra2's names infra1's frame)
  /camera/imu                    the IMU's frame
  /tf_static                     body_T_cam0, body_T_cam1: the cameras in the IMU frame. The driver's factory values:
                                 good between the cameras, a design value for the IMU (refined online)
--camchain takes a Kalibr camchain-imucam file of infra1 + IMU: its T_cam_imu replaces the driver's design value and its
timeshift_cam_imu replaces td. It applies to all setups, as the cameras keep the factory values between them.
--set KEY=VALUE adds the launch args' values (min_dist is for 640 px wide images and is scaled to the camera's width);
everything else comes from the settings file (config/realsense_settings.yaml).

  realsense_to_vins.py --bag BAG_FOLDER|--live --camera color|infra1|stereo --settings S --out <prefix>_vins.yaml
                       [--camchain C] [--set KEY=VALUE ...]
"""
import argparse
import os
import re
import signal
import sys
import time

import numpy as np
import yaml

import bag_tools


def matrix_rows(T, indent):
    """An OpenCV matrix's data rows (as supervins_uzhfpv's kalibr_to_vins.py)"""
    rows = [", ".join("%.12f" % v for v in r) for r in T]
    return ("\n" + " " * indent).join(r + "," for r in rows[:-1]) + "\n" + " " * indent + rows[-1]


def camera_model(cam, name):
    """camodocal camera file for Kalibr's pinhole camera with equidistant or radtan distortion (as kalibr_to_vins.py)"""
    if cam["camera_model"] != "pinhole":
        fail("camera_model %s not supported (pinhole only)", cam["camera_model"])
    fx, fy, cx, cy = cam["intrinsics"]
    d = cam["distortion_coeffs"]
    w, h = cam["resolution"]
    head = "%YAML:1.0\n---\n# Written by realsense_to_vins.py, overwritten each run.\n"
    if cam["distortion_model"] == "equidistant":  # Kalibr's k1..k4 are camodocal's k2..k5
        return head + ("model_type: KANNALA_BRANDT\ncamera_name: %s\nimage_width: %d\nimage_height: %d\n"
                       "projection_parameters:\n   k2: %r\n   k3: %r\n   k4: %r\n   k5: %r\n"
                       "   mu: %r\n   mv: %r\n   u0: %r\n   v0: %r\n" % (name, w, h, *d, fx, fy, cx, cy))
    if cam["distortion_model"] == "radtan":
        return head + ("model_type: PINHOLE\ncamera_name: %s\nimage_width: %d\nimage_height: %d\n"
                       "distortion_parameters:\n   k1: %r\n   k2: %r\n   p1: %r\n   p2: %r\n"
                       "projection_parameters:\n   fx: %r\n   fy: %r\n   cx: %r\n   cy: %r\n"
                       % (name, w, h, *d, fx, fy, cx, cy))
    fail("distortion_model %s not supported (equidistant, radtan)", cam["distortion_model"])

CAMERAS = {"color": ["color"], "infra1": ["infra1"], "stereo": ["infra1", "infra2"]}
IMAGE_TOPICS = {"color": "/camera/color/image_raw", "infra1": "/camera/infra1/image_rect_raw",
                "infra2": "/camera/infra2/image_rect_raw"}
IMU_TOPIC = "/camera/imu"
# infra1 is the depth sensor's left camera, so these are one pose; a bag has the frames of the streams it recorded
INFRA1_FRAMES = ("camera_infra1_optical_frame", "camera_depth_optical_frame")


NAME = "realsense_to_vins"  # prefix of the logs and errors; openvins_config.py, which imports this, sets its own


def log(msg, *args):
    sys.stderr.write(NAME + ": " + (msg % args if args else msg) + "\n")


def fail(msg, *args):
    sys.exit(NAME + ": " + (msg % args if args else msg))


def tf_matrix(tf):
    """4x4 matrix of a geometry_msgs/Transform"""
    q, t = tf.rotation, tf.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def read_bag(path, streams):
    """({stream: CameraInfo}, {stream: its images' frame_id}, the IMU's frame_id,
    {child frame: (parent frame, T_parent_child)} of /tf_static), from a ROS 2 bag"""
    info_topics = ["/camera/%s/camera_info" % s for s in streams]
    needed = [IMAGE_TOPICS[s] for s in streams] + info_topics + [IMU_TOPIC, "/tf_static"]
    try:
        recorded = bag_tools.topic_types(path)
    except FileNotFoundError as e:
        fail("%s (bag launch arg: the bag's folder)", e)
    missing = [t for t in needed if t not in recorded]
    if missing:
        fail("%s has no %s: not recorded. Infrared bags: see the README, RealSense section", path, ", ".join(missing))
    msgs = bag_tools.first_messages(path, [t for t in needed if t != "/tf_static"])
    # /tf_static from the whole bag: the recorder gets each latched publisher's message when it finds that publisher,
    # e.g. the sim's camera TF 0.29 s after the first image (orchard_2026-11-26-14-02-53)
    msgs["/tf_static"] = bag_tools.all_messages(path, "/tf_static")
    infos = {s: msgs[t][0] for s, t in zip(streams, info_topics)}
    # The camera's pose comes from its images' frame: realsense-ros 4.59 stamps infra2's camera_info with infra1's
    # optical frame (its P holds the baseline instead), which would put the stereo pair at one spot
    frames = {s: msgs[IMAGE_TOPICS[s]][0].header.frame_id for s in streams}
    tree = {t.child_frame_id: (t.header.frame_id, tf_matrix(t.transform)) for m in msgs["/tf_static"]
            for t in m.transforms}
    log("%s: %d /tf_static message(s) in the bag", os.path.basename(path.rstrip("/")), len(msgs["/tf_static"]))
    return infos, frames, msgs[IMU_TOPIC][0].header.frame_id, tree


def read_live(streams):
    """read_bag's results from the live topics on this ROS domain (the simulation's, on the vio_humble
    container's domain): the first camera_info and image of each stream, the first IMU message and /tf_static
    (latched). Waits until it has them and the transforms link each camera to the IMU, logging every 5 s what it still
    waits for"""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image, Imu
    from tf2_msgs.msg import TFMessage

    info_topics = ["/camera/%s/camera_info" % s for s in streams]
    types = {t: CameraInfo for t in info_topics}
    types.update({IMAGE_TOPICS[s]: Image for s in streams})
    types[IMU_TOPIC] = Imu
    first, tree = {}, {}  # {topic: its first message}; read_bag's tree, from all /tf_static messages

    def on_tf(msg):
        for t in msg.transforms:
            tree[t.child_frame_id] = (t.header.frame_id, tf_matrix(t.transform))

    def missing():
        """What it still waits for"""
        left = [t for t in types if t not in first] + ([] if tree else ["/tf_static"])
        if left:
            return left
        imu_frame = first[IMU_TOPIC].header.frame_id
        imu_root = frame_pose(imu_frame, tree)[0]
        return ["/tf_static linking %s to %s" % (f, imu_frame) for f in
                (first[IMAGE_TOPICS[s]].header.frame_id for s in streams) if frame_pose(f, tree)[0] != imu_root]

    rclpy.init()
    node = rclpy.create_node(NAME + "_live")
    # Best effort hears reliable and best-effort publishers alike; one message of each is all this needs
    best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    subs = [node.create_subscription(cls, topic, lambda msg, topic=topic: first.setdefault(topic, msg), best_effort)
            for topic, cls in types.items()]
    subs.append(node.create_subscription(TFMessage, "/tf_static", on_tf, QoSProfile(
        depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    log("live: waiting for %s and /tf_static (ROS_DOMAIN_ID %s)", ", ".join(types),
        os.environ.get("ROS_DOMAIN_ID", "0"))
    t0 = t_log = time.monotonic()
    try:
        while missing():
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() - t_log >= 5.0:
                t_log = time.monotonic()
                log("live: %.0f s, still waiting for %s. Is the simulation running, with its camera, on this ROS domain?",
                    t_log - t0, ", ".join(missing()))
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C comes twice (the terminal's, then the launch's): a second one would cut the cleanup below short
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        fail("live: stopped while waiting for %s", ", ".join(missing()))
    finally:
        subs.clear()
        node.destroy_node()
        rclpy.try_shutdown()
    log("live: all there after %.1f s; %d static transforms", time.monotonic() - t0, len(tree))
    infos = {s: first[t] for s, t in zip(streams, info_topics)}
    frames = {s: first[IMAGE_TOPICS[s]].header.frame_id for s in streams}  # as read_bag: the images', not camera_info's
    return infos, frames, first[IMU_TOPIC].header.frame_id, tree


def frame_pose(frame, tree):
    """(root frame, T_root_frame) up the static transforms from `frame`"""
    T = np.eye(4)
    while frame in tree:
        frame, T_parent = tree[frame]
        T = T_parent @ T
    return frame, T


def kalibr_imu(path, tree, T_root_imu):
    """(T_root_imu, td) from a Kalibr camchain-imucam file of infra1 + IMU; logs how far it is from the bag's value"""
    chain = yaml.safe_load(open(path))
    cam = next((c for c in chain.values() if c.get("rostopic") == IMAGE_TOPICS["infra1"] and "T_cam_imu" in c), None)
    if cam is None:
        fail("%s has no %s camera with a T_cam_imu", path, IMAGE_TOPICS["infra1"])
    frame = next((f for f in INFRA1_FRAMES if f in tree), None)
    if frame is None:
        fail("/tf_static has none of %s", ", ".join(INFRA1_FRAMES))
    T = frame_pose(frame, tree)[1] @ np.array(cam["T_cam_imu"], dtype=float)  # p_cam = T_cam_imu * p_imu
    change = np.linalg.inv(T_root_imu) @ T
    log("%s: T_cam_imu is %.2f deg and %.1f mm from the driver's value, td %+.4f s", os.path.basename(path),
        np.degrees(np.arccos(np.clip((np.trace(change[:3, :3]) - 1) / 2, -1, 1))), 1000 * np.linalg.norm(change[:3, 3]),
        cam["timeshift_cam_imu"])
    return T, float(cam["timeshift_cam_imu"])


def kalibr_camera(info):
    """camera_info in the form of a Kalibr camera, for kalibr_to_vins.camera_model"""
    D = list(info.d) + [0.0] * 5
    if info.distortion_model != "plumb_bob" or D[4]:
        fail("distortion %s %s not supported (plumb_bob without k3: pinhole radtan)", info.distortion_model,
             list(info.d))
    K = info.k
    return {"camera_model": "pinhole", "distortion_model": "radtan", "intrinsics": [K[0], K[4], K[2], K[5]],
            "distortion_coeffs": D[:4], "resolution": [info.width, info.height]}


def camera_setup(bag, camera, camchain):
    """The cameras of the setup `camera` (a CAMERAS key) in `bag`, or with bag "" in the live topics (read_live):
    (streams, cameras, extrinsics, td).
    cameras: each stream's camera_info as a Kalibr camera (kalibr_camera); extrinsics: each stream's T_imu_cam
    (p_imu = T * p_cam) from /tf_static, with the IMU's pose from `camchain` (Kalibr camchain-imucam of infra1 + IMU)
    if it isn't empty; td: the camchain's timeshift_cam_imu, None without one. Logs each camera, and stops if the
    cameras differ in size or /tf_static and camera_info disagree on the stereo baseline. openvins_config.py
    uses this too."""
    streams = CAMERAS[camera]
    infos, frames, imu_frame, tree = read_bag(bag, streams) if bag else read_live(streams)
    source = os.path.basename(bag.rstrip("/")) if bag else "live"
    imu_root, T_root_imu = frame_pose(imu_frame, tree)
    td = None
    if camchain:
        T_root_imu, td = kalibr_imu(camchain, tree, T_root_imu)
    extrinsics = []
    for s in streams:
        root, T_root_cam = frame_pose(frames[s], tree)
        if root != imu_root:
            fail("/tf_static of %s doesn't link %s to %s", bag or "the live topics", frames[s], imu_frame)
        extrinsics.append(np.linalg.inv(T_root_imu) @ T_root_cam)
    cameras = [kalibr_camera(infos[s]) for s in streams]
    if cameras[-1]["resolution"] != cameras[0]["resolution"]:
        fail("the two cameras differ in size: %s", [c["resolution"] for c in cameras])

    for s, cam, T in zip(streams, cameras, extrinsics):
        log("%s %s (%s): %dx%d, fx %.2f fy %.2f cx %.2f cy %.2f, distortion %s, camera at (%.4f, %.4f, %.4f) m in the "
            "IMU frame", source, s, IMAGE_TOPICS[s], *cam["resolution"], *cam["intrinsics"],
            cam["distortion_coeffs"], *T[:3, 3])
    if camera == "stereo":
        T_0_1 = np.linalg.inv(extrinsics[0]) @ extrinsics[1]
        P = infos["infra2"].p
        log("stereo: infra2 at (%.4f, %.4f, %.4f) m from infra1; baseline %.4f m in camera_info", *T_0_1[:3, 3],
            -P[3] / P[0])
        if abs(np.linalg.norm(T_0_1[:3, 3]) + P[3] / P[0]) > 1e-3:
            fail("/tf_static and camera_info disagree on the stereo baseline")
    return streams, cameras, extrinsics, td


def config_value(v):
    """A launch value as SuperVINS's config gets it: numbers as they are, anything else (paths) quoted"""
    try:
        float(v)
        return v
    except ValueError:
        return '"%s"' % v


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--bag", help="D435i-style bag (ROS 2: its folder)")
    src.add_argument("--live", action="store_true", help="the live topics instead (the simulation's): waits "
                                                         "for them")
    ap.add_argument("--camera", required=True, help="color, infra1 or stereo")
    ap.add_argument("--settings", required=True, help="the other SuperVINS parameters (config/realsense_settings.yaml)")
    ap.add_argument("--out", required=True, help="config to write, e.g. /root/data/sim/results/orchard_2026-11-26-14-32-51_stereo_vins.yaml")
    ap.add_argument("--camchain", default="", help="Kalibr camchain-imucam-*.yaml of infra1 + IMU; empty: /tf_static and td")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="a parameter from the launch args")
    ap.add_argument("--image-topic-prefix", default="", help="the estimator reads each camera from PREFIX + its topic "
                                                             "(e.g. /let_net: let_image_node's output); calibration "
                                                             "from the camera")
    a = ap.parse_args()
    if a.image_topic_prefix and not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", a.image_topic_prefix):
        fail("--image-topic-prefix %s: a topic namespace like /let_net", a.image_topic_prefix)

    if a.camera not in CAMERAS:
        fail("stereo:=true color:=true: the stereo pair is the two infrared cameras, so use one or the other"
             if "stereo" in a.camera else "camera %s: use %s" % (a.camera, ", ".join(CAMERAS)))
    if a.bag and not os.path.isfile(os.path.join(a.bag, "metadata.yaml")):
        fail("%s is not a ROS 2 bag folder (bag launch arg)", a.bag)
    for path in filter(None, (a.settings, a.camchain)):
        if not os.path.isfile(path):
            fail("%s not found (settings and camchain launch args)", path)

    streams, cameras, extrinsics, td = camera_setup(a.bag or "", a.camera, a.camchain)  # extrinsics: body_T_cam0, _cam1
    source = a.bag or time.strftime("the live topics, %Y-%m-%d %H:%M:%S")
    values = dict(item.partition("=")[::2] for item in a.set)
    if td is not None:
        values["td"] = td
    w, h = cameras[0]["resolution"]

    settings = re.sub(r"\A%YAML:1.0\n(---\n)?", "", open(a.settings).read())
    if "min_dist" in values:
        values["min_dist"] = max(1, int(round(float(values["min_dist"]) * w / 640.0)))

    out = os.path.abspath(a.out)
    # SuperVINS's own output (vio.csv, and extrinsic_parameter.csv: the refined body_T_cam0/1, rewritten while it runs)
    # goes to a folder per run, so runs into the same results folder don't overwrite each other's
    vins_out = os.path.splitext(out)[0] + "_out"
    os.makedirs(vins_out, exist_ok=True)
    calib = {"num_of_cam": len(streams), "imu_topic": '"%s"' % IMU_TOPIC, "image_width": w, "image_height": h,
             "output_path": '"%s"' % vins_out}
    for i, (s, camera) in enumerate(zip(streams, cameras)):
        cam_file = os.path.splitext(out)[0] + "_cam%d.yaml" % i  # VINS reads camN_calib relative to the config's folder
        with open(cam_file, "w") as f:
            f.write(camera_model(camera, "realsense_" + s))
        calib["image%d_topic" % i] = '"%s"' % (a.image_topic_prefix + IMAGE_TOPICS[s])
        calib["cam%d_calib" % i] = '"%s"' % os.path.basename(cam_file)

    for k in list(calib) + list(values) + ["body_T_cam0", "body_T_cam1"]:
        if re.search(r"^%s\s*:" % re.escape(k), settings, re.M):
            fail("%s sets %s, which comes from the camera (bag or live) or the launch args", a.settings, k)

    with open(out, "w") as f:
        f.write("%%YAML:1.0\n\n# Written by realsense_to_vins.py, overwritten each run. From %s:\n" % source)
        f.write("".join("%s: %s\n" % kv for kv in calib.items()))
        for i, T in enumerate(extrinsics):
            f.write("body_T_cam%d: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: [%s]\n"
                    % (i, matrix_rows(T, 10)))
        f.write("\n# From the launch args (min_dist scaled to %d px wide images):\n" % w)
        f.write("".join("%s: %s\n" % (k, config_value(v)) for k, v in values.items()))
        f.write("\n# From %s:\n" % a.settings)
        f.write(settings)

    log("%s", ", ".join("%s %s" % kv for kv in values.items()))
    log("wrote %s and its camera file(s)", out)
    sys.stdout.write(out)  # the param value


if __name__ == "__main__":
    main()
