#!/usr/bin/env python3
"""Write the OpenVINS config folder of one run: a copy of a template folder (estimator_config.yaml and the files it
names: kalibr_imu_chain.yaml, kalibr_imucam_chain.yaml, masks) with the launch args' values in estimator_config.yaml,
and for a RealSense the cameras, from its bag (ROS 2, the folder) or live. Run by launch/openvins_realsense.launch.py
before any node starts: it prints the written estimator_config.yaml's path and logs what it did to stderr. The folder
holds what the run used; it is overwritten by the next run into it. (ROS 2 version of supervins_uzhfpv's
openvins_config.py: only the bag reading, in realsense_to_vins.py, differs.)

  openvins_config.py --template DIR --out DIR [--set KEY=VALUE ...]
                     [--realsense-bag B|--realsense-live --camera color|infra1|stereo --camchain C --td T]

--template     e.g. config/openvins_realsense (no kalibr_imucam_chain.yaml), or one of OpenVINS's config folders
--set          replaces KEY's line in estimator_config.yaml; stops if it has no such line (a typo, or a key OpenVINS
               doesn't read from there)
--imu-set      the same in the IMU file estimator_config.yaml names (relative_config_imu, kalibr_imu_chain.yaml), for
               imu0's keys, e.g. accelerometer_noise_density=0.0056
--realsense-bag  writes kalibr_imucam_chain.yaml from the bag, as realsense_to_vins.py does for SuperVINS
               (camera_setup): camera_info (pinhole, radtan), T_imu_cam from /tf_static (the IMU's from --camchain, a
               Kalibr camchain-imucam of infra1 + IMU, if it isn't empty), timeshift_cam_imu from --td (the camchain's
               if given). --camera, --camchain and --td go with it.
--realsense-live  the same from the live topics (the simulation's, on this ROS domain); waits for them
--image-topic-prefix  with --realsense-bag/-live: OpenVINS reads each camera from PREFIX + its topic (e.g. /let_net:
               /let_net/camera/infra1/image_rect_raw, let_image_node's output) instead; the calibration is the camera's
"""
import argparse
import os
import re
import shutil
import sys
import time

import numpy as np
import yaml

CONFIG = "estimator_config.yaml"
IMUCAM = "kalibr_imucam_chain.yaml"
NAME = "openvins_config"


def log(msg, *args):
    sys.stderr.write(NAME + ": " + (msg % args if args else msg) + "\n")


def fail(msg, *args):
    sys.exit(NAME + ": " + (msg % args if args else msg))


NUMBER = r"[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?"


def yaml_value(value):
    """A launch arg's value as OpenVINS reads it: booleans and numbers as they are, other text quoted"""
    if value in ("True", "False"):  # Python's, from the launch file
        return value.lower()
    if value in ("true", "false") or value.startswith(('"', "[")) or re.fullmatch(NUMBER, value):
        return value
    return '"%s"' % value


def set_values(text, values, name=CONFIG, indented=False):
    """text with each KEY's line replaced by KEY: VALUE, after a comment line with the template's line. Not a comment
    after the value: OpenCV 4.2 keeps that in an unquoted value, and with a colon in it reads the value as a map"""
    for key, value in values:
        line = re.compile(r"^(%s)%s\s*:.*$" % (r"[ \t]*" if indented else "", re.escape(key)), re.M)
        found = line.findall(text)
        if len(found) != 1:
            fail("%s has %s line for %s: check the key", name, "no" if not found else "more than one", key)
        text = line.sub(lambda m: "%s# launch arg; the template's line was  %s\n%s%s: %s"
                        % (m.group(1), m.group(0).strip(), m.group(1), key, yaml_value(value)), text)
    return text


def check_opencv(path, values):
    """Read the set keys back from `path` with OpenCV, as OpenVINS does: stops if one isn't its value"""
    import cv2
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    for key, value in values:
        node, want = fs.getNode(key), yaml_value(value).strip('"')
        if node.isString():
            ok, got = node.string() == want, node.string()
        elif node.isInt() or node.isReal():
            ok, got = bool(re.fullmatch(NUMBER, want)) and float(want) == node.real(), node.real()
        else:
            ok, got = False, "a node of type %d" % node.type()
        if not ok:
            fail("OpenCV reads %s in %s as %r, not %s", key, path, got, want)
    fs.release()


def realsense_imucam(bag, camera, camchain, td, topic_prefix=""):
    """kalibr_imucam_chain.yaml's text for `camera` of a RealSense bag"""
    import realsense_to_vins as rs
    rs.NAME = NAME
    if camera not in rs.CAMERAS:
        fail("stereo:=true color:=true: the stereo pair is the two infrared cameras, so use one or the other"
             if "stereo" in camera else "camera %s: use %s" % (camera, ", ".join(rs.CAMERAS)))
    streams, cameras, extrinsics, camchain_td = rs.camera_setup(bag, camera, camchain)
    if camchain_td is not None:
        td = camchain_td
    lines = ["%YAML:1.0 # OpenCV, which reads this, needs this first line", "",
             "# Written by openvins_config.py from %s%s, overwritten each run"
             % (bag or time.strftime("the live topics, %Y-%m-%d %H:%M:%S"), " and " + camchain if camchain else ""),
             "# T_imu_cam: p_imu = T_imu_cam * p_cam. timeshift_cam_imu: image stamp + it = IMU clock (%s)"
             % ("the camchain's" if camchain_td is not None else "the td launch arg")]
    for i, (s, cam, T) in enumerate(zip(streams, cameras, extrinsics)):
        lines += ["cam%d:" % i, "  T_imu_cam:"]
        lines += ["    - [%s]" % ", ".join("%.10f" % x for x in row) for row in T]
        if len(streams) > 1:
            lines.append("  cam_overlaps: [%d]" % (1 - i))
        lines += ["  camera_model: %s" % cam["camera_model"],
                  "  distortion_coeffs: [%s]" % ", ".join(repr(float(x)) for x in cam["distortion_coeffs"]),
                  "  distortion_model: %s" % cam["distortion_model"],
                  "  intrinsics: [%s]" % ", ".join(repr(float(x)) for x in cam["intrinsics"]),
                  "  resolution: [%d, %d]" % tuple(cam["resolution"]),
                  "  rostopic: %s" % (topic_prefix + rs.IMAGE_TOPICS[s]),
                  "  timeshift_cam_imu: %s" % repr(float(td))]
    return "\n".join(lines) + "\n"


def load_yaml(path):
    """An OpenCV YAML file (first line %YAML:1.0) parsed by PyYAML, to check it"""
    try:
        return yaml.safe_load(re.sub(r"\A%YAML:1.0[^\n]*\n", "", open(path).read())) or {}
    except yaml.YAMLError as e:
        fail("%s isn't valid YAML: %s", path, e)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--template", required=True, help="OpenVINS config folder to start from")
    ap.add_argument("--out", required=True, help="folder to write, e.g. /root/data/sim/results/orchard_2026-11-26-14-32-51_ov_stereo_klt_ov")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="a value from the launch args")
    ap.add_argument("--imu-set", action="append", default=[], metavar="KEY=VALUE",
                    help="a value of the IMU file (relative_config_imu), from the launch args")
    ap.add_argument("--realsense-bag", default="", help="RealSense bag (ROS 2, its folder): the cameras come from it")
    ap.add_argument("--realsense-live", action="store_true", help="the cameras come from the live topics instead")
    ap.add_argument("--camera", default="", help="with --realsense-bag/-live: color, infra1 or stereo")
    ap.add_argument("--camchain", default="", help="with --realsense-bag/-live: Kalibr camchain-imucam of infra1 + IMU, or empty")
    ap.add_argument("--td", default="", help="with --realsense-bag/-live: timeshift_cam_imu [s] without a camchain")
    ap.add_argument("--image-topic-prefix", default="", help="with --realsense-bag/-live: OpenVINS's image topics are "
                                                             "PREFIX + the camera's (e.g. /let_net)")
    a = ap.parse_args()

    template = os.path.abspath(a.template)
    if not os.path.isfile(os.path.join(template, CONFIG)):
        fail("%s has no %s (template launch arg)", template, CONFIG)
    def pairs(items, option):
        out = []
        for item in items:
            key, eq, value = item.partition("=")
            if not eq or not key:
                fail("%s %s: use KEY=VALUE", option, item)
            out.append((key, value))
        return out
    values, imu_values = pairs(a.set, "--set"), pairs(a.imu_set, "--imu-set")
    realsense = a.realsense_bag or a.realsense_live
    if a.realsense_bag and a.realsense_live:
        fail("--realsense-bag or --realsense-live, not both")
    if realsense:
        if a.realsense_bag and not os.path.isfile(os.path.join(a.realsense_bag, "metadata.yaml")):
            fail("%s is not a ROS 2 bag folder (bag launch arg)", a.realsense_bag)
        if a.camchain and not os.path.isfile(a.camchain):
            fail("%s not found (camchain launch arg)", a.camchain)
        if not a.camera or (not a.camchain and a.td == ""):
            fail("--realsense-bag and --realsense-live need --camera and --td (or --camchain)")
        if os.path.exists(os.path.join(template, IMUCAM)):
            fail("%s has a %s, but the cameras come from the RealSense: use a template without one", template, IMUCAM)
    elif a.camera or a.camchain or a.td:
        fail("--camera, --camchain and --td go with --realsense-bag or --realsense-live")

    out = os.path.abspath(a.out)
    if out == template:
        fail("--out is the template folder")
    text = set_values(open(os.path.join(template, CONFIG)).read(), values)
    text = re.sub(r"\A(%YAML:1.0[^\n]*\n)", r"\1\n# Written by openvins_config.py from %s, overwritten each run\n"
                  % os.path.join(template, CONFIG).replace("\\", "\\\\"), text)
    if a.image_topic_prefix and not (realsense and re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", a.image_topic_prefix)):
        fail("--image-topic-prefix %s: a topic namespace like /let_net, with --realsense-bag/-live", a.image_topic_prefix)
    imucam = realsense_imucam(a.realsense_bag, a.camera, a.camchain, a.td, a.image_topic_prefix) if realsense else None

    os.makedirs(out, exist_ok=True)
    for name in sorted(os.listdir(template)):
        if os.path.isfile(os.path.join(template, name)) and name != CONFIG:
            shutil.copyfile(os.path.join(template, name), os.path.join(out, name))
    with open(os.path.join(out, CONFIG), "w") as f:
        f.write(text)
    if imucam is not None:
        with open(os.path.join(out, IMUCAM), "w") as f:
            f.write(imucam)

    # What OpenVINS will read: the set values, the YAML parses, and the files the config names are there
    check_opencv(os.path.join(out, CONFIG), values)
    config = load_yaml(os.path.join(out, CONFIG))
    if imu_values:  # in the copied IMU file, imu0's lines (indented)
        imu_file = os.path.join(out, str(config.get("relative_config_imu", "")))
        if not os.path.isfile(imu_file):
            fail("%s: relative_config_imu names %s, not in %s", CONFIG, config.get("relative_config_imu"), out)
        with open(imu_file) as f:
            imu_text = set_values(f.read(), imu_values, os.path.basename(imu_file), indented=True)
        with open(imu_file, "w") as f:
            f.write(imu_text)
        imu0 = load_yaml(imu_file).get("imu0", {})
        for key, value in imu_values:
            if key not in imu0 or float(imu0[key]) != float(value):
                fail("%s: imu0 %s reads as %r, not %s", imu_file, key, imu0.get(key), value)
    for key in ("relative_config_imu", "relative_config_imucam"):
        if not os.path.isfile(os.path.join(out, str(config.get(key, "")))):
            fail("%s: %s names %s, not in %s", CONFIG, key, config.get(key), out)
        load_yaml(os.path.join(out, config[key]))
    log("%s from %s; %s", out, template, ", ".join("%s %s" % kv for kv in values + imu_values) or "no values set")
    sys.stdout.write(os.path.join(out, CONFIG))  # the param value


if __name__ == "__main__":
    main()
