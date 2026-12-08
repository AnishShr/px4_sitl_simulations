#!/usr/bin/env python3
"""A CarlaAir (AirSim bridge) ROS 1 stereo bag -> a ROS 2 bag laid out like vio_bringup's D435i stereo bags, and its
ground truth as a TUM file, so all the RealSense launches (vio_realsense, letvins_realsense, openvins_realsense,
supervins_realsense) run on the simulation unchanged with stereo:=true gt:=<the TUM file>.

  carla_to_ros2.py --config config/carla_to_ros2.yaml [--dry-run]

Written (rosbags; runs in the vio_humble container, no ROS needed):
  /camera/infra1/image_rect_raw, /camera/infra2/image_rect_raw   the left and right images (mono8 with grey: true),
        their own frame_ids and stamps; a pair whose stamp doesn't increase is left out (both images)
  /camera/infra1/camera_info, /camera/infra2/camera_info   the bag's; the right one's P gets the baseline
        (P[3] = -fx * |left->right| from /tf_static), as a rectified D435i pair has, which realsense_to_vins.py checks
  /camera/imu                                             the IMU, its frame_id
  /tf_static                                              the bag's static transforms (cameras and IMU in the body)
  ground_truth: the odometry's pose (world -> body), moved to the IMU frame with /tf_static, on the IMU's clock
The cameras need not be rectified: the estimators use the full extrinsics of /tf_static (logged: the right camera's
rotation from the left and the vertical image offset it causes).
With retime: true each message is recorded at its header stamp, so ros2 bag play replays them in stamp order.
--dry-run: reads the bag's topics and first messages and prints what would be written; writes nothing.
"""
import argparse
import os
import subprocess
import sys

import numpy as np
import yaml

NAME = "carla_to_ros2"
KEYS = {"input": str, "output": str, "ground_truth": str, "topics": dict, "grey": bool, "retime": bool,
        "start": (int, float), "duration": (int, float, type(None))}
TOPIC_KEYS = ("left", "left_info", "right", "right_info", "imu", "odom", "tf_static")
OUT = {"left": "/camera/infra1/image_rect_raw", "left_info": "/camera/infra1/camera_info",
       "right": "/camera/infra2/image_rect_raw", "right_info": "/camera/infra2/camera_info",
       "imu": "/camera/imu", "tf_static": "/tf_static"}


def log(msg, *args):
    print("%s: %s" % (NAME, msg % args if args else msg), flush=True)


def fail(msg, *args):
    sys.exit("%s: %s" % (NAME, msg % args if args else msg))


def load_config(path):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    for k, kind in KEYS.items():
        if k not in cfg:
            fail("%s: no %s", path, k)
        if not isinstance(cfg[k], kind):
            fail("%s: %s has the wrong type", path, k)
    missing = [k for k in TOPIC_KEYS if not cfg["topics"].get(k)]
    if missing:
        fail("%s: topics needs %s", path, ", ".join(missing))
    return cfg


def quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_quat(R):
    """(x, y, z, w) of a rotation matrix"""
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(R).as_quat()


def tf_matrix(tr):
    T = np.eye(4)
    q, t = tr.rotation, tr.translation
    T[:3, :3] = quat_matrix(q.x, q.y, q.z, q.w)
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def frame_pose(frame, tree):
    """(root, T_root_frame) up the static transforms"""
    T = np.eye(4)
    while frame in tree:
        frame, T_parent = tree[frame]
        T = T_parent @ T
    return frame, T


def stamp(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--config", required=True)
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    cfg = load_config(a.config)
    tp = cfg["topics"]

    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    ts1 = get_typestore(Stores.ROS1_NOETIC)
    ts2 = get_typestore(Stores.ROS2_HUMBLE)

    if not os.path.isfile(cfg["input"]):
        fail("input %s: no such file", cfg["input"])
    if os.path.exists(cfg["output"]) and not a.dry_run:
        fail("output %s exists: remove it or pick another", cfg["output"])

    with Reader(cfg["input"]) as r:
        for c in r.connections:
            if c.msgtype not in ts1.fielddefs:
                ts1.register(get_types_from_msg(c.msgdef.data, c.msgtype))
        have = {c.topic for c in r.connections}
        missing = [tp[k] for k in TOPIC_KEYS if tp[k] not in have]
        if missing:
            fail("%s has no %s (it has %s)", cfg["input"], ", ".join(missing), ", ".join(sorted(have)))
        t_begin = r.start_time + int(cfg["start"] * 1e9)
        t_end = t_begin + int(cfg["duration"] * 1e9) if cfg["duration"] is not None else r.end_time + 1

        # the first messages: /tf_static, camera_info, frames
        first = {}
        want = {tp[k]: k for k in ("tf_static", "left_info", "right_info", "imu", "odom", "left", "right")}
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic in want]):
            k = want[c.topic]
            if k not in first:
                first[k] = ts1.deserialize_ros1(raw, c.msgtype)
            if len(first) == len(want):
                break
        tree = {tr.child_frame_id: (tr.header.frame_id, tf_matrix(tr.transform)) for tr in first["tf_static"].transforms}
        f_left, f_right, f_imu = first["left"].header.frame_id, first["right"].header.frame_id, first["imu"].header.frame_id
        f_body = first["odom"].child_frame_id
        roots = {f: frame_pose(f, tree)[0] for f in (f_left, f_right, f_imu, f_body)}
        if len(set(roots.values())) != 1:
            fail("/tf_static doesn't link %s (roots %s)", ", ".join(roots), roots)
        T_left, T_right = frame_pose(f_left, tree)[1], frame_pose(f_right, tree)[1]
        T_body_imu = np.linalg.inv(frame_pose(f_body, tree)[1]) @ frame_pose(f_imu, tree)[1]
        T_l_r = np.linalg.inv(T_left) @ T_right
        baseline = float(np.linalg.norm(T_l_r[:3, 3]))
        li, ri = first["left_info"], first["right_info"]
        fx = li.K[0]
        K = np.array(li.K).reshape(3, 3)
        h = K @ T_l_r[:3, :3].T @ np.linalg.inv(K) @ np.array([K[0, 2], K[1, 2], 1.0])
        angle = np.degrees(np.arccos(np.clip((np.trace(T_l_r[:3, :3]) - 1) / 2, -1, 1)))
        log("cameras %dx%d %s, fx %.2f fy %.2f cx %.2f cy %.2f, distortion %s %s", li.width, li.height,
            first["left"].encoding, li.K[0], li.K[4], li.K[2], li.K[5], li.distortion_model, list(li.D))
        log("right camera from the left: (%.4f, %.4f, %.4f) m, baseline %.4f m, rotated %.2f deg (far points %.1f px "
            "lower, %.1f px across in the right image)", *T_l_r[:3, 3], baseline, angle, h[1] / h[2] - K[1, 2],
            h[0] / h[2] - K[0, 2])
        log("IMU frame %s, odometry body %s (%s)", f_imu, f_body,
            "the same pose" if np.allclose(T_body_imu, np.eye(4), atol=1e-9) else "moved to the IMU with /tf_static")
        if list(li.K) != list(ri.K) or (li.width, li.height) != (ri.width, ri.height):
            fail("the two cameras' camera_info differ: %s vs %s", list(li.K), list(ri.K))
        if any(abs(d) > 0 for d in list(li.D) + list(ri.D)) and li.distortion_model != "plumb_bob":
            fail("distortion %s: plumb_bob only", li.distortion_model)
        if a.dry_run:
            log("dry run: would write %s (MCAP, Humble metadata) and %s, %.1f s from %.1f s", cfg["output"],
                cfg["ground_truth"], (min(t_end, r.end_time) - t_begin) * 1e-9, cfg["start"])
            return

        from rosbags.rosbag2 import StoragePlugin, Writer
        T = ts2.types
        Time, Header = T["builtin_interfaces/msg/Time"], T["std_msgs/msg/Header"]

        def header(h1):
            return Header(stamp=Time(sec=h1.stamp.sec, nanosec=h1.stamp.nanosec), frame_id=h1.frame_id)

        def camera_info(m, right):
            P = list(m.P)
            if right:
                P[3] = -fx * baseline
            return T["sensor_msgs/msg/CameraInfo"](
                header=header(m.header), height=m.height, width=m.width, distortion_model=m.distortion_model,
                d=np.array(m.D, dtype=np.float64), k=np.array(m.K, dtype=np.float64),
                r=np.array(m.R, dtype=np.float64), p=np.array(P, dtype=np.float64), binning_x=m.binning_x,
                binning_y=m.binning_y, roi=T["sensor_msgs/msg/RegionOfInterest"](
                    x_offset=m.roi.x_offset, y_offset=m.roi.y_offset, height=m.roi.height, width=m.roi.width,
                    do_rectify=m.roi.do_rectify))

        import cv2
        V3, Q = T["geometry_msgs/msg/Vector3"], T["geometry_msgs/msg/Quaternion"]
        counts, gt_rows, last_pair = {}, [], [None, None]  # last written stamp of left, right
        pending = {}  # stamp -> {"left"/"right": (record ns, msg)}: a pair is written once both images are in
        dropped = 0
        writer = Writer(cfg["output"], version=8, storage_plugin=StoragePlugin.MCAP)
        writer.open()
        conns = {}

        def put(key, msgtype, msg, t_rec):
            if key not in conns:
                conns[key] = writer.add_connection(OUT[key], msgtype, typestore=ts2)
            writer.write(conns[key], t_rec, ts2.serialize_cdr(msg, msgtype))
            counts[OUT[key]] = counts.get(OUT[key], 0) + 1

        def image(m):
            if m.encoding in ("mono8", "8UC1"):        # already grey (newer bridge recordings)
                g = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
                return T["sensor_msgs/msg/Image"](header=header(m.header), height=m.height, width=m.width,
                                                  encoding="mono8", is_bigendian=0, step=m.width,
                                                  data=np.ascontiguousarray(g).reshape(-1))
            if m.encoding not in ("bgr8", "rgb8"):
                sys.exit("carla_to_ros2: image encoding %s not handled (mono8, bgr8, rgb8)" % m.encoding)
            data = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
            if cfg["grey"]:
                code = cv2.COLOR_RGB2GRAY if m.encoding == "rgb8" else cv2.COLOR_BGR2GRAY
                g = cv2.cvtColor(data, code)
                return T["sensor_msgs/msg/Image"](header=header(m.header), height=m.height, width=m.width,
                                                  encoding="mono8", is_bigendian=0, step=m.width,
                                                  data=np.ascontiguousarray(g).reshape(-1))
            return T["sensor_msgs/msg/Image"](header=header(m.header), height=m.height, width=m.width,
                                              encoding=m.encoding, is_bigendian=0, step=m.step,
                                              data=np.frombuffer(m.data, np.uint8))

        # /tf_static first, at the start
        put("tf_static", "tf2_msgs/msg/TFMessage", T["tf2_msgs/msg/TFMessage"](transforms=[
            T["geometry_msgs/msg/TransformStamped"](header=header(tr.header), child_frame_id=tr.child_frame_id,
                transform=T["geometry_msgs/msg/Transform"](
                    translation=V3(x=tr.transform.translation.x, y=tr.transform.translation.y,
                                   z=tr.transform.translation.z),
                    rotation=Q(x=tr.transform.rotation.x, y=tr.transform.rotation.y, z=tr.transform.rotation.z,
                               w=tr.transform.rotation.w)))
            for tr in first["tf_static"].transforms]), t_begin)
        side = {tp["left"]: "left", tp["right"]: "right", tp["left_info"]: "left_info", tp["right_info"]: "right_info",
                tp["imu"]: "imu", tp["odom"]: "odom"}
        n_read = 0
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic in side], start=t_begin,
                                    stop=t_end):
            k = side[c.topic]
            m = ts1.deserialize_ros1(raw, c.msgtype)
            s = stamp(m.header)
            t_rec = s if cfg["retime"] else t
            n_read += 1
            if n_read % 5000 == 0:
                log("%.1f s of %.1f", (t - t_begin) * 1e-9, (min(t_end, r.end_time) - t_begin) * 1e-9)
            if k == "imu":
                put("imu", "sensor_msgs/msg/Imu", T["sensor_msgs/msg/Imu"](
                    header=header(m.header),
                    orientation=Q(x=m.orientation.x, y=m.orientation.y, z=m.orientation.z, w=m.orientation.w),
                    orientation_covariance=np.array(m.orientation_covariance, dtype=np.float64),
                    angular_velocity=V3(x=m.angular_velocity.x, y=m.angular_velocity.y, z=m.angular_velocity.z),
                    angular_velocity_covariance=np.array(m.angular_velocity_covariance, dtype=np.float64),
                    linear_acceleration=V3(x=m.linear_acceleration.x, y=m.linear_acceleration.y,
                                           z=m.linear_acceleration.z),
                    linear_acceleration_covariance=np.array(m.linear_acceleration_covariance, dtype=np.float64)),
                    t_rec)
            elif k == "odom":
                p, q = m.pose.pose.position, m.pose.pose.orientation
                Tw = np.eye(4)
                Tw[:3, :3] = quat_matrix(q.x, q.y, q.z, q.w)
                Tw[:3, 3] = [p.x, p.y, p.z]
                Ti = Tw @ T_body_imu
                gt_rows.append((s * 1e-9, *Ti[:3, 3], *matrix_quat(Ti[:3, :3])))
            elif k in ("left_info", "right_info"):
                put(k, "sensor_msgs/msg/CameraInfo", camera_info(m, k == "right_info"), t_rec)
            else:  # images: written as pairs with a stamp above the last pair's
                pending.setdefault(s, {})[k] = (t_rec, m)
                if len(pending[s]) == 2:
                    pair = pending.pop(s)
                    if last_pair[0] is not None and s <= last_pair[0]:
                        dropped += 1
                    else:
                        for kk in ("left", "right"):
                            put(kk, "sensor_msgs/msg/Image", image(pair[kk][1]), pair[kk][0])
                        last_pair[0] = s
                    for old in [x for x in pending if x < s]:  # an image without its other half
                        dropped += 1
                        del pending[old]
        writer.close()

    subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "humble_metadata.py"),
                    cfg["output"]], check=True, stdout=subprocess.DEVNULL)
    g = np.array(gt_rows)
    g = g[np.argsort(g[:, 0], kind="stable")]
    os.makedirs(os.path.dirname(os.path.abspath(cfg["ground_truth"])), exist_ok=True)
    np.savetxt(cfg["ground_truth"], g, fmt="%.9f" + " %.9f" * 7,
               header="t x y z qx qy qz qw: %s's IMU pose (%s) in its world, from %s" % (
                   os.path.basename(cfg["input"]), f_imu, tp["odom"]))
    log("wrote %s: %s", cfg["output"], ", ".join("%s %d" % kv for kv in sorted(counts.items())))
    log("left out %d image(s) (stamp not increasing, or no other half)", dropped)
    log("wrote %s: %d poses, %.1f s, path %.1f m", cfg["ground_truth"], len(g), g[-1, 0] - g[0, 0],
        np.linalg.norm(np.diff(g[:, 1:4], axis=0), axis=1).sum())


if __name__ == "__main__":
    main()
