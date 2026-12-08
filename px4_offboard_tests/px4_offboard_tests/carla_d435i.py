#!/usr/bin/env python3
"""A D435i-style stereo camera + IMU from AirSim (CARLA-Air, or a Microsoft AirSim 1.8.1 world) flown by PX4, for
live VIO. The ROS 2 side of carla_sitl.launch.py's d435i section: the same topic names, frames and messages as the
Gazebo D435i (sitl.launch.py), so vio_humble's launches read it as a RealSense (live_sim.yaml, or a recorded bag).

Two parts, each its own process (carla_sitl.launch.py starts both with d435i.enabled), so that decoding the large
image replies can't hold up the IMU polling:
  --part imu      polls AirSim's IMU (the one PX4 flies on, at every physics step: 333 Hz with 3 ms steps) and
                  publishes each new sample once on d435i.ros.imu, stamped with AirSim's own sample time. Also each
                  sample's true body orientation on d435i.ros.body_orientation (for the cameras part), and every
                  d435i.ground_truth.every_n_imu-th sample the true pose on d435i.ros.ground_truth.
  --part cameras  grabs infra1 + infra2 in one simGetImages call (one render: one pose for both), turns them grey,
                  restamps them (below), and publishes them with camera_info; also /tf_static with the camera frames.

Clock: every stamp is AirSim's (SteppableClock, in lockstep with PX4; nanoseconds since the epoch), not ROS time,
the way the Gazebo camera stamps with Gazebo's time. Consumers use the stamps only (no use_sim_time needed).

Restamping. AirSim stamps an image when its read-back has finished, a variable time after the game tick whose pose
the image shows (render latency, and the physics keeps stepping meanwhile). That error moves with the speed, so VIO
sees it as a drifting camera-IMU time offset. Each image reply also carries the camera's true orientation at the
render; the cameras part finds the IMU sample (or the point between two samples) where the body orientation, times
the camera mount, equals it, and uses that sample's time. When the drone hardly turns (resting on the ground) the
match is ill-posed, and the image gets AirSim's stamp minus the median lag of recent matches instead.
The statistics line every d435i.check.report_s says how many frames matched and the lag.

    ros2 run px4_offboard_tests carla_d435i --config carla_sitl.yaml --part imu --vehicle PX4
    ... --part cameras --vehicle PX4
    ros2 run px4_offboard_tests carla_d435i --config carla_sitl.yaml --check     (prints the plan, no AirSim)

Needs the AirSim 1.8.1 Python client (airsim, msgpackrpc) on PYTHONPATH: the launch adds paths.airsim_python.
--config: a bare file name is looked up in this package's config folder; a path is used as given.
"""

import argparse
import bisect
import math
import os
import signal
import socket
import sys
import threading
import time
from collections import deque

import numpy as np

NS = 1_000_000_000
# camera_link (x forward, y left, z up) -> optical frame (x right, y down, z forward), as realsense-ros
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)
PARTS = ('imu', 'cameras')


# --- config ---------------------------------------------------------------------------------------------------------

def resolve_config(value):
    path = os.path.expanduser(value)
    if os.sep not in path:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', path)
    if not os.path.isfile(path):
        raise SystemExit(f'config not found: {path}')
    return os.path.abspath(path)


class Config:
    """The carla_sitl config's world and d435i sections. Every key is required."""

    def __init__(self, path):
        import yaml
        self.path = path
        with open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}

        def get(dotted):
            node = raw
            for key in dotted.split('.'):
                if not isinstance(node, dict) or key not in node:
                    raise SystemExit(f'{path}: missing key "{dotted}"')
                node = node[key]
            return node

        def number(dotted, minimum=None, positive=False):
            v = get(dotted)
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise SystemExit(f'{path}: "{dotted}" must be a number, got {v!r}')
            if (positive and not v > 0) or (minimum is not None and v < minimum):
                raise SystemExit(f'{path}: "{dotted}" must be {"above 0" if positive else f"at least {minimum}"}, '
                                 f'got {v!r}')
            return float(v)

        def numbers(dotted, count):
            v = get(dotted)
            if (not isinstance(v, list) or len(v) != count
                    or any(isinstance(x, bool) or not isinstance(x, (int, float)) for x in v)):
                raise SystemExit(f'{path}: "{dotted}" must be a list of {count} numbers, got {v!r}')
            return [float(x) for x in v]

        def flag(dotted):
            v = get(dotted)
            if not isinstance(v, bool):
                raise SystemExit(f'{path}: "{dotted}" must be true or false, got {v!r}')
            return v

        self.host = str(get('world.api_host'))
        self.port = int(number('world.api_port', positive=True))
        self.connect_timeout_s = number('d435i.connect_timeout_s', positive=True)
        self.rpc_timeout_s = int(number('d435i.rpc_timeout_s', positive=True))

        c = 'd435i.cameras.'
        self.airsim_names = [str(n) for n in get(c + 'airsim_names')]
        if len(self.airsim_names) != 2 or len(set(self.airsim_names)) != 2:
            raise SystemExit(f'{path}: "{c}airsim_names" must be two different names: [infra1, infra2]')
        self.width = int(number(c + 'width', positive=True))
        self.height = int(number(c + 'height', positive=True))
        self.hfov_deg = number(c + 'hfov_deg', positive=True)
        if self.hfov_deg >= 180:
            raise SystemExit(f'{path}: "{c}hfov_deg" must be below 180')
        self.baseline = number(c + 'baseline_m', positive=True)
        self.mount_xyz = numbers(c + 'mount_xyz_m', 3)
        self.mount_rpy = numbers(c + 'mount_rpy_rad', 3)
        self.rate_hz = number(c + 'rate_hz', positive=True)
        self.motion_blur = number(c + 'motion_blur', minimum=0)
        r = c + 'restamp.'
        self.restamp = flag(r + 'enabled')
        self.lag_min_ns = int(number(r + 'lag_min_s') * NS)
        self.lag_max_ns = int(number(r + 'lag_max_s') * NS)
        if not self.lag_min_ns < self.lag_max_ns:
            raise SystemExit(f'{path}: "{r}lag_min_s" must be below "{r}lag_max_s"')
        self.match_tol = number(r + 'match_tol_rad', positive=True)
        self.min_rate = number(r + 'min_rate_rad_s', positive=True)
        self.default_lag_ns = int(number(r + 'default_lag_s') * NS)
        self.median_of = int(number(r + 'median_of', positive=True))
        self.history_ns = int(number(r + 'history_s', positive=True) * NS)
        self.snap_ns = int(number(r + 'snap_s', minimum=0) * NS)

        i = 'd435i.imu.'
        self.imu_name = str(get(i + 'airsim_name'))
        self.poll_s = number(i + 'poll_interval_s', minimum=0)
        self.after_sample_s = number(i + 'after_sample_s', minimum=0)
        self.gt_every = int(number('d435i.ground_truth.every_n_imu', minimum=0))
        self.gt_world = str(get('d435i.ground_truth.world_frame'))

        f = 'd435i.frames.'
        self.parent_frame = str(get(f + 'parent'))
        prefix = str(get(f + 'prefix'))
        self.imu_frame = str(get(f + 'imu'))
        self.frame = {k: f'{prefix}_{k}' for k in (
            'link', 'infra1_frame', 'infra1_optical_frame', 'infra2_frame', 'infra2_optical_frame')}
        self.ros = {k: str(get(f'd435i.ros.{k}')) for k in (
            'infra1_image', 'infra1_info', 'infra2_image', 'infra2_info', 'imu', 'ground_truth',
            'body_orientation')}
        self.report_s = number('d435i.check.report_s', positive=True)


# --- geometry -------------------------------------------------------------------------------------------------------

def rpy_matrix(rpy):
    """URDF / ROS roll-pitch-yaw (fixed axes x, y, z): R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def camera_poses(cfg):
    """[(name, X, Y, Z, Pitch, Roll, Yaw)] of infra1 and infra2 for AirSim's settings: body FRD, metres and degrees.
    The YAML gives camera_link (= infra1) in base_link FLU as realsense-ros does; infra2 is baseline_m along
    camera_link's -y (to the right). FLU -> FRD is a half turn about x: y, z, pitch and yaw change sign."""
    R = rpy_matrix(cfg.mount_rpy)
    roll, pitch, yaw = cfg.mount_rpy
    poses = []
    for k, name in enumerate(cfg.airsim_names):
        p = np.array(cfg.mount_xyz) + R @ np.array([0.0, -k * cfg.baseline, 0.0])
        poses.append((name, float(p[0]), float(-p[1]), float(-p[2]),
                      -math.degrees(pitch), math.degrees(roll), -math.degrees(yaw)))
    return poses


def airsim_cameras(cfg):
    """The two cameras as entries of a vehicle's "Cameras" in AirSim's settings."""
    cams = {}
    for name, x, y, z, pitch, roll, yaw in camera_poses(cfg):
        cams[name] = {
            'X': round(x, 6) + 0.0, 'Y': round(y, 6) + 0.0, 'Z': round(z, 6) + 0.0,
            'Pitch': round(pitch, 6) + 0.0, 'Roll': round(roll, 6) + 0.0, 'Yaw': round(yaw, 6) + 0.0,
            'CaptureSettings': [{'ImageType': 0, 'Width': cfg.width, 'Height': cfg.height,
                                 'FOV_Degrees': cfg.hfov_deg, 'MotionBlurAmount': cfg.motion_blur}]}
    return cams


def ned_quaternion(pitch, roll, yaw):
    """AirSim's to_quaternion (radians, NED/FRD), as (w, x, y, z)."""
    t0, t1 = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    t2, t3 = math.cos(roll * 0.5), math.sin(roll * 0.5)
    t4, t5 = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    return np.array([t0 * t2 * t4 + t1 * t3 * t5, t0 * t3 * t4 - t1 * t2 * t5,
                     t0 * t2 * t5 + t1 * t3 * t4, t1 * t2 * t4 - t0 * t3 * t5])


def mount_quaternion(cfg):
    """infra1's orientation in the body, AirSim NED/FRD (w, x, y, z), from the angles the settings get."""
    _, _, _, _, pitch, roll, yaw = camera_poses(cfg)[0]
    return ned_quaternion(math.radians(pitch), math.radians(roll), math.radians(yaw))


def qmul(a, b):
    aw, ax, ay, az = np.moveaxis(np.asarray(a, dtype=float), -1, 0)
    bw, bx, by, bz = np.moveaxis(np.asarray(b, dtype=float), -1, 0)
    return np.stack([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], axis=-1)


def qconj(q):
    return np.asarray(q, dtype=float) * np.array([1.0, -1.0, -1.0, -1.0])


def qlog(q):
    """Rotation vector(s) of unit quaternion(s) (w, x, y, z), the short way round."""
    q = np.asarray(q, dtype=float)
    q = np.where(q[..., :1] < 0, -q, q)
    v = q[..., 1:]
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    angle = 2.0 * np.arctan2(n, q[..., :1])
    return v * np.where(n > 1e-12, angle / np.maximum(n, 1e-300), 2.0)


def wxyz(q):
    """AirSim Quaternionr -> (w, x, y, z)"""
    return np.array([q.w_val, q.x_val, q.y_val, q.z_val], dtype=float)


def flu(v):
    """AirSim NED/FRD vector -> FLU (the ROS z-up frames)"""
    return v.x_val, -v.y_val, -v.z_val


def flu_quaternion(q):
    """AirSim NED-world/FRD-body orientation -> NWU-world/FLU-body, as (x, y, z, w)"""
    return q.x_val, -q.y_val, -q.z_val, q.w_val


def rotate_into_body(q, v):
    """World vector v in the body frame of orientation q = (x, y, z, w)"""
    x, y, z, w = q
    qx, qy, qz = -x, -y, -z
    vx, vy, vz = v
    tx, ty, tz = 2.0 * (qy * vz - qz * vy), 2.0 * (qz * vx - qx * vz), 2.0 * (qx * vy - qy * vx)
    return (vx + w * tx + (qy * tz - qz * ty), vy + w * ty + (qz * tx - qx * tz), vz + w * tz + (qx * ty - qy * tx))


def intrinsics(width, height, hfov_deg):
    """(fx, fy, cx, cy) of AirSim's pinhole: hfov across the width, square pixels, centre at the middle."""
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return fx, fx, width / 2.0, height / 2.0


# --- restamping -----------------------------------------------------------------------------------------------------

class Restamper:
    """The render time of an image from its camera orientation and the body orientations at the IMU samples."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.mount_inv = qconj(mount_quaternion(cfg))
        self.lock = threading.Lock()
        self.t = deque()     # ns, increasing
        self.q = deque()     # (w, x, y, z) NED/FRD
        self.lags = deque(maxlen=cfg.median_of)

    def add(self, t_ns, q):
        with self.lock:
            if self.t and t_ns <= self.t[-1]:
                return
            self.t.append(t_ns)
            self.q.append(q)
            while self.t and self.t[0] < t_ns - self.cfg.history_ns:
                self.t.popleft()
                self.q.popleft()

    def fallback(self, stamp_ns):
        lag = int(np.median(self.lags)) if self.lags else self.cfg.default_lag_ns
        return stamp_ns - lag

    def match(self, stamp_ns, q_cam):
        """(render time ns or None, residual rad, angular rate rad/s, lag ns): None when the match is ill-posed,
        ambiguous, or outside the lag window."""
        cfg = self.cfg
        target = qmul(q_cam, self.mount_inv)  # the body orientation the image was rendered at
        lo, hi = stamp_ns - cfg.lag_max_ns, stamp_ns - cfg.lag_min_ns
        with self.lock:
            ts = list(self.t)
            i0 = max(bisect.bisect_left(ts, lo) - 1, 0)
            i1 = min(bisect.bisect_right(ts, hi) + 1, len(ts))
            T = np.array(ts[i0:i1], dtype=np.int64)
            Q = np.array(list(self.q)[i0:i1])
        if len(T) < 2:
            return None, math.inf, 0.0, 0
        inv = qconj(Q[:-1])
        delta = qlog(qmul(inv, Q[1:]))                   # each segment's rotation
        err = qlog(qmul(inv, target[None, :]))           # target, seen from each segment's start
        dd = np.einsum('ij,ij->i', delta, delta)
        s = np.clip(np.einsum('ij,ij->i', err, delta) / np.maximum(dd, 1e-30), 0.0, 1.0)
        res = np.linalg.norm(err - s[:, None] * delta, axis=1)
        j = int(np.argmin(res))
        dt = int(T[j + 1] - T[j])
        rate = math.sqrt(dd[j]) / (dt / NS) if dt > 0 else 0.0
        off = int(round(s[j] * dt))
        if off <= cfg.snap_ns:
            t = int(T[j])
        elif dt - off <= cfg.snap_ns:
            t = int(T[j + 1])
        else:
            t = int(T[j]) + off
        lag = stamp_ns - t
        far = np.abs(np.arange(len(res)) - j) > 2
        ambiguous = bool(np.any(res[far] <= max(3.0 * res[j], cfg.match_tol)))
        if res[j] > cfg.match_tol or rate < cfg.min_rate or ambiguous or not cfg.lag_min_ns <= lag <= cfg.lag_max_ns:
            return None, float(res[j]), rate, lag
        self.lags.append(lag)
        return t, float(res[j]), rate, lag


# --- AirSim ---------------------------------------------------------------------------------------------------------

def connect(cfg, log):
    import airsim  # the AirSim 1.8.1 client (paths.airsim_python)
    deadline = time.monotonic() + cfg.connect_timeout_s
    while True:
        try:
            with socket.create_connection((cfg.host, cfg.port), timeout=1.0):
                break
        except OSError:
            if time.monotonic() > deadline:
                raise SystemExit(f'nothing answers on {cfg.host}:{cfg.port} after {cfg.connect_timeout_s:.0f} s')
            time.sleep(1.0)
    client = airsim.MultirotorClient(ip=cfg.host, port=cfg.port, timeout_value=cfg.rpc_timeout_s)
    client.ping()
    log(f'connected to AirSim on {cfg.host}:{cfg.port}')
    return airsim, client


def stamp_msg(t_ns):
    from builtin_interfaces.msg import Time
    return Time(sec=int(t_ns // NS), nanosec=int(t_ns % NS))


class Stopper:
    """SIGINT / SIGTERM set a flag; the loops end at their next turn. A call to AirSim can block until its
    rpc_timeout_s when the simulator stops with the launch (the cameras part ignored SIGINT and SIGTERM for 10 s and
    was killed, 2026-12-07), so a process still there grace_s after the first signal exits at once: nothing of it
    needs saving."""

    def __init__(self, grace_s: float = 2.0):
        self.stop = False
        self.grace_s = grace_s
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, self._set)

    def _set(self, *_):
        if not self.stop:
            timer = threading.Timer(self.grace_s, os._exit, args=(0,))
            timer.daemon = True
            timer.start()
        self.stop = True


# --- imu part -------------------------------------------------------------------------------------------------------

def run_imu(cfg, vehicle):
    import rclpy
    from geometry_msgs.msg import QuaternionStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Imu

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopper = Stopper()
    node = rclpy.create_node('carla_d435i_imu')
    log = node.get_logger().info
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2000, reliability=ReliabilityPolicy.RELIABLE)
    imu_pub = node.create_publisher(Imu, cfg.ros['imu'], qos)
    orient_pub = node.create_publisher(QuaternionStamped, cfg.ros['body_orientation'], qos)
    gt_pub = node.create_publisher(Odometry, cfg.ros['ground_truth'], qos)
    _, client = connect(cfg, log)
    log(f'IMU "{cfg.imu_name or "(the first)"}" of vehicle "{vehicle}" -> {cfg.ros["imu"]} (frame {cfg.imu_frame}), '
        f'body orientation -> {cfg.ros["body_orientation"]}, ground truth every {cfg.gt_every} sample(s) -> '
        f'{cfg.ros["ground_truth"]}; stamps: AirSim\'s sample times')

    stats = {'samples': 0, 'calls': 0, 'gt': 0, 'gt_skipped': 0}
    dts = []
    last_t = None
    n_new = 0
    next_report = time.monotonic() + cfg.report_s

    def read():
        stats['calls'] += 1
        return client.getImuData(imu_name=cfg.imu_name, vehicle_name=vehicle)

    def publish(d, t):
        stamp = stamp_msg(t)
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = cfg.imu_frame
        m.orientation_covariance[0] = -1.0   # no orientation (as a RealSense IMU)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = flu(d.angular_velocity)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = flu(d.linear_acceleration)
        imu_pub.publish(m)
        o = QuaternionStamped()
        o.header.stamp = stamp
        o.header.frame_id = 'airsim_ned_frd'  # raw AirSim: NED world, FRD body
        q = d.orientation
        o.quaternion.w, o.quaternion.x, o.quaternion.y, o.quaternion.z = q.w_val, q.x_val, q.y_val, q.z_val
        orient_pub.publish(o)

    def publish_gt(t, k):
        m = Odometry()
        m.header.stamp = stamp_msg(t)
        m.header.frame_id = cfg.gt_world
        m.child_frame_id = cfg.parent_frame
        p = m.pose.pose
        p.position.x, p.position.y, p.position.z = flu(k.position)
        q = flu_quaternion(k.orientation)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        tw = m.twist.twist
        tw.linear.x, tw.linear.y, tw.linear.z = rotate_into_body(q, flu(k.linear_velocity))
        tw.angular.x, tw.angular.y, tw.angular.z = flu(k.angular_velocity)
        gt_pub.publish(m)

    pending = None
    try:
        while not stopper.stop and rclpy.ok():
            d = pending if pending is not None else read()
            pending = None
            t = int(d.time_stamp)
            if last_t is not None and t <= last_t:
                if cfg.poll_s:
                    time.sleep(cfg.poll_s)
                continue
            publish(d, t)
            if last_t is not None:
                dts.append(t - last_t)
            last_t = t
            stats['samples'] += 1
            n_new += 1
            if cfg.gt_every and n_new % cfg.gt_every == 0:
                k = client.simGetGroundTruthKinematics(vehicle_name=vehicle)
                d2 = read()
                if int(d2.time_stamp) == t:   # the pose is from the step of this sample
                    publish_gt(t, k)
                    stats['gt'] += 1
                else:
                    stats['gt_skipped'] += 1
                    pending = d2
            if pending is None and cfg.after_sample_s:
                time.sleep(cfg.after_sample_s)
            now = time.monotonic()
            if now >= next_report:
                span = cfg.report_s + (now - next_report)
                if dts:
                    step = float(np.median(dts))
                    missed = sum(max(int(round(x / step)) - 1, 0) for x in dts)
                    timing = (f'step {step / 1e6:.2f} ms, {missed} missed sample(s) (largest gap '
                              f'{max(dts) / 1e6:.1f} ms)')
                else:
                    timing = 'no samples'
                log(f'IMU {stats["samples"] / span:.0f} Hz, {timing}; ground truth {stats["gt"] / span:.0f} Hz '
                    f'({stats["gt_skipped"]} skipped: the step changed between the calls); '
                    f'{stats["calls"] / span:.0f} IMU calls/s')
                stats = dict.fromkeys(stats, 0)
                dts = []
                next_report = now + cfg.report_s
    except Exception as exc:  # the simulator closed or stopped answering
        if not stopper.stop:
            node.get_logger().error(f'stopped: {exc!r} (is the simulator still running?)')
            return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


# --- cameras part ---------------------------------------------------------------------------------------------------

def static_transforms(cfg, stamp):
    from geometry_msgs.msg import TransformStamped
    f, b = cfg.frame, cfg.baseline

    def quat(rpy):
        r, p, y = (a * 0.5 for a in rpy)
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
        return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy)

    joints = [(cfg.parent_frame, f['link'], cfg.mount_xyz, cfg.mount_rpy),
              (f['link'], f['infra1_frame'], (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
              (f['infra1_frame'], f['infra1_optical_frame'], (0.0, 0.0, 0.0), OPTICAL_RPY),
              (f['link'], f['infra2_frame'], (0.0, -b, 0.0), (0.0, 0.0, 0.0)),
              (f['infra2_frame'], f['infra2_optical_frame'], (0.0, 0.0, 0.0), OPTICAL_RPY)]
    if cfg.imu_frame != cfg.parent_frame:
        # AirSim's IMU sits at the body origin, in the body axes
        joints.append((cfg.parent_frame, cfg.imu_frame, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
    out = []
    for parent, child, xyz, rpy in joints:
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in xyz)
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = quat(rpy)
        out.append(t)
    return out


def camera_info(cfg, stamp, frame_id, fx, right):
    from sensor_msgs.msg import CameraInfo
    cx, cy = cfg.width / 2.0, cfg.height / 2.0
    info = CameraInfo()
    info.header.stamp = stamp
    info.header.frame_id = frame_id
    info.width, info.height = cfg.width, cfg.height
    info.distortion_model = 'plumb_bob'
    info.d = [0.0] * 5
    info.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    # infra2: Tx = -fx * baseline, as realsense-ros (vio_humble's config writers check it against /tf_static)
    info.p = [fx, 0.0, cx, -fx * cfg.baseline if right else 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


def grey(r, width, height):
    """mono8 bytes of an uncompressed Scene reply (BGR, or BGRA)."""
    data = np.frombuffer(r.image_data_uint8, dtype=np.uint8)
    channels = data.size // (width * height)
    if channels not in (3, 4) or data.size != width * height * channels:
        return None
    px = data.reshape(height, width, channels).astype(np.uint16)
    return ((29 * px[..., 0] + 150 * px[..., 1] + 77 * px[..., 2] + 128) >> 8).astype(np.uint8).tobytes()


def mount_check(cfg, client, vehicle, log, warn):
    """At start (drone at rest): each camera's pose from AirSim against the body pose times the YAML's mount, which
    the TF says. Disagreement means the settings conversion or the frames are off. Returns the horizontal FOV AirSim
    reports for infra1 (camera_info's fx comes from it)."""
    pose = client.simGetVehiclePose(vehicle_name=vehicle)
    qb = wxyz(pose.orientation)
    pb = np.array([pose.position.x_val, pose.position.y_val, pose.position.z_val])
    fovs = []
    for name, x, y, z, pitch, roll, yaw in camera_poses(cfg):
        ci = client.simGetCameraInfo(name, vehicle_name=vehicle)
        qc = wxyz(ci.pose.orientation)
        q_expect = qmul(qb, ned_quaternion(math.radians(pitch), math.radians(roll), math.radians(yaw)))
        angle = math.degrees(np.linalg.norm(qlog(qmul(qconj(q_expect), qc))))
        # the camera's offset from the body origin, rotated into the world by the body orientation
        off = np.array([x, y, z])
        w, v = qb[0], qb[1:]
        off_world = off + 2.0 * w * np.cross(v, off) + 2.0 * np.cross(v, np.cross(v, off))
        pc = np.array([ci.pose.position.x_val, ci.pose.position.y_val, ci.pose.position.z_val])
        dist = float(np.linalg.norm(pc - (pb + off_world)))
        line = (f'mount check {name}: AirSim camera vs base_link x mount: {angle:.3f} deg, {100 * dist:.1f} cm; '
                f'fov {ci.fov:.3f} deg (config {cfg.hfov_deg:g})')
        (warn if angle > 0.5 or dist > 0.03 or abs(ci.fov - cfg.hfov_deg) > 0.2 else log)(line)
        fovs.append(float(ci.fov))
    if abs(fovs[0] - fovs[1]) > 1e-3:
        warn(f'the two cameras report different FOVs: {fovs}; camera_info uses {fovs[0]:.4f}')
    return fovs[0]


def run_cameras(cfg, vehicle):
    import rclpy
    from geometry_msgs.msg import QuaternionStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import StaticTransformBroadcaster

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopper = Stopper()
    node = rclpy.create_node('carla_d435i_cameras')
    log, warn = node.get_logger().info, node.get_logger().warning
    img_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
    pubs = [(node.create_publisher(Image, cfg.ros[f'{c}_image'], img_qos),
             node.create_publisher(CameraInfo, cfg.ros[f'{c}_info'], img_qos)) for c in ('infra1', 'infra2')]
    restamper = Restamper(cfg)
    node.create_subscription(
        QuaternionStamped, cfg.ros['body_orientation'],
        lambda m: restamper.add(m.header.stamp.sec * NS + m.header.stamp.nanosec,
                                np.array([m.quaternion.w, m.quaternion.x, m.quaternion.y, m.quaternion.z])),
        QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2000, reliability=ReliabilityPolicy.RELIABLE))
    tf = StaticTransformBroadcaster(node)
    tf.sendTransform(static_transforms(cfg, node.get_clock().now().to_msg()))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    airsim, client = connect(cfg, log)
    fx = intrinsics(cfg.width, cfg.height, mount_check(cfg, client, vehicle, log, warn))[0]
    requests = [airsim.ImageRequest(name, airsim.ImageType.Scene, False, False) for name in cfg.airsim_names]
    log(f'cameras {cfg.airsim_names} of vehicle "{vehicle}": {cfg.width}x{cfg.height} mono8, fx {fx:.3f}, baseline '
        f'{cfg.baseline:g} m, up to {cfg.rate_hz:g} Hz -> {cfg.ros["infra1_image"]}, {cfg.ros["infra2_image"]}; '
        f'stamps: ' + ('render times matched on the body orientation' if cfg.restamp else "AirSim's read-back times"))

    period = 1.0 / cfg.rate_hz
    stats = {'pairs': 0, 'matched': 0, 'fallback': 0, 'dropped': 0, 'bad': 0}
    lags, rates, residuals, grab_s = [], [], [], []
    last_out = None
    next_grab = time.monotonic()
    next_report = time.monotonic() + cfg.report_s
    try:
        while not stopper.stop and rclpy.ok():
            now = time.monotonic()
            if now < next_grab:
                time.sleep(next_grab - now)
            next_grab = max(next_grab + period, time.monotonic())
            t0 = time.monotonic()
            replies = client.simGetImages(requests, vehicle_name=vehicle)
            grab_s.append(time.monotonic() - t0)
            if len(replies) != 2 or any(r.width != cfg.width or r.height != cfg.height for r in replies):
                stats['bad'] += 1
                warn(f'unexpected image replies: {[(r.width, r.height) for r in replies]} (are the cameras in '
                     f'AirSim\'s settings?)', throttle_duration_sec=10.0)
                continue
            stamp_ns = int(replies[0].time_stamp)
            t_out = None
            if cfg.restamp:
                t_out, res, rate, lag = restamper.match(stamp_ns, wxyz(replies[0].camera_orientation))
                if t_out is None:
                    t_out = restamper.fallback(stamp_ns)
                    stats['fallback'] += 1
                else:
                    stats['matched'] += 1
                    lags.append(lag)
                rates.append(rate)
                residuals.append(res)
            else:
                t_out = stamp_ns
            if last_out is not None and t_out <= last_out:   # the same game tick again
                stats['dropped'] += 1
                continue
            pixels = [grey(r, cfg.width, cfg.height) for r in replies]
            if any(p is None for p in pixels):
                stats['bad'] += 1
                warn(f'image size {len(replies[0].image_data_uint8)} bytes is not {cfg.width}x{cfg.height}x3',
                     throttle_duration_sec=10.0)
                continue
            last_out = t_out
            stamp = stamp_msg(t_out)
            for k, (cam, (img_pub, info_pub)) in enumerate(zip(('infra1', 'infra2'), pubs)):
                img = Image()
                img.header.stamp = stamp
                img.header.frame_id = cfg.frame[f'{cam}_optical_frame']
                img.height, img.width = cfg.height, cfg.width
                img.encoding = 'mono8'
                img.step = cfg.width
                img.data = pixels[k]
                img_pub.publish(img)
                info_pub.publish(camera_info(cfg, stamp, img.header.frame_id, fx, right=k == 1))
            stats['pairs'] += 1

            now = time.monotonic()
            if now >= next_report:
                span = cfg.report_s + (now - next_report)
                line = (f'stereo {stats["pairs"] / span:.1f} Hz (grab {1000 * np.median(grab_s):.0f} ms median, '
                        f'{stats["dropped"]} repeated frame(s) dropped')
                if stats['bad']:
                    line += f', {stats["bad"]} bad'
                line += ')'
                if cfg.restamp:
                    judged = stats['matched'] + stats['fallback']
                    line += f'; restamp: {stats["matched"]}/{judged} matched'
                    if lags:
                        lag_ms = np.array(lags) / 1e6
                        line += (f', lag median {np.median(lag_ms):.1f} ms (range {lag_ms.min():.1f}..'
                                 f'{lag_ms.max():.1f})')
                    if stats['fallback']:
                        line += (f', the rest at the median lag (median turn rate {np.median(rates):.3f} rad/s, '
                                 f'needs {cfg.min_rate:g}; median residual {np.median(residuals):.1e} rad, '
                                 f'needs <= {cfg.match_tol:g})')
                log(line)
                stats = dict.fromkeys(stats, 0)
                lags, rates, residuals, grab_s = [], [], [], []
                next_report = now + cfg.report_s
    except Exception as exc:
        if not stopper.stop:
            node.get_logger().error(f'stopped: {exc!r} (is the simulator still running?)')
            return 1
    finally:
        # The spin thread must be out of the node before it is destroyed: destroying it under a running spin
        # aborted the process at Ctrl-C (exit -6, 2026-12-07)
        executor.shutdown(timeout_sec=2.0)
        spinner.join(timeout=2.0)
        if not spinner.is_alive():
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


# --- main -----------------------------------------------------------------------------------------------------------

def plan(cfg):
    fx, _, cx, cy = intrinsics(cfg.width, cfg.height, cfg.hfov_deg)
    lines = [f'AirSim {cfg.host}:{cfg.port}']
    for name, x, y, z, pitch, roll, yaw in camera_poses(cfg):
        lines.append(f'  AirSim camera {name}: X {x:.4f} Y {y:.4f} Z {z:.4f} m (body FRD), Pitch {pitch:.2f} '
                     f'Roll {roll:.2f} Yaw {yaw:.2f} deg, {cfg.width}x{cfg.height}, FOV {cfg.hfov_deg:g} deg')
    lines.append(f'  pinhole fx = fy = {fx:.3f}, cx {cx:g}, cy {cy:g}; infra2 P[3] = {-fx * cfg.baseline:.4f}')
    lines.append(f'  mount quaternion (w x y z, NED/FRD): {np.round(mount_quaternion(cfg), 6).tolist()}')
    lines.append(f'  topics: {", ".join(f"{k} {v}" for k, v in cfg.ros.items())}')
    lines.append(f'  TF: {cfg.parent_frame} -> {cfg.frame["link"]} -> infra1/infra2 optical; '
                 f'{cfg.parent_frame} -> {cfg.imu_frame} (identity)')
    lines.append(f'  restamp {"on" if cfg.restamp else "off"}: lag {cfg.lag_min_ns / 1e6:g}..{cfg.lag_max_ns / 1e6:g} '
                 f'ms, tol {cfg.match_tol:g} rad, min rate {cfg.min_rate:g} rad/s, default lag '
                 f'{cfg.default_lag_ns / 1e6:g} ms')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description='D435i-style stereo + IMU from AirSim, for live VIO.')
    parser.add_argument('--config', required=True, help='carla_sitl config (a bare name: this package\'s config)')
    parser.add_argument('--part', choices=PARTS, help='imu or cameras')
    parser.add_argument('--vehicle', default=None, help='the AirSim vehicle name (the settings profile\'s)')
    parser.add_argument('--check', action='store_true', help='print the plan from the config and exit')
    args = parser.parse_args(argv)
    cfg = Config(resolve_config(args.config))
    if args.check:
        print(plan(cfg))
        return 0
    if args.part is None or args.vehicle is None:
        parser.error('--part and --vehicle are needed (or --check)')
    return run_imu(cfg, args.vehicle) if args.part == 'imu' else run_cameras(cfg, args.vehicle)


if __name__ == '__main__':
    sys.exit(main())
