#!/usr/bin/env python3
"""Ground truth, PX4's estimate and Nav2's plans from a SITL bag (record.launch.py).

Writes <bag><convert.out_suffix>/:
  gt_imu.txt        TUM: the camera IMU's pose (<prefix>_imu_optical_frame) in Gazebo's world, at
                    the ground truth's stamps (simulation time, the bag's camera and IMU clock).
                    vio_humble's openvins_realsense.launch.py takes it as gt:=.
  gt_base.txt       TUM: base_link in Gazebo's world.
  px4_base.txt      TUM: PX4's estimate of base_link (/fmu/out/vehicle_odometry, ENU/FLU) in Nav2's
                    map frame (PX4's local frame), on simulation time.
  px4_base_world.txt  the same, through map_to_world into Gazebo's world.
  plans.csv         every Nav2 plan: plan, t_sim, x_map, y_map, x_world, y_world
  goals.csv         every goal: t_sim, x_map, y_map, yaw_map, x_world, y_world, yaw_world
  report.yaml       transforms (base_link in the model frame, IMU in base_link, map -> world),
                    time mapping, counts, PX4's estimate error against the ground truth.

The ground truth (Gazebo's OdometryPublisher) is the model frame's pose; /tf_static (from
sitl.launch.py) holds base_link -> model frame and base_link -> IMU, so both are composed here.
Messages stamped with wall time (Nav2's plan, PX4's odometry) are put on simulation time through
/clock: its receive times in the bag against its values.

    ros2 run px4_offboard_tests sim_bag_to_gt --config sim_eval.yaml

--config: a bare file name is looked up in this package's config folder; a path is used as given.
"""

import argparse
import math
import os
import sys

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from px4_offboard_tests.px4_tf import enu_pose
from px4_offboard_tests.sim_eval_common import (Config, bag_path, fit_rigid, gt_dir, interpolate, inverse,
                                                matrix_quat, pose, quat_matrix, resolve_config, rot_z,
                                                transform_msg, write_tum, yaw_of)

NS = 1_000_000_000


def log(msg):
    print(msg, flush=True)


def read_bag(path, topics):
    """{topic: [(receive time ns, message)]} for the topics the bag has."""
    with open(os.path.join(path, 'metadata.yaml'), encoding='utf-8') as f:
        storage = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr',
                                            output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = [t for t in topics if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    classes = {t: get_message(types[t]) for t in present}
    out = {t: [] for t in present}
    while reader.has_next():
        topic, data, recv = reader.read_next()
        out[topic].append((recv, deserialize_message(data, classes[topic])))
    return out, types


def stamp_ns(header):
    return header.stamp.sec * NS + header.stamp.nanosec


class SimClock:
    """Wall time (the bag's receive time, or PX4's timesync'd stamps) -> simulation time, from
    /clock's receive times against its values."""

    def __init__(self, clock_msgs):
        if len(clock_msgs) < 2:
            raise SystemExit('the bag has fewer than 2 /clock messages: record it (d435i.ros.clock true)')
        pairs = sorted((recv, m.clock.sec * NS + m.clock.nanosec) for recv, m in clock_msgs)
        self.wall = np.array([p[0] for p in pairs], dtype=np.int64)
        self.sim = np.array([p[1] for p in pairs], dtype=np.int64)
        keep = np.concatenate([[True], np.diff(self.sim) > 0])   # /clock repeats while paused
        self.wall, self.sim = self.wall[keep], self.sim[keep]
        self.w0 = int(self.wall[0])

    def __call__(self, wall_ns):
        """Simulation time (s) of wall times (ns); NaN outside /clock's span."""
        w = np.asarray(wall_ns, dtype=np.int64) - self.w0
        x = (self.wall - self.w0).astype(float)
        s = np.interp(w.astype(float), x, self.sim.astype(float), left=np.nan, right=np.nan)
        return s / NS

    def rate(self):
        """Simulation seconds per wall second over the bag (the real-time factor)."""
        return float((self.sim[-1] - self.sim[0]) / max(1, self.wall[-1] - self.wall[0]))


def static_tree(tf_msgs):
    tree = {}
    for _, m in tf_msgs:
        for t in m.transforms:
            tree[t.child_frame_id] = (t.header.frame_id, transform_msg(t.transform))
    return tree


def chain(frame, tree):
    """(root frame, T_root_frame) up the static transforms."""
    T = np.eye(4)
    while frame in tree:
        frame, T_parent = tree[frame]
        T = T_parent @ T
    return frame, T


def relative(tree, parent, child):
    """T_parent_child through /tf_static."""
    r1, T1 = chain(parent, tree)
    r2, T2 = chain(child, tree)
    if r1 != r2:
        raise SystemExit(f'/tf_static does not link {parent} and {child} (roots {r1}, {r2})')
    return inverse(T1) @ T2


def fit_map_to_world(cfg, px4_t, px4_T, gt_t, gt_T):
    """(T_world_map, report) from PX4's base_link (map) against the ground truth's (world)."""
    mode = str(cfg.get('convert.map_to_world'))
    ok, gt_at = interpolate(gt_t, gt_T, px4_t, 0.02)
    pm, pw = px4_T[ok, :3, 3], gt_at[ok, :3, 3]
    if len(pm) < 10:
        raise SystemExit(f'only {len(pm)} PX4 estimates overlap the ground truth: was PX4 running?')
    T = np.eye(4)
    extent = float(max(np.ptp(pw[:, 0]), np.ptp(pw[:, 1])))
    yaw_fitted = False
    if mode == 'rigid_2d':
        yaw = 0.0
        if extent >= cfg.number('convert.fit_yaw_min_extent_m'):
            yaw_fitted = True
            a = np.c_[pm[:, :2], np.zeros(len(pm))]
            b = np.c_[pw[:, :2], np.zeros(len(pw))]
            R, _, _ = fit_rigid(a, b)
            yaw = yaw_of(R)
        T[:3, :3] = rot_z(yaw)
        T[:3, 3] = (pw - pm @ T[:3, :3].T).mean(axis=0)
    elif mode != 'identity':
        raise SystemExit(f'{cfg.path}: convert.map_to_world must be rigid_2d or identity, got {mode!r}')
    res = pw - (pm @ T[:3, :3].T + T[:3, 3])
    return T, {
        'mode': mode,
        'yaw_deg': round(math.degrees(yaw_of(T[:3, :3])), 3),
        'translation_m': [round(float(v), 4) for v in T[:3, 3]],
        'yaw_fitted': yaw_fitted,
        'flight_extent_m': round(extent, 3),
        'samples': int(len(pm)),
        'px4_error_after_fit_m': {
            'rms_xy': round(float(np.sqrt((res[:, :2] ** 2).sum(axis=1).mean())), 4),
            'max_xy': round(float(np.sqrt((res[:, :2] ** 2).sum(axis=1)).max()), 4),
            'rms_z': round(float(np.sqrt((res[:, 2] ** 2).mean())), 4),
        },
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Ground truth, PX4 estimate and Nav2 plans from a SITL bag.')
    parser.add_argument('--config', required=True, help='sim_eval config (bag, convert section)')
    args = parser.parse_args(argv)
    cfg = Config(resolve_config(args.config))
    sitl = Config(resolve_config(cfg.get('sitl_config')))
    bag = bag_path(cfg)
    out = gt_dir(cfg)

    gt_topic = str(sitl.get('d435i.ros.ground_truth'))
    world_frame = str(sitl.get('d435i.ground_truth.world_frame'))
    model_frame = str(sitl.get('d435i.ground_truth.model_frame'))
    base_frame = str(sitl.get('d435i.frames.parent'))
    imu_frame = f'{sitl.get("d435i.frames.prefix")}_imu_optical_frame'
    imu_topic = str(sitl.get('d435i.ros.imu'))
    t = {k: str(cfg.get(f'convert.topics.{k}')) for k in ('clock', 'tf_static', 'plan', 'goal', 'px4_odometry')}

    log(f'Reading {bag} ...')
    msgs, types = read_bag(bag, [gt_topic, imu_topic] + list(t.values()))
    for need in (gt_topic, t['clock'], t['tf_static']):
        if not msgs.get(need):
            raise SystemExit(f'{bag} has no {need} messages')
    clock = SimClock(msgs[t['clock']])
    tree = static_tree(msgs[t['tf_static']])
    T_base_model = relative(tree, base_frame, model_frame)
    T_base_imu = relative(tree, base_frame, imu_frame)

    # Ground truth: T_world_model -> base_link and IMU.
    gt = sorted((stamp_ns(m.header), m) for _, m in msgs[gt_topic])
    frames = {(m.header.frame_id, m.child_frame_id) for _, m in gt}
    if frames != {(world_frame, model_frame)}:
        log(f'WARNING: ground truth frames {sorted(frames)}, expected ({world_frame}, {model_frame})')
    gt_t, gt_base = [], []
    for ns, m in gt:
        if gt_t and ns / NS <= gt_t[-1]:
            continue
        p, q = m.pose.pose.position, m.pose.pose.orientation
        gt_t.append(ns / NS)
        gt_base.append(pose((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)) @ inverse(T_base_model))
    gt_t, gt_base = np.array(gt_t), np.array(gt_base)
    gt_imu = gt_base @ T_base_imu
    dt = np.diff(gt_t)

    # PX4's estimate: stamps on simulation time. timestamp_sample is the agent's (wall) clock
    # when PX4's timesync runs; else fall back to the receive time.
    px4 = msgs.get(t['px4_odometry'], [])
    px4_t, px4_T, px4_clock = [], [], 'none'
    if px4:
        recv = np.array([r for r, _ in px4], dtype=np.int64)
        sample = np.array([m.timestamp_sample * 1000 for _, m in px4], dtype=np.int64)
        lag = np.median(recv - sample) / NS
        use_sample = 0.0 <= lag < 1.0
        px4_clock = (f'timestamp_sample (wall, {lag * 1000:.1f} ms before receipt)' if use_sample
                     else f'receive time (timestamp_sample is {lag:.1f} s off the wall clock)')
        sim = clock(sample if use_sample else recv)
        for s, (_, m) in zip(sim, px4):
            p = enu_pose(m)
            if p is None or not np.isfinite(s):
                continue
            (x, y, z), (qw, qx, qy, qz) = p
            px4_t.append(float(s))
            px4_T.append(pose((x, y, z), (qx, qy, qz, qw)))
        order = np.argsort(px4_t)
        px4_t, px4_T = np.array(px4_t)[order], np.array(px4_T)[order]
    if len(px4_t) == 0:
        raise SystemExit(f'{bag}: no usable {t["px4_odometry"]}: map_to_world needs PX4\'s estimate')
    T_world_map, fit = fit_map_to_world(cfg, px4_t, px4_T, gt_t, gt_base)

    os.makedirs(out, exist_ok=True)
    head = [f'from {bag}', f'simulation time; frame {world_frame}']
    write_tum(os.path.join(out, 'gt_imu.txt'), gt_t, gt_imu, head + [f'pose of {imu_frame}'])
    write_tum(os.path.join(out, 'gt_base.txt'), gt_t, gt_base, head + [f'pose of {base_frame}'])
    write_tum(os.path.join(out, 'px4_base.txt'), px4_t, px4_T,
              [f'from {bag}', 'simulation time; frame map (PX4 local, ENU)', f'pose of {base_frame}'])
    write_tum(os.path.join(out, 'px4_base_world.txt'), px4_t, T_world_map @ px4_T,
              head + [f'pose of {base_frame}, PX4 estimate through map_to_world'])

    # Nav2's plans and goals.
    R2 = T_world_map[:2, :2]
    plans = msgs.get(t['plan'], [])
    with open(os.path.join(out, 'plans.csv'), 'w', encoding='utf-8') as f:
        f.write('plan,t_sim,x_map,y_map,x_world,y_world\n')
        for i, (recv, m) in enumerate(plans):
            s = float(clock([recv])[0])
            for ps in m.poses:
                xy = np.array([ps.pose.position.x, ps.pose.position.y])
                w = R2 @ xy + T_world_map[:2, 3]
                f.write(f'{i},{s:.6f},{xy[0]:.4f},{xy[1]:.4f},{w[0]:.4f},{w[1]:.4f}\n')
    goals = msgs.get(t['goal'], [])
    dyaw = yaw_of(T_world_map[:3, :3])
    with open(os.path.join(out, 'goals.csv'), 'w', encoding='utf-8') as f:
        f.write('t_sim,x_map,y_map,yaw_map,x_world,y_world,yaw_world\n')
        for recv, m in goals:
            s = float(clock([recv])[0])
            p, q = m.pose.position, m.pose.orientation
            yaw = yaw_of(quat_matrix((q.x, q.y, q.z, q.w)))
            w = R2 @ np.array([p.x, p.y]) + T_world_map[:2, 3]
            f.write(f'{s:.6f},{p.x:.4f},{p.y:.4f},{yaw:.4f},{w[0]:.4f},{w[1]:.4f},'
                    f'{math.atan2(math.sin(yaw + dyaw), math.cos(yaw + dyaw)):.4f}\n')
    plan_frames = sorted({m.header.frame_id for _, m in plans})

    imu = msgs.get(imu_topic, [])
    report = {
        'bag': bag,
        'simulation_time_s': [round(float(gt_t[0]), 3), round(float(gt_t[-1]), 3)],
        'real_time_factor': round(clock.rate(), 3),
        'ground_truth': {
            'topic': gt_topic, 'poses': int(len(gt_t)),
            'rate_hz': round(float(1 / np.median(dt)), 2) if len(dt) else None,
            'largest_gap_ms': round(float(dt.max() * 1000), 2) if len(dt) else None,
            'base_link_at_start_m': [round(float(v), 4) for v in gt_base[0, :3, 3]],
        },
        'imu_samples_in_bag': len(imu),
        'T_base_model': {'xyz': [round(float(v), 6) for v in T_base_model[:3, 3]],
                         'q_xyzw': [round(float(v), 9) for v in matrix_quat(T_base_model[:3, :3])]},
        'T_base_imu': {'xyz': [round(float(v), 6) for v in T_base_imu[:3, 3]],
                       'q_xyzw': [round(float(v), 9) for v in matrix_quat(T_base_imu[:3, :3])]},
        'px4': {'topic': t['px4_odometry'], 'estimates': int(len(px4_t)), 'clock': px4_clock},
        'map_to_world': fit,
        'T_world_map': T_world_map.round(6).tolist(),
        'plans': {'topic': t['plan'], 'count': len(plans), 'frames': plan_frames},
        'goals': {'topic': t['goal'], 'count': len(goals)},
    }
    with open(os.path.join(out, 'report.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(report, f, sort_keys=False, default_flow_style=None)

    log(f'Wrote {out}/: gt_imu.txt gt_base.txt ({len(gt_t)} poses, '
        f'{report["ground_truth"]["rate_hz"]} Hz), px4_base*.txt ({len(px4_t)}), '
        f'plans.csv ({len(plans)} plans), goals.csv ({len(goals)}), report.yaml')
    log(f'  sim time {gt_t[0]:.2f}-{gt_t[-1]:.2f} s, real-time factor {clock.rate():.3f}; '
        f'base_link at start {gt_base[0, :3, 3].round(3).tolist()} (in the x500 about 0.24 m above the ground)')
    log(f'  map -> world: yaw {fit["yaw_deg"]} deg, t {fit["translation_m"]} m; PX4 estimate vs ground '
        f'truth after it: {fit["px4_error_after_fit_m"]["rms_xy"]} m rms xy, '
        f'{fit["px4_error_after_fit_m"]["rms_z"]} m rms z')
    if plans and plan_frames != ['map']:
        log(f'  WARNING: plans in frame(s) {plan_frames}; map_to_world assumes map')

    host = os.path.abspath(os.path.expanduser(str(cfg.get('vio_humble.host_data'))))
    cont = str(cfg.get('vio_humble.container_data')).rstrip('/')
    if bag.startswith(host + os.sep):
        cbag = cont + bag[len(host):]
        cgt = cont + os.path.join(out, 'gt_imu.txt')[len(host):]
        acc_n = sitl.number('d435i.imu.accel_noise_density')
        gyr_n = sitl.number('d435i.imu.gyro_noise_density')
        log('\nOpenVINS in the vio_humble container, on its own localhost-only domain (a bag replay):')
        log('  cd ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble && VIO_DOMAIN_ID=20 VIO_LOCALHOST_ONLY=1 '
            'docker compose run --rm --name vio_humble_sim vio_humble_sim')
        log(f'  python3 /root/vio_humble_ws/src/vio_bringup/scripts/humble_metadata.py {cbag}')
        log(f'  ros2 launch vio_bringup openvins_realsense.launch.py bag:={cbag} stereo:=true gt:={cgt} '
            f'acc_n:={acc_n:.6g} gyr_n:={gyr_n:.6g} acc_w:={cfg.number("vio_humble.acc_w"):.6g} '
            f'gyr_w:={cfg.number("vio_humble.gyr_w"):.6g}')
        log('Then: ros2 run px4_offboard_tests sim_vio_compare --config <this config>')
    else:
        log(f'\nThe bag is not under vio_humble.host_data ({host}): the container cannot see it.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
