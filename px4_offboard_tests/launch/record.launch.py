"""
Records a SITL flight for VIO evaluation, as one ros2 bag:

  - the D435i's infra1 / infra2 images and camera_info, its IMU, Gazebo's ground truth,
    /tf_static and /clock: the names from the sitl config's d435i section
  - record.extra_topics: Nav2's plan and goals, PX4's estimate and status

    source ~/px4_sitl_ws/install/setup.bash
    ros2 launch px4_offboard_tests record.launch.py [config:=record_sitl.yaml] [dry_run:=true]

Start it once sitl.launch.py is up, before take-off: OpenVINS initialises on the take-off
motion. Stop it with Ctrl+C after landing. The bag is <out_dir>/<name_prefix>_<date>-<time>;
the launch logs its path first. dry_run:=true logs the command and records nothing.

Then:
    ros2 run px4_offboard_tests sim_bag_to_gt --config sim_eval.yaml      (bag: in sim_eval.yaml)
and OpenVINS on the bag in the vio_humble container, then sim_vio_compare.

config: a file name is looked up in this package's config folder; a path is used as given.
"""

import os
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration

PACKAGE = 'px4_offboard_tests'
CONFIG_DIR = os.path.join(get_package_share_directory(PACKAGE), 'config')


def resolve_config(value):
    path = os.path.expanduser(value)
    if os.sep not in path:
        path = os.path.join(CONFIG_DIR, path)
    if not os.path.isfile(path):
        raise RuntimeError(f'config not found: {path}')
    return os.path.abspath(path)


def load(path):
    try:
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    except OSError as exc:
        raise RuntimeError(f'Cannot read {path}: {exc}')


def get(raw, path, dotted):
    node = raw
    for key in dotted.split('.'):
        if not isinstance(node, dict) or key not in node:
            raise RuntimeError(f'{path}: missing key "{dotted}"')
        node = node[key]
    return node


def setup(context):
    path = resolve_config(LaunchConfiguration('config').perform(context))
    cfg = load(path)
    sitl_path = resolve_config(str(get(cfg, path, 'record.sitl_config')))
    sitl = load(sitl_path)
    if get(sitl, sitl_path, 'd435i.enabled') is not True:
        raise RuntimeError(f'{sitl_path}: d435i.enabled is false: no camera or ground truth to record')
    if get(sitl, sitl_path, 'd435i.ros.clock') is not True:
        raise RuntimeError(f'{sitl_path}: d435i.ros.clock must be true: the evaluation needs /clock')

    topics = [str(get(sitl, sitl_path, f'd435i.ros.{k}')) for k in (
        'infra1_image', 'infra1_info', 'infra2_image', 'infra2_info', 'imu', 'ground_truth')]
    topics += ['/tf_static', '/clock']
    extra = get(cfg, path, 'record.extra_topics')
    if not isinstance(extra, list):
        raise RuntimeError(f'{path}: "record.extra_topics" must be a list (use [] for none)')
    topics += [str(t) for t in extra if str(t) not in topics]

    dry_run = LaunchConfiguration('dry_run').perform(context).strip().lower()
    if dry_run not in ('true', 'false'):
        raise RuntimeError(f'dry_run must be true or false, got "{dry_run}"')
    out_dir = os.path.abspath(os.path.expanduser(str(get(cfg, path, 'record.out_dir'))))
    name = f'{get(cfg, path, "record.name_prefix")}_{time.strftime("%Y-%m-%d-%H-%M-%S")}'
    bag = os.path.join(out_dir, name)
    cmd = ['ros2', 'bag', 'record', '--storage', str(get(cfg, path, 'record.storage')),
           '--output', bag] + topics

    if dry_run == 'true':
        return [LogInfo(msg=f'dry run, would record {len(topics)} topics to {bag}:'),
                LogInfo(msg=' '.join(cmd))]
    os.makedirs(out_dir, exist_ok=True)
    return [
        LogInfo(msg=f'Recording to {bag}'),
        LogInfo(msg=f'Topics: {" ".join(topics)}'),
        ExecuteProcess(name='record', cmd=cmd, output='screen', emulate_tty=True,
                       sigterm_timeout='15', on_exit=Shutdown(reason='recording stopped')),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='record_sitl.yaml',
                              description='record config: a file name in the package config folder, or a path'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: log the command, record nothing'),
        OpaqueFunction(function=setup),
    ])
