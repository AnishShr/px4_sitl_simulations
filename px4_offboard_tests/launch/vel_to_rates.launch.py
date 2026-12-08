"""
Runs the vel_to_rates node (px4_offboard_tests/vel_to_rates.py): while PX4 is in Offboard it turns cmd_vel into body
rates + collective thrust with the config's controller. It never arms, takes off or lands: do that with QGC.

    # after carla_sitl.launch.py (or sitl.launch.py) is up
    ros2 launch px4_offboard_tests vel_to_rates.launch.py [config:=vel_to_rates_carla.yaml]
    # the numpad keyboard needs its own terminal (launch doesn't pass keys on)
    ros2 run px4_offboard_tests twist_keys --config vel_to_rates_carla.yaml
    # QGC: arm + Takeoff, then Offboard; leave Offboard (Hold, Land ...) to hand back to PX4
    # PX4 Hold from the command line (x in twist_keys):
    ros2 topic pub --once /vel_to_rates/hold std_msgs/msg/Empty
    # Sending nothing to PX4: telemetry and whether it would be ready
    ros2 launch px4_offboard_tests vel_to_rates.launch.py dry_run:=true

config: a file name is looked up in this package's config folder; a path is used as given.
px4_msgs must be on the ROS path: source ~/px4_sitl_ws (release/1.17) before launching.

The launch ends when the node ends. Ctrl+C while PX4 flies its commands first asks PX4 for Hold at the current spot.
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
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


def setup(context):
    config = resolve_config(LaunchConfiguration('config').perform(context))
    dry_run = LaunchConfiguration('dry_run').perform(context).strip().lower()
    if dry_run not in ('true', 'false'):
        raise RuntimeError(f'dry_run must be true or false, got "{dry_run}"')
    cmd = [os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, 'vel_to_rates'), '--config', config]
    if dry_run == 'true':
        cmd.append('--dry-run')
    return [ExecuteProcess(
        name='vel_to_rates', cmd=cmd, output='screen', emulate_tty=True,
        additional_env={'PYTHONUNBUFFERED': '1'},
        on_exit=Shutdown(reason='vel_to_rates ended'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='vel_to_rates_carla.yaml',
                              description='vel_to_rates config: a file name in the package config folder, or a path'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: telemetry and readiness only, send nothing to PX4'),
        OpaqueFunction(function=setup),
    ])
