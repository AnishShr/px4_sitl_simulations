"""
Runs the teleop node (px4_offboard_tests/teleop.py): cmd_vel -> PX4 Offboard velocity setpoints, against
PX4 SITL.

    # after sitl.launch.py is up; default config/teleop_sitl.yaml
    ros2 launch px4_offboard_tests teleop.launch.py [config:=...]
    # sending nothing to PX4: logs what each cmd_vel would fly
    ros2 launch px4_offboard_tests teleop.launch.py dry_run:=true

The keyboard is not part of this launch: teleop_twist_keyboard reads keys from its own
terminal, and launch does not pass keyboard input on. Run it in a separate terminal:
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

config: a file name is looked up in this package's config folder; a path is used as given.
px4_msgs must be on the ROS path: source the workspace that has it before launching.
Do not run hover_test at the same time: both send Offboard setpoints.

Ctrl+C stops the node. In Offboard, PX4 then leaves Offboard after COM_OF_LOSS_T
(Hold in SITL, which has no RC).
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


def executable(name):
    """One of this package's nodes (console_scripts in setup.py)."""
    return os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, name)


def setup(context):
    config = resolve_config(LaunchConfiguration('config').perform(context))
    dry_run = LaunchConfiguration('dry_run').perform(context).strip().lower()
    if dry_run not in ('true', 'false'):
        raise RuntimeError(f'dry_run must be true or false, got "{dry_run}"')

    cmd = [executable('teleop'), '--config', config]
    if dry_run == 'true':
        cmd.append('--dry-run')
    return [ExecuteProcess(
        name='teleop', cmd=cmd, output='screen', emulate_tty=True,
        additional_env={'PYTHONUNBUFFERED': '1'},
        on_exit=Shutdown(reason='teleop ended'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='teleop_sitl.yaml',
                              description='teleop config: a file name in the package config folder, or a path'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: log what each cmd_vel would fly, send nothing to PX4'),
        OpaqueFunction(function=setup),
    ])
