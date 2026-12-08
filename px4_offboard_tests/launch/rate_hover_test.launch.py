"""
Runs the rate_hover_test node (px4_offboard_tests/rate_hover_test.py): PX4 takes off in Offboard position control,
the config's controller then flies with body rates + collective thrust (hover, then the config's steps) under the
safety supervisor, hands back to PX4's position control and PX4 lands. PX4 SITL.

    # SITL on the laptop (after sitl.launch.py is up)
    ros2 launch px4_offboard_tests rate_hover_test.launch.py
    # Sending nothing to PX4: checks telemetry, prints the plan and the controller sign check, exits
    ros2 launch px4_offboard_tests rate_hover_test.launch.py dry_run:=true
    # Sending nothing to PX4: the dry run, then the controller output on the live state until Ctrl-C
    # (and the loop timing)
    ros2 launch px4_offboard_tests rate_hover_test.launch.py monitor:=true

config: a file name is looked up in this package's config folder; a path is used as given.
px4_msgs must be on the ROS path: source ~/px4_sitl_ws (release/1.17) before launching.

The launch ends when the test ends. Ctrl+C in the air first sends PX4 position control at the current position,
then stops; PX4 leaves Offboard after COM_OF_LOSS_T (Hold in SITL, which has no RC).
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
    flags = {}
    for name in ('dry_run', 'monitor'):
        value = LaunchConfiguration(name).perform(context).strip().lower()
        if value not in ('true', 'false'):
            raise RuntimeError(f'{name} must be true or false, got "{value}"')
        flags[name] = value == 'true'
    if flags['dry_run'] and flags['monitor']:
        raise RuntimeError('use dry_run:=true or monitor:=true, not both')

    cmd = [executable('rate_hover_test'), '--config', config]
    if flags['dry_run']:
        cmd.append('--dry-run')
    if flags['monitor']:
        cmd.append('--monitor')
    return [ExecuteProcess(
        name='rate_hover_test', cmd=cmd, output='screen', emulate_tty=True,
        additional_env={'PYTHONUNBUFFERED': '1'},
        on_exit=Shutdown(reason='rate_hover_test ended'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='rate_hover_test_sitl.yaml',
                              description='rate_hover_test config: a file name in the package config folder, or a path'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: telemetry, plan and controller sign check only, send nothing to PX4'),
        DeclareLaunchArgument('monitor', default_value='false',
                              description='true: the dry run, then the controller output on the live state until '
                                          'Ctrl-C; send nothing to PX4'),
        OpaqueFunction(function=setup),
    ])
