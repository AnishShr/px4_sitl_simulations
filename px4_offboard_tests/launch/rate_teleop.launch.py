"""
Runs the rate_teleop node (px4_offboard_tests/rate_teleop.py): PX4 takes off in Offboard position control, then
cmd_vel (teleop_twist_keyboard) flies the drone through the config's body-rate controller (body rates + collective
thrust) under the safety supervisor; the session ends on the land topic or after session.max_s, and PX4 lands on
the spot (or first flies back above the take-off point, with return_to_takeoff: true). SITL only for now.

    # SITL on the laptop (after sitl.launch.py is up)
    ros2 launch px4_offboard_tests rate_teleop.launch.py
    # the keyboard needs its own terminal (launch doesn't pass keys on)
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5
    # end the session: back to PX4, Land
    ros2 topic pub --once /rate_teleop/land std_msgs/msg/Empty
    # Sending nothing to PX4: telemetry, plan, controller sign check (dry_run) / then live output (monitor)
    ros2 launch px4_offboard_tests rate_teleop.launch.py dry_run:=true
    ros2 launch px4_offboard_tests rate_teleop.launch.py monitor:=true

config: a file name is looked up in this package's config folder; a path is used as given.
px4_msgs must be on the ROS path: source ~/px4_sitl_ws (release/1.17) before launching.

The launch ends when the node ends. Ctrl+C in the air first sends PX4 position control at the current position,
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

    cmd = [executable('rate_teleop'), '--config', config]
    if flags['dry_run']:
        cmd.append('--dry-run')
    if flags['monitor']:
        cmd.append('--monitor')
    return [ExecuteProcess(
        name='rate_teleop', cmd=cmd, output='screen', emulate_tty=True,
        additional_env={'PYTHONUNBUFFERED': '1'},
        on_exit=Shutdown(reason='rate_teleop ended'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='rate_teleop_sitl.yaml',
                              description='rate_teleop config: a file name in the package config folder, or a path'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: telemetry, plan and controller sign check only, send nothing to PX4'),
        DeclareLaunchArgument('monitor', default_value='false',
                              description='true: the dry run, then the controller output on the live state until '
                                          'Ctrl-C; send nothing to PX4'),
        OpaqueFunction(function=setup),
    ])
