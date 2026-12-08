"""
Runs the rate_manual node (px4_offboard_tests/rate_manual.py): PX4 takes off in Offboard position control, then
your body rates p, q, r and thrust T (px4_msgs/VehicleRatesSetpoint on rate_input.topic, from rate_keys or your
own node) go to PX4 as they are, with no controller, under the safety supervisor. The session ends on the land
topic or after session.max_s, and PX4 lands on the spot. SITL only for now.

    # SITL on the laptop (after sitl.launch.py is up)
    ros2 launch px4_offboard_tests rate_manual.launch.py
    # the keyboard needs its own terminal (launch doesn't pass keys on); start it any time before the handover
    ros2 run px4_offboard_tests rate_keys
    # end the session: x in rate_keys, or
    ros2 topic pub --once /rate_manual/land std_msgs/msg/Empty
    # Sending nothing to PX4: telemetry and plan (dry_run) / then the attitude and your input (monitor)
    ros2 launch px4_offboard_tests rate_manual.launch.py dry_run:=true
    ros2 launch px4_offboard_tests rate_manual.launch.py monitor:=true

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

    cmd = [executable('rate_manual'), '--config', config]
    if flags['dry_run']:
        cmd.append('--dry-run')
    if flags['monitor']:
        cmd.append('--monitor')
    return [ExecuteProcess(
        name='rate_manual', cmd=cmd, output='screen', emulate_tty=True,
        additional_env={'PYTHONUNBUFFERED': '1'},
        on_exit=Shutdown(reason='rate_manual ended'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='rate_manual_sitl.yaml',
                              description='rate_manual config: a file name in the package config folder, or a path'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: telemetry and plan only, send nothing to PX4'),
        DeclareLaunchArgument('monitor', default_value='false',
                              description='true: the dry run, then the attitude and your rate input until Ctrl-C; '
                                          'send nothing to PX4'),
        OpaqueFunction(function=setup),
    ])
