"""
Runs the waypoint_mission node: a fixed route through Nav2's waypoint follower.

    source ~/px4_sitl_ws/install/setup.bash
    ros2 launch px4_offboard_tests mission.launch.py [config:=mission_orchard.yaml] [dry_run:=true]

Needs nav2.launch.py running (it has the waypoint follower and teleop). Start this any time
after Nav2 is up: it shows the route in RViz (/mission/waypoints), waits until PX4 is armed and
in Offboard, then flies the waypoints and ends. Take off in QGC first and switch to Offboard as
usual. The launch ends when the mission ends.

dry_run:=true checks the waypoints and shows them in RViz, and sends nothing.
Ctrl+C cancels the mission; the drone then holds. A takeover in QGC (leaving
Offboard) cancels it too.

config: a file name is looked up in this package's config folder; a path is used as given.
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
    cmd = [executable('waypoint_mission'), '--config', config]
    if dry_run == 'true':
        cmd.append('--dry-run')
    return [ExecuteProcess(
        name='waypoint_mission', cmd=cmd, output='screen', emulate_tty=True,
        additional_env={'PYTHONUNBUFFERED': '1'},
        sigterm_timeout='10',
        on_exit=Shutdown(reason='mission ended'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='mission_orchard.yaml',
                              description='mission config: a file name in the package config folder, or a path'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: check and show the route, send nothing'),
        OpaqueFunction(function=setup),
    ])
