"""
Nav2 goal following for the drone, in one launch:

  px4_tf          PX4 vehicle_odometry -> TF (map -> odom -> base_footprint -> base_link) + /odom
  teleop          px4_offboard_tests/teleop.py: Nav2's cmd_vel -> PX4 Offboard setpoints
  free_map        an empty map (nav2.map_yaml ""), or map_server with that map
  planner_server  NavFn: a path from the drone to the goal on the map
  controller_server  Regulated Pure Pursuit: follows the path, ends at the goal orientation
  bt_navigator    NavigateToPose (RViz "2D Goal Pose" or the Nav2 Goal tool)
  waypoint_follower  FollowWaypoints: a list of poses, each sent as a NavigateToPose goal
                  (RViz Navigation 2 panel, waypoint mode; or mission.launch.py)
  lifecycle_manager_navigation  starts the Nav2 servers
  rviz2           (rviz.start)

    source ~/px4_sitl_ws/install/setup.bash
    ros2 launch px4_offboard_tests nav2.launch.py [config:=nav2_sitl.yaml]

With the sim from sitl.launch.py running: take off with QGC, switch to Offboard, then give
a goal in RViz (2D Goal Pose: click the position, drag the orientation). The drone flies at
the height it had when it entered Offboard. Cancel with the Navigation 2 panel, or take
over in QGC (Hold / Position / Land) at any time.

Ctrl+C stops all of it, as does any of these nodes stopping (except RViz). Without
teleop, PX4 leaves Offboard after COM_OF_LOSS_T.
Do not run teleop.launch.py or hover_test at the same time: this launch runs teleop itself.
A keyboard teleop on the same cmd_vel topic would mix its commands with Nav2's.

config: a file name is looked up in this package's config folder; a path is used as given.
"""

import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

PACKAGE = 'px4_offboard_tests'
CONFIG_DIR = os.path.join(get_package_share_directory(PACKAGE), 'config')


def load_yaml(path):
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


def flag(raw, path, dotted):
    value = get(raw, path, dotted)
    if not isinstance(value, bool):
        raise RuntimeError(f'{path}: "{dotted}" must be true or false, got {value!r}')
    return value


def resolve_config(value):
    """The config:= argument: a bare file name is in this package's config folder."""
    path = os.path.expanduser(value)
    if os.sep not in path:
        path = os.path.join(CONFIG_DIR, path)
    if not os.path.isfile(path):
        raise RuntimeError(f'config not found: {path}')
    return os.path.abspath(path)


def config_path(value, what):
    """A path inside the config: relative paths are relative to this package's config folder."""
    path = os.path.expanduser(str(value))
    if not os.path.isabs(path):
        path = os.path.join(CONFIG_DIR, path)
    if not os.path.isfile(path):
        raise RuntimeError(f'{what} not found: {path}')
    return path


def behavior_tree_path(value):
    value = str(value)
    if os.sep not in value:
        path = os.path.join(get_package_share_directory('nav2_bt_navigator'), 'behavior_trees', value)
        if not os.path.isfile(path):
            raise RuntimeError(f'nav2.behavior_tree: no {value} in nav2_bt_navigator/behavior_trees')
        return path
    return config_path(value, 'nav2.behavior_tree')


def check_frames(params, params_path, frames):
    """The map / odom frame names in the Nav2 params must be px4_tf's."""
    expected = [
        (('bt_navigator', 'ros__parameters', 'global_frame'), frames['map']),
        (('global_costmap', 'global_costmap', 'ros__parameters', 'global_frame'), frames['map']),
        (('local_costmap', 'local_costmap', 'ros__parameters', 'global_frame'), frames['odom']),
        (('waypoint_follower', 'ros__parameters', 'global_frame_id'), frames['map']),
    ]
    for keys, want in expected:
        node = params
        for key in keys:
            node = node.get(key, {}) if isinstance(node, dict) else {}
        if node != want:
            raise RuntimeError(f'{params_path}: {".".join(keys)} is {node!r}, but px4_tf.frames '
                               f'says {want!r}. Make them the same.')


def executable(name):
    """One of this package's nodes (console_scripts in setup.py)."""
    return os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, name)


def script(name, config, what):
    return ExecuteProcess(
        name=name, output='screen', emulate_tty=True,
        cmd=[executable(name), '--config', config],
        additional_env={'PYTHONUNBUFFERED': '1'},
        on_exit=Shutdown(reason=f'{what} stopped'))


def setup(context):
    cfg_path = resolve_config(LaunchConfiguration('config').perform(context))
    cfg = load_yaml(cfg_path)

    teleop_path = resolve_config(str(get(cfg, cfg_path, 'teleop_config')))
    teleop = load_yaml(teleop_path)
    cmd_vel_topic = str(get(teleop, teleop_path, 'cmd_vel.topic'))
    cmd_vel_stamped = flag(teleop, teleop_path, 'cmd_vel.stamped')

    frames = {k: str(get(cfg, cfg_path, f'px4_tf.frames.{k}'))
              for k in ('map', 'odom', 'base_footprint', 'base_link')}
    odom_topic = str(get(cfg, cfg_path, 'px4_tf.odom_topic'))

    params_path = config_path(get(cfg, cfg_path, 'nav2.params_file'), 'nav2.params_file')
    check_frames(load_yaml(params_path), params_path, frames)
    bt_path = behavior_tree_path(get(cfg, cfg_path, 'nav2.behavior_tree'))

    map_yaml = str(get(cfg, cfg_path, 'nav2.map_yaml'))
    actions = []
    lifecycle_nodes = []
    if map_yaml:
        map_yaml = config_path(map_yaml, 'nav2.map_yaml')
        map_topic = '/map'
        actions.append(Node(
            package='nav2_map_server', executable='map_server', name='map_server', output='screen',
            parameters=[{'yaml_filename': map_yaml, 'frame_id': frames['map'], 'topic_name': map_topic}],
            on_exit=Shutdown(reason='map_server stopped')))
        lifecycle_nodes.append('map_server')
    else:
        map_topic = str(get(cfg, cfg_path, 'free_map.topic'))
        actions.append(script('free_map', cfg_path, 'free_map'))

    params = RewrittenYaml(
        source_file=params_path,
        param_rewrites={
            'robot_base_frame': frames['base_footprint'],
            'odom_topic': odom_topic,
            'default_nav_to_pose_bt_xml': bt_path,
            'enable_stamped_cmd_vel': 'true' if cmd_vel_stamped else 'false',
            'map_topic': map_topic,
        },
        convert_types=True)

    actions += [
        script('px4_tf', cfg_path, 'px4_tf'),
        ExecuteProcess(
            name='teleop', output='screen', emulate_tty=True,
            cmd=[executable('teleop'), '--config', teleop_path],
            additional_env={'PYTHONUNBUFFERED': '1'},
            on_exit=Shutdown(reason='teleop stopped')),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params],
             on_exit=Shutdown(reason='planner_server stopped')),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[params], remappings=[('cmd_vel', cmd_vel_topic)],
             on_exit=Shutdown(reason='controller_server stopped')),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params],
             on_exit=Shutdown(reason='bt_navigator stopped')),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower',
             output='screen', parameters=[params],
             on_exit=Shutdown(reason='waypoint_follower stopped')),
    ]
    lifecycle_nodes += ['planner_server', 'controller_server', 'bt_navigator', 'waypoint_follower']
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'autostart': True, 'node_names': lifecycle_nodes}],
        on_exit=Shutdown(reason='lifecycle_manager_navigation stopped')))

    if flag(cfg, cfg_path, 'rviz.start'):
        rviz_config = config_path(get(cfg, cfg_path, 'rviz.config'), 'rviz.config')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', rviz_config]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='nav2_sitl.yaml',
                              description='nav2 config: a file name in the package config folder, or a path'),
        OpaqueFunction(function=setup),
    ])
