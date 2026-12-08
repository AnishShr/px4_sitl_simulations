"""LET-NET2's output on a bag, next to the bag's image (scripts/letnet_view.py; it reads the bag itself, nothing is
played on ROS):
  ros2 launch vio_bringup letnet_view.launch.py                         config/letnet_view.yaml (installed copy)
  ros2 launch vio_bringup letnet_view.launch.py config:=/root/vio_humble_ws/src/vio_bringup/config/letnet_view.yaml
  ... dry_run:=true    check the config, bag and model, no window
The YAML says which bag, topic and model, GPU or CPU, the start, duration and speed, and an optional video. The
installed copy changes only with colcon build; to edit it without a rebuild, give the source one as config.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration


def setup(context):
    config = LaunchConfiguration("config").perform(context)
    dry_run = LaunchConfiguration("dry_run").perform(context).lower() in ("1", "true")
    if not os.path.isfile(config):
        raise RuntimeError("config %s not found" % config)
    script = os.path.join(get_package_prefix("vio_bringup"), "lib", "vio_bringup", "letnet_view.py")
    # A process, not a Node: the script takes plain arguments (a Node would add --ros-args)
    return [ExecuteProcess(cmd=["python3", script, config] + (["-n"] if dry_run else []), name="letnet_view",
                           output="screen", emulate_tty=True, on_exit=Shutdown(reason="letnet_view has ended"),
                           # GTK's accessibility bus isn't in the container: no "Couldn't connect" warning
                           additional_env={"NO_AT_BRIDGE": "1"})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=os.path.join(
            get_package_share_directory("vio_bringup"), "config", "letnet_view.yaml"),
            description="letnet_view.py's YAML"),
        DeclareLaunchArgument("dry_run", default_value="false", description="true: check only, no window"),
        OpaqueFunction(function=setup),
    ])
