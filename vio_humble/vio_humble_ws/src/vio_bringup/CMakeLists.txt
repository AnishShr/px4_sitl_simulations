cmake_minimum_required(VERSION 3.8)
project(vio_bringup NONE)

find_package(ament_cmake REQUIRED)

# Python scripts as executables (ros2 run vio_bringup <script>.py); they import each other from this folder
install(PROGRAMS
  scripts/bag_tools.py
  scripts/humble_metadata.py
  scripts/realsense_to_vins.py
  scripts/openvins_config.py
  scripts/vio_ros.py
  scripts/record_poses.py
  scripts/live_plot.py
  scripts/play_when_subscribed.py
  scripts/export_letnet2_onnx.py
  scripts/letnet_view.py
  scripts/plot_compare.py
  scripts/carla_to_ros2.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config patches DESTINATION share/${PROJECT_NAME})

ament_package()
