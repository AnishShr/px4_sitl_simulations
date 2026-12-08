from glob import glob

from setuptools import find_packages, setup

package_name = 'px4_offboard_tests'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/airsim', glob('config/airsim/*.json')),
        ('share/' + package_name + '/config/nav2', glob('config/nav2/*.yaml') + glob('config/nav2/*.rviz')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='PX4 Offboard tests: SITL, hover test, cmd_vel teleop, Nav2 goal following',
    license='MIT',
    entry_points={
        'console_scripts': [
            'hover_test = px4_offboard_tests.hover_test:main',
            'hover_and_move = px4_offboard_tests.hover_and_move:main',
            'rate_hover_test = px4_offboard_tests.rate_hover_test:main',
            'rate_teleop = px4_offboard_tests.rate_teleop:main',
            'rate_manual = px4_offboard_tests.rate_manual:main',
            'rate_keys = px4_offboard_tests.rate_keys:main',
            'twist_keys = px4_offboard_tests.twist_keys:main',
            'vel_to_rates = px4_offboard_tests.vel_to_rates:main',
            'teleop = px4_offboard_tests.teleop:main',
            'px4_tf = px4_offboard_tests.px4_tf:main',
            'free_map = px4_offboard_tests.free_map:main',
            'stereo_imu_check = px4_offboard_tests.stereo_imu_check:main',
            'carla_d435i = px4_offboard_tests.carla_d435i:main',
            'sim_bag_to_gt = px4_offboard_tests.sim_bag_to_gt:main',
            'sim_vio_compare = px4_offboard_tests.sim_vio_compare:main',
            'waypoint_mission = px4_offboard_tests.waypoint_mission:main',
        ],
    },
)
