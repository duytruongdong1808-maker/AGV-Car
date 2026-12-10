"""Isolated Gazebo stack with the real navigation supervisor and no drive bridge."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    if (os.environ.get('ROS_DOMAIN_ID') != '188'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or not os.environ.get('GZ_PARTITION', '').startswith('agv_smoother_restart_')):
        raise RuntimeError('smoother restart fixture requires isolated Gazebo')
    bringup = Path(get_package_share_directory('vehicle_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('world'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch' / 'bringup.launch.py')),
            launch_arguments={
                'sim': 'true', 'slam': 'true', 'nav2': 'true', 'fixed_path': 'true',
                'headless': 'true', 'rviz': 'false', 'world': LaunchConfiguration('world'),
                'readiness_timeout': '150.0',
            }.items(),
        ),
        Node(package='vehicle_robot_link', executable='nav_supervisor', output='screen',
             parameters=[{'use_sim_time': True, 'nav2': True, 'localization_mode': 'slam'}]),
    ])
