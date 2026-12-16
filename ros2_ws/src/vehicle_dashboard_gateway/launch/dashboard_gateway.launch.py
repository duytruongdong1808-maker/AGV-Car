from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gateway = Node(
        package='vehicle_dashboard_gateway',
        executable='dashboard_gateway',
        name='vehicle_dashboard_gateway',
        output='screen',
        parameters=[{
            'robot_mode': LaunchConfiguration('robot_mode'),
            'transport': LaunchConfiguration('transport'),
            'observe_only': ParameterValue(LaunchConfiguration('observe_only'), value_type=bool),
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool,
            ),
            'lidar_radar_url': LaunchConfiguration('lidar_radar_url'),
            'lidar_radar_token': LaunchConfiguration('lidar_radar_token'),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument('robot_mode', default_value='simulation'),
        DeclareLaunchArgument('transport', default_value='wifi'),
        DeclareLaunchArgument('observe_only', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # Robot mode only: local radar bridge that owns the LiDAR motor.
        DeclareLaunchArgument('lidar_radar_url', default_value=''),
        DeclareLaunchArgument('lidar_radar_token', default_value=''),
        gateway,
    ])
