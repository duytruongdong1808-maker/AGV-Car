from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    static_directory = LaunchConfiguration('static_directory')
    robot_mode = LaunchConfiguration('robot_mode')
    use_sim_time = LaunchConfiguration('use_sim_time')
    lidar_radar_url = LaunchConfiguration('lidar_radar_url')
    lidar_radar_token = LaunchConfiguration('lidar_radar_token')
    maps_directory = LaunchConfiguration('maps_directory')
    return LaunchDescription([
        DeclareLaunchArgument(
            'static_directory',
            default_value='',
            description='Directory containing the dashboard static client build.',
        ),
        DeclareLaunchArgument('robot_mode', default_value='simulation'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # Robot mode only: local radar bridge that owns the LiDAR motor.
        DeclareLaunchArgument('lidar_radar_url', default_value=''),
        DeclareLaunchArgument('lidar_radar_token', default_value=''),
        DeclareLaunchArgument('maps_directory', default_value='~/maps'),
        Node(
            package='vehicle_dashboard_gateway',
            executable='dashboard_gateway',
            name='vehicle_dashboard_gateway',
            output='screen',
            parameters=[{
                'static_directory': static_directory,
                'robot_mode': robot_mode,
                'use_sim_time': use_sim_time,
                'lidar_radar_url': lidar_radar_url,
                'lidar_radar_token': lidar_radar_token,
                'maps_directory': ParameterValue(maps_directory, value_type=str),
            }],
        ),
    ])
