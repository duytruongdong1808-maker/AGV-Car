from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    static_directory = LaunchConfiguration('static_directory')
    robot_mode = LaunchConfiguration('robot_mode')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument(
            'static_directory',
            default_value='',
            description='Directory containing the dashboard static client build.',
        ),
        DeclareLaunchArgument('robot_mode', default_value='simulation'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='vehicle_dashboard_gateway',
            executable='dashboard_gateway',
            name='vehicle_dashboard_gateway',
            output='screen',
            parameters=[{
                'static_directory': static_directory,
                'robot_mode': robot_mode,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
