"""Nav2 processes used by navigation_fixed_path.xml on the real robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    servers = {
        'controller_server': ('nav2_controller', 'controller_server'),
        'planner_server': ('nav2_planner', 'planner_server'),
        'velocity_smoother': ('vehicle_navigation', 'guarded_velocity_smoother'),
        'collision_monitor': ('vehicle_navigation', 'guarded_collision_monitor'),
        'bt_navigator': ('nav2_bt_navigator', 'bt_navigator'),
    }
    remaps = {
        'controller_server': [('cmd_vel', 'cmd_vel_nav')],
        'velocity_smoother': [('cmd_vel', '/robot/nav2/controller_verified')],
        'bt_navigator': [('navigate_to_pose', '/robot/nav2/navigate_to_pose'),
                         ('goal_pose', '/robot/nav2/goal_pose')],
    }
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('autostart', default_value='true'),
        *[
            Node(package=package, executable=executable, name=name, output='screen',
                 parameters=[LaunchConfiguration('params_file')],
                 remappings=remaps.get(name, []))
            for name, (package, executable) in servers.items()
        ],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', parameters=[{
                 'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
                 'node_names': list(servers),
             }]),
    ])
