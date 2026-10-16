from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("vehicle_lidar"))
    return LaunchDescription([
        DeclareLaunchArgument("host", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8769"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="vehicle_lidar", executable="scan_node", output="screen", parameters=[{
            "host": LaunchConfiguration("host"),
            "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
            "frame_id": "lidar_link", "use_sim_time": False,
        }]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", str(share / "rviz/lidar.rviz")], parameters=[{"use_sim_time": False}]),
    ])
