from pathlib import Path
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from vehicle_lidar.footprint_filter import footprint_parameters


def _telemetry_and_rviz(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    url = value("telemetry_url").strip()
    xyz, rpy = value("lidar_xyz").split(), value("lidar_rpy").split()
    actions = []
    if xyz or rpy:
        if len(xyz) != 3 or len(rpy) != 3 or any(
            not math.isfinite(float(item)) for item in xyz + rpy
        ):
            raise ValueError("Provide measured lidar_xyz and lidar_rpy as three numbers each")
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="measured_lidar_mount", output="screen", arguments=[
                "--x", xyz[0], "--y", xyz[1], "--z", xyz[2],
                "--roll", rpy[0], "--pitch", rpy[1], "--yaw", rpy[2],
                "--frame-id", "base_footprint", "--child-frame-id", "lidar_link",
            ],
        ))
    share = Path(get_package_share_directory("vehicle_lidar"))
    box = footprint_parameters(str(share / "config" / "robot" / "robot_params_real.yaml"))
    if xyz:
        # base_footprint and base_link share x/y, so the measured mount wins.
        box.update(lidar_x=float(xyz[0]), lidar_y=float(xyz[1]), lidar_yaw=float(rpy[2]))
    actions.append(Node(
        package="vehicle_lidar", executable="footprint_filter", output="screen",
        parameters=[dict(box, use_sim_time=False)],
    ))
    if url:
        actions.append(Node(
            package="vehicle_lidar", executable="odom_node", output="screen",
            parameters=[{"telemetry_url": url, "use_sim_time": False,
                         "publish_tf": ParameterValue(LaunchConfiguration("odom_tf"), value_type=bool)}],
        ))
    else:
        actions.append(LogInfo(msg=(
            "[vehicle_lidar] /odom is disabled because telemetry_url is empty. "
            "Enable it with telemetry_url:=http://ORC_IP/status."
        )))
    config = "lidar_odom.rviz" if url else "lidar.rviz"
    actions.append(Node(
        package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", str(share / "rviz" / config)], parameters=[{"use_sim_time": False}],
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("host", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8769"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("telemetry_url", default_value="",
                             description="ORC /status URL enabling measured /odom, e.g. http://orc-k2.local/status"),
        DeclareLaunchArgument("odom_tf", default_value="true",
                             description="Publish odom -> base_footprint TF; disable if an estimator owns it"),
        DeclareLaunchArgument("lidar_xyz", default_value="",
                             description="Measured LiDAR xyz in metres relative to base_footprint; leave empty with existing mount TF"),
        DeclareLaunchArgument("lidar_rpy", default_value="",
                             description="Measured LiDAR roll pitch yaw in radians; supply together with lidar_xyz"),
        Node(package="vehicle_lidar", executable="scan_node", output="screen", parameters=[{
            "host": LaunchConfiguration("host"),
            "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
            "frame_id": "lidar_link", "use_sim_time": False,
        }], remappings=[("/scan", "/scan_raw")]),
        OpaqueFunction(function=_telemetry_and_rviz),
    ])
