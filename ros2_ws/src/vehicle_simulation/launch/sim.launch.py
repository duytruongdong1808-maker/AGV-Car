from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    sim = get_package_share_directory('vehicle_simulation'); desc = get_package_share_directory('vehicle_description')
    robot = os.popen('xacro ' + os.path.join(desc, 'urdf', 'vehicle.urdf.xacro')).read()
    gz = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')), launch_arguments={'gz_args': '-r ' + os.path.join(sim, 'worlds', 'test_world.sdf')}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': robot, 'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create', arguments=['-topic', 'robot_description', '-name', 'mecanum_vehicle', '-x', '0', '-y', '-1'])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'])
    # spawner waits for controller_manager instead of relying on Gazebo timing.
    js = Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'])
    mc = Node(package='controller_manager', executable='spawner', arguments=['mecanum_drive_controller', '--controller-manager-timeout', '60', '--controller-ros-args', '--ros-args -r ~/odometry:=/odom'])
    return LaunchDescription([gz, rsp, spawn, bridge, js, mc])
