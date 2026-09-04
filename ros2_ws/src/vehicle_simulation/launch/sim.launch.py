# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MODEL_NAME = 'mecanum_vehicle'


def generate_launch_description():
    sim_share = get_package_share_directory('vehicle_simulation')
    desc_share = get_package_share_directory('vehicle_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'world', default_value=os.path.join(sim_share, 'worlds', 'test_world.sdf')
        ),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run gz-sim server only, without the GUI.'
        ),
    ]

    # Command() defers xacro to launch time; os.popen() ran it while the launch
    # description was still being built, which swallowed xacro errors into an
    # empty string and silently spawned nothing.
    robot_description = ParameterValue(
        Command([
            'xacro ',
            PathJoinSubstitution([desc_share, 'urdf', 'vehicle.urdf.xacro']),
        ]),
        value_type=str,
    )

    gz_launch = os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
        condition=UnlessCondition(headless),
    )
    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r -s ', world]}.items(),
        condition=IfCondition(headless),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            'publish_frequency': 30.0,
        }],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', MODEL_NAME, '-x', '0', '-y', '-1'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # True chassis pose from Gazebo. The controller's /odom integrates
            # wheel rotation and cannot see slip, so it is not a valid
            # reference for motion tests.
            # OdometryPublisher honours <odom_topic> verbatim, so this is not
            # scoped under /model/<name>/.
            '/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # The spawners block on controller_manager rather than guessing at Gazebo
    # startup timing.
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'],
        output='screen',
    )

    mecanum_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'mecanum_drive_controller',
            '--controller-manager-timeout', '60',
            # Without the tf_odometry remap the controller publishes
            # odom -> base_footprint on its own private topic instead of /tf,
            # and every Nav2 costmap refuses to activate for want of that
            # transform. The motion test does not catch it: it reads Gazebo
            # ground truth, not TF.
            '--controller-ros-args',
            '--ros-args -r ~/odometry:=/odom -r ~/tf_odometry:=/tf',
        ],
        output='screen',
    )

    return LaunchDescription(args + [
        gz_gui,
        gz_headless,
        robot_state_publisher,
        spawn,
        bridge,
        joint_state_broadcaster,
        mecanum_drive_controller,
    ])
