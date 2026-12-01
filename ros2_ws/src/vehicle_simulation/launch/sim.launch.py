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
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, Substitution
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from vehicle_lidar.footprint_filter import footprint_parameters

MODEL_NAME = 'mecanum_vehicle'


class _QuotedPath(Substitution):
    """Keep a resolved path as one argument in a POSIX command string."""

    def __init__(self, path):
        super().__init__()
        self._path = path

    def perform(self, context):
        return shlex.quote(context.perform_substitution(self._path))


def generate_launch_description():
    sim_share = get_package_share_directory('vehicle_simulation')
    desc_share = get_package_share_directory('vehicle_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    robot_params_file = LaunchConfiguration('robot_params_file')

    args = [
        DeclareLaunchArgument(
            'robot_params_file',
            default_value=os.path.join(
                desc_share, 'config', 'robot', 'robot_params.yaml'
            ),
            description='Robot geometry YAML expanded into the xacro model.',
        ),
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
            _QuotedPath(PathJoinSubstitution([desc_share, 'urdf', 'vehicle.urdf.xacro'])),
            ' robot_params_file:=',
            _QuotedPath(robot_params_file),
        ]),
        value_type=str,
    )

    gz_launch = os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r ', _QuotedPath(world)]}.items(),
        condition=UnlessCondition(headless),
    )
    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r -s ', _QuotedPath(world)]}.items(),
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
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            # True chassis pose from Gazebo. The controller's /odom integrates
            # wheel rotation and cannot see slip, so it is not a valid
            # reference for motion tests.
            # OdometryPublisher honours <odom_topic> verbatim, so this is not
            # scoped under /model/<name>/.
            '/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        # Raw returns include the rear support bars; footprint_filter strips
        # them and owns /scan.
        remappings=[('/scan', '/scan_raw')],
        output='screen',
    )

    def footprint_filter(context):
        box = footprint_parameters(robot_params_file.perform(context))
        return [Node(
            package='vehicle_lidar',
            executable='footprint_filter',
            parameters=[dict(
                box,
                use_sim_time=use_sim_time,
                derive_scan_time_from_stamp=True,
            )],
            output='screen',
        )]

    simulated_odometry = Node(
        package='vehicle_simulation',
        executable='simulated_odometry',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_params_file': robot_params_file,
            'imu_max_age_s': 0.05,
            'sample_max_interval_s': 0.1,
            'imu_frame_id': 'imu_link',
        }],
        output='screen',
    )

    # Activate both controllers together so cold Gazebo launches cannot race
    # independent switch requests.
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            '--controller-manager-timeout', '60',
            '--switch-timeout', '60',
            '--activate-as-group',
            '--controller', 'joint_state_broadcaster',
            '--controller', 'mecanum_drive_controller',
            # Four-wheel controller odometry is diagnostic only. The
            # two-rear-encoder-plus-IMU node owns autonomy-facing /odom and /tf.
            '--controller-ros-args',
            '--ros-args -r ~/odometry:=/simulation/four_wheel_controller/odometry '
            '-r ~/tf_odometry:=/simulation/four_wheel_controller/tf',
        ],
        output='screen',
    )

    # Gazebo resolves package://vehicle_description/... mesh URIs through its
    # resource path, which must contain the install "share" directory.
    mesh_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share)
    )

    return LaunchDescription(args + [
        mesh_resource_path,
        gz_gui,
        gz_headless,
        robot_state_publisher,
        spawn,
        bridge,
        simulated_odometry,
        OpaqueFunction(function=footprint_filter),
        controllers,
    ])
