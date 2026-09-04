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
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


_SLAM_USE_SIM_TIME_PATHS = (
    'slam_toolbox.ros__parameters.use_sim_time',
)


def _slam_param_rewrites(use_sim_time) -> dict:
    # The source YAML deliberately has no simulation default. The explicit
    # ros__parameters path lets RewrittenYaml add a typed value at launch time
    # without touching unrelated parameters in a caller-supplied file.
    return {
        path: use_sim_time for path in _SLAM_USE_SIM_TIME_PATHS
    }


def generate_launch_description():
    pkg_share = get_package_share_directory('vehicle_localization')
    slam_share = get_package_share_directory('slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('slam_params_file')

    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites=_slam_param_rewrites(use_sim_time),
        convert_types=True,
    )

    # async_slam_toolbox_node is a LifecycleNode: started on its own it sits in
    # the unconfigured state forever, publishing no map and no map -> odom, and
    # every Nav2 costmap then fails to activate. The stock launch file carries
    # the configure and activate events, so it is reused rather than reimplemented.
    #
    # use_lifecycle_manager is false so those events fire here; Nav2 is brought
    # up separately and does not manage this node.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': configured_params,
            'use_lifecycle_manager': 'false',
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_share, 'config', 'slam.yaml'),
        ),
        slam,
    ])
