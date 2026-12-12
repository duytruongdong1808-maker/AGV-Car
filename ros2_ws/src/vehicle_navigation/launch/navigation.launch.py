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
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from nav2_common.launch import RewrittenYaml
import yaml


# Real-robot Nav2 limits match the firmware PS4/remote envelope
# (hardware_map.h kRemoteMax*). The wheels run open loop at
# duty = speed / 0.35 m/s, and 0.10 m/s (~29 % duty) is below motor stiction:
# the wheels only buzz. MPPI sampling noise scales with the limits.
REAL_MAX_LINEAR_MPS = 0.35
REAL_MAX_YAW_RADPS = 1.20
REAL_PROGRESS_RADIUS_M = 0.08  # progress distance (m); time window is in YAML


# Fixed-path tracking settings for the Regulated Pure Pursuit controller.
def _set_fixed_path_follower(params):
    """Follow the given path, failing rather than sampling a different route."""
    controller = params['controller_server']['ros__parameters']
    controller['failure_tolerance'] = 0.0
    controller['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': 0.3,  # nominal cruise speed (m/s)
        'lookahead_dist': 0.35,  # path tracking lookahead (m)
        'min_approach_linear_velocity': 0.11,  # near-goal floor when motion is allowed (m/s)
        'regulated_linear_scaling_min_speed': 0.11,  # curvature regulation floor (m/s)
        'rotate_to_heading_angular_vel': 0.55,  # in-place heading rate (rad/s)
        'max_angular_accel': 1.50,  # angular acceleration limit (rad/s^2)
        'use_rotate_to_heading': True,
        'allow_reversing': False,
        'use_collision_detection': True,
        'max_allowed_time_to_collision_up_to_carrot': 1.5,  # collision projection (s)
    }
    params['planner_server']['ros__parameters']['GridBased'].update(
        allow_unknown=False, tolerance=0.15,
    )


def _load_robot_params(path: Path) -> dict[str, float]:
    params = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(params, dict):
        raise ValueError(f'{path} must contain a flat robot parameter mapping')
    return params


def _format_footprint(params: dict[str, float]) -> str:
    half_length = params['footprint_half_length']
    half_width = params['footprint_half_width']
    return (
        f'[[{half_length}, {half_width}], '
        f'[{half_length}, {-half_width}], '
        f'[{-half_length}, {-half_width}], '
        f'[{-half_length}, {half_width}]]'
    )


def _format_stop_box(params: dict[str, float], margin: float = 0.05) -> str:
    return _format_footprint({
        'footprint_half_length': round(params['footprint_half_length'] + margin, 3),
        'footprint_half_width': round(params['footprint_half_width'] + margin, 3),
    })


_NAV2_USE_SIM_TIME_PATHS = (
    'amcl.ros__parameters.use_sim_time',
    'map_server.ros__parameters.use_sim_time',
    'controller_server.ros__parameters.use_sim_time',
    'local_costmap.local_costmap.ros__parameters.use_sim_time',
    'global_costmap.global_costmap.ros__parameters.use_sim_time',
    'planner_server.ros__parameters.use_sim_time',
    'smoother_server.ros__parameters.use_sim_time',
    'behavior_server.ros__parameters.use_sim_time',
    'bt_navigator.ros__parameters.use_sim_time',
    'waypoint_follower.ros__parameters.use_sim_time',
    'velocity_smoother.ros__parameters.use_sim_time',
    'collision_monitor.ros__parameters.use_sim_time',
    'route_server.ros__parameters.use_sim_time',
    'docking_server.ros__parameters.use_sim_time',
)


def _nav2_use_sim_time_rewrites(use_sim_time) -> dict:
    # Full paths are intentional: RewrittenYaml can add a missing parameter
    # only when the path identifies a concrete ros__parameters mapping. This
    # keeps the source YAML free of a misleading simulation-only default.
    return {
        path: use_sim_time for path in _NAV2_USE_SIM_TIME_PATHS
    }


def _nav2_param_rewrites(use_sim_time, footprint: str, params: dict[str, float],
                         slam: bool = True) -> dict:
    rewrites = _nav2_use_sim_time_rewrites(use_sim_time)
    rewrites.update({
        'local_costmap.local_costmap.ros__parameters.footprint': footprint,
        'global_costmap.global_costmap.ros__parameters.footprint': footprint,
        'collision_monitor.ros__parameters.PolygonStop.points': _format_stop_box(params),
        'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': os.path.join(
            get_package_share_directory('vehicle_navigation'), 'config',
            'navigation_no_recovery.xml',
        ),
    })
    rewrites.update(_global_costmap_rewrites(slam))
    return rewrites


def _global_costmap_rewrites(slam: bool) -> dict:
    # The YAML default rolls a window with the robot, which SLAM needs: the
    # first map can exclude base_footprint. A window is centred on the robot,
    # so it cannot plan a route that leaves it. With a saved map (AMCL), size
    # the costmap to that map so any reachable goal can be planned.
    if slam:
        return {}
    return {'global_costmap.global_costmap.ros__parameters.rolling_window': 'false'}


class _RealNav2Params(RewrittenYaml):
    """Preserve array types when configuring the real robot."""

    def __init__(self, *, explore_enabled: bool = False, fixed_path: bool = False, **kwargs):
        super().__init__(**kwargs)
        self._explore_enabled = explore_enabled
        self._fixed_path = fixed_path

    def substitute_params(self, params, rewrites):
        """Apply scalar rewrites and set real-robot array parameters."""
        super().substitute_params(params, rewrites)
        if self._explore_enabled:
            _enable_exploration_planner(params)
        params['velocity_smoother']['ros__parameters'].update({
            'max_velocity': [REAL_MAX_LINEAR_MPS, REAL_MAX_LINEAR_MPS, REAL_MAX_YAW_RADPS],
            'min_velocity': [-REAL_MAX_LINEAR_MPS, -REAL_MAX_LINEAR_MPS, -REAL_MAX_YAW_RADPS],
            'max_accel': [0.50, 0.50, 1.50],
            'max_decel': [-0.50, -0.50, -1.50],
        })
        params['bt_navigator']['ros__parameters']['navigators'] = ['navigate_to_pose']

        if self._fixed_path:
            _set_fixed_path_follower(params)


class _FixedPathNav2Params(RewrittenYaml):
    """Use the same fixed-path behavior in non-hardware tests."""

    def substitute_params(self, params, rewrites):
        super().substitute_params(params, rewrites)
        _set_fixed_path_follower(params)


class _SimNav2Params(RewrittenYaml):
    """Apply the selected simulation kinematics to both velocity nodes."""

    def __init__(self, motion_model, *, explore_enabled: bool = False, **kwargs):
        super().__init__(**kwargs)
        self._motion_model = motion_model
        self._explore_enabled = explore_enabled

    def substitute_params(self, params, rewrites):
        """Keep velocity lists typed as ROS double arrays."""
        super().substitute_params(params, rewrites)
        if self._explore_enabled:
            _enable_exploration_planner(params)
        lateral_limit = 0.25 if self._motion_model == 'Omni' else 0.0
        controller = params['controller_server']['ros__parameters']['FollowPath']
        controller.update(motion_model=self._motion_model, vy_max=lateral_limit)
        smoother = params['velocity_smoother']['ros__parameters']
        smoother['max_velocity'][1] = lateral_limit
        smoother['min_velocity'][1] = -lateral_limit


class _ExplorationNav2Params(RewrittenYaml):
    """Preserve the planner plugin ID array in an exploration launch."""

    def substitute_params(self, params, rewrites):
        super().substitute_params(params, rewrites)
        _enable_exploration_planner(params)


def _enable_exploration_planner(params):
    planner_parameters = params['planner_server']['ros__parameters']
    planner_plugins = planner_parameters['planner_plugins']
    if 'ExploreGridBased' not in planner_plugins:
        planner_plugins.append('ExploreGridBased')


def _real_robot_rewrites() -> dict:
    controller = 'controller_server.ros__parameters'
    behavior = 'behavior_server.ros__parameters'
    monitor = 'collision_monitor.ros__parameters'
    return {
        f'{controller}.FollowPath.motion_model': 'Omni',
        f'{controller}.FollowPath.vx_max': str(REAL_MAX_LINEAR_MPS),
        f'{controller}.FollowPath.vx_min': str(-REAL_MAX_LINEAR_MPS),
        f'{controller}.FollowPath.vy_max': str(REAL_MAX_LINEAR_MPS),
        f'{controller}.FollowPath.wz_max': str(REAL_MAX_YAW_RADPS),
        f'{controller}.FollowPath.vx_std': '0.175',
        f'{controller}.FollowPath.vy_std': '0.175',
        f'{controller}.FollowPath.wz_std': '0.40',
        f'{controller}.progress_checker.required_movement_radius': str(REAL_PROGRESS_RADIUS_M),
        f'{behavior}.max_rotational_vel': str(REAL_MAX_YAW_RADPS),
        f'{behavior}.min_rotational_vel': '0.10',
        f'{behavior}.rotational_acc_lim': '1.50',
        f'{monitor}.cmd_vel_in_topic': '/robot/nav2/cmd_vel_limited',
        f'{monitor}.enable_stamped_cmd_vel': 'false',
        'bt_navigator.ros__parameters.navigate_to_pose.plugin':
            'nav2_bt_navigator::NavigateToPoseNavigator',
        'docking_server.ros__parameters.base_frame': 'base_footprint',
        'docking_server.ros__parameters.controller.v_linear_min': '0.05',
        'docking_server.ros__parameters.controller.v_linear_max': '0.10',
    }


def _navigation_actions(context):
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')

    real_robot = IfCondition(LaunchConfiguration('real_robot')).evaluate(context)
    robot_params_path = Path(LaunchConfiguration('robot_params_file').perform(context))
    params = _load_robot_params(robot_params_path)
    footprint = _format_footprint(params)
    slam = context.launch_configurations.get('slam', 'true').strip().lower() != 'false'
    explore_value = context.launch_configurations.get('explore', 'false').strip().lower()
    if explore_value not in {'true', 'false'}:
        raise ValueError("explore must be 'true' or 'false'")
    explore_enabled = explore_value == 'true'
    if explore_enabled and not slam:
        raise ValueError('explore:=true requires slam:=true mapping mode')
    fixed_path_value = context.launch_configurations.get('fixed_path', 'false').strip().lower()
    if fixed_path_value not in {'true', 'false'}:
        raise ValueError("fixed_path must be 'true' or 'false'")
    fixed_path = fixed_path_value == 'true'
    if fixed_path and explore_enabled:
        raise ValueError('fixed_path mode does not support exploration')
    rewrites = _nav2_param_rewrites(use_sim_time, footprint, params, slam)
    if real_robot:
        rewrites.update(_real_robot_rewrites())
    if fixed_path:
        rewrites['bt_navigator.ros__parameters.default_nav_to_pose_bt_xml'] = os.path.join(
            get_package_share_directory('vehicle_navigation'), 'config',
            'navigation_fixed_path.xml',
        )
    # ROS parameter YAML has no include/import mechanism. Rewrite the two
    # costmap placeholders and stop box, and inject use_sim_time into every known Nav2
    # parameter tree while preserving the caller's selected params file.
    rewrite_options = {
        'source_file': params_file,
        'param_rewrites': rewrites,
        'convert_types': True,
    }
    motion_model = context.launch_configurations.get('nav_motion_model', 'default')
    if real_robot:
        configured_params = _RealNav2Params(
            explore_enabled=explore_enabled, fixed_path=fixed_path,
            **rewrite_options,
        )
    elif fixed_path:
        configured_params = _FixedPathNav2Params(**rewrite_options)
    elif motion_model == 'default':
        configured_params = (
            _ExplorationNav2Params(**rewrite_options)
            if explore_enabled else RewrittenYaml(**rewrite_options)
        )
    else:
        configured_params = _SimNav2Params(
            motion_model,
            explore_enabled=explore_enabled,
            **rewrite_options,
        )

    # navigation_launch.py, not bringup_launch.py: the latter also starts
    # map_server and amcl, and amcl would fight slam_toolbox for map -> odom.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('vehicle_navigation'), 'launch',
                         'guarded_navigation_launch.py') if real_robot and fixed_path
            else os.path.join(nav2_bringup_share, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'autostart': autostart,
            # non-composed is easier to debug, and this robot is small enough
            # that the extra processes cost nothing
            'use_composition': 'False',
        }.items(),
    )

    if real_robot:
        remaps = [
            SetRemap(src='bt_navigator:navigate_to_pose', dst='/robot/nav2/navigate_to_pose'),
            SetRemap(src='bt_navigator:goal_pose', dst='/robot/nav2/goal_pose'),
            SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'),
        ]
        if fixed_path:
            remaps.append(SetRemap(src='velocity_smoother:cmd_vel', dst='/robot/nav2/controller_verified'))
        return [GroupAction([*remaps, nav2])]
    return [nav2]


def generate_launch_description():
    """Generate the Nav2 navigation launch description."""
    pkg_share = get_package_share_directory('vehicle_navigation')
    description_share = get_package_share_directory('vehicle_description')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav2_mecanum.yaml'),
        ),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='Load the known-space frontier planner for supervised exploration.',
        ),
        DeclareLaunchArgument('fixed_path', default_value='false',
                              description='Plan once and abort if the tracked path is blocked.'),
        DeclareLaunchArgument('real_robot', default_value='false'),
        DeclareLaunchArgument(
            'nav_motion_model',
            default_value='default',
            choices=['default', 'Omni', 'DiffDrive'],
            description='Override the Nav2 motion model and lateral limits in simulation.',
        ),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='false when a saved map is localized with AMCL',
        ),
        DeclareLaunchArgument(
            'robot_params_file',
            default_value=os.path.join(description_share, 'config', 'robot', 'robot_params.yaml'),
        ),
        OpaqueFunction(function=_navigation_actions),
    ])
