import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from vehicle_lidar.footprint_filter import footprint_parameters
import yaml


def _profile_clearance(robot_params_path: str, nav2_params_path: str) -> float:
    with Path(robot_params_path).expanduser().open(encoding='utf-8') as stream:
        robot = yaml.safe_load(stream)
    with Path(nav2_params_path).expanduser().open(encoding='utf-8') as stream:
        nav2 = yaml.safe_load(stream)
    try:
        local = nav2['local_costmap']['local_costmap']['ros__parameters']
        global_ = nav2['global_costmap']['global_costmap']['ros__parameters']
        padding = max(float(local['footprint_padding']), float(global_['footprint_padding']))
        tolerance = float(
            nav2['controller_server']['ros__parameters']
            ['general_goal_checker']['xy_goal_tolerance']
        )
        half_length = float(robot['footprint_half_length'])
        half_width = float(robot['footprint_half_width'])
    except (KeyError, TypeError, ValueError) as error:
        message = f'cannot calculate exploration clearance from profiles: {error}'
        raise ValueError(message) from error
    values = (padding, tolerance, half_length, half_width)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('exploration clearance profile values must be finite')
    if padding < 0.0 or tolerance < 0.0 or half_length <= 0.0 or half_width <= 0.0:
        raise ValueError('exploration clearance profile values are outside their valid range')
    return math.hypot(half_length, half_width) + math.sqrt(2.0) * padding + tolerance


def _profile_start_footprint(robot_params_path: str) -> tuple[float, float]:
    """Return the active LiDAR self-return filter box dimensions."""
    box = footprint_parameters(
        str(Path(robot_params_path).expanduser()),
    )
    half_length, half_width = box['half_length'], box['half_width']
    if (
        not math.isfinite(half_length)
        or not math.isfinite(half_width)
        or half_length <= 0.0
        or half_width <= 0.0
    ):
        raise ValueError(
            'start footprint dimensions must be finite and positive'
        )
    return half_length, half_width


def _dashboard_gateway(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    explore_value = value('explore_enabled').strip().lower()
    if explore_value not in {'true', 'false'}:
        raise ValueError("explore_enabled must be 'true' or 'false'")
    explore_enabled = explore_value == 'true'
    auto_save_value = value('explore_auto_save_on_complete').strip().lower()
    if auto_save_value not in {'true', 'false'}:
        raise ValueError("explore_auto_save_on_complete must be 'true' or 'false'")
    auto_save_on_complete = auto_save_value == 'true'
    return_home_value = value('explore_return_home_on_complete').strip().lower()
    if return_home_value not in {'true', 'false'}:
        raise ValueError("explore_return_home_on_complete must be 'true' or 'false'")
    return_home_on_complete = return_home_value == 'true'
    if return_home_on_complete and not explore_enabled:
        raise ValueError(
            'automatic Return Home on completion requires exploration enabled'
        )
    navigation_share = Path(get_package_share_directory('vehicle_navigation'))
    start_footprint = _profile_start_footprint(value('robot_params_file'))
    behavior_tree = value('explore_behavior_tree').strip() or str(
        navigation_share / 'config' / 'exploration_nav.xml'
    )
    return_home_behavior_tree = str(
        navigation_share / 'config' / 'return_home_nav.xml'
    )
    if return_home_on_complete and not Path(return_home_behavior_tree).is_file():
        raise ValueError(
            'automatic Return Home requires an installed known-space behavior tree'
        )
    clearance_value = value('explore_clearance_m').strip()
    clearance = (
        float(clearance_value)
        if clearance_value else _profile_clearance(
            value('robot_params_file'), value('nav2_params_file'),
        )
    )
    if not math.isfinite(clearance) or clearance < 0.0:
        raise ValueError('explore_clearance_m must be finite and nonnegative')
    if explore_enabled and (clearance <= 0.0 or not Path(behavior_tree).is_file()):
        raise ValueError(
            'exploration requires positive clearance and an installed behavior tree'
        )
    runtime_mode_manager_value = value('runtime_mode_manager_enabled').strip().lower()
    if runtime_mode_manager_value not in {'true', 'false'}:
        raise ValueError("runtime_mode_manager_enabled must be 'true' or 'false'")
    runtime_topology_sim_value = value('runtime_topology_sim').strip().lower()
    runtime_topology_use_sim_time_value = value(
        'runtime_topology_use_sim_time',
    ).strip().lower()
    if runtime_topology_sim_value not in {'true', 'false'}:
        raise ValueError("runtime_topology_sim must be 'true' or 'false'")
    if runtime_topology_use_sim_time_value not in {'true', 'false'}:
        raise ValueError("runtime_topology_use_sim_time must be 'true' or 'false'")
    runtime_timeout = float(value('runtime_topology_readiness_timeout'))
    if not math.isfinite(runtime_timeout) or runtime_timeout <= 0.0:
        raise ValueError('runtime_topology_readiness_timeout must be positive and finite')
    motion_model = value('runtime_topology_nav_motion_model').strip()
    if motion_model not in {'default', 'Omni', 'DiffDrive'}:
        raise ValueError('runtime_topology_nav_motion_model is unsupported')

    node = Node(
        package='vehicle_dashboard_gateway',
        executable='dashboard_gateway',
        name='vehicle_dashboard_gateway',
        output='screen',
        parameters=[{
            'static_directory': LaunchConfiguration('static_directory'),
            'robot_mode': LaunchConfiguration('robot_mode'),
            'terminal_obstacle_stop': ParameterValue(
                LaunchConfiguration('terminal_obstacle_stop', default='false'),
                value_type=bool,
            ),
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool,
            ),
            'lidar_radar_url': LaunchConfiguration('lidar_radar_url'),
            'lidar_radar_token': LaunchConfiguration('lidar_radar_token'),
            'maps_directory': ParameterValue(
                LaunchConfiguration('maps_directory'), value_type=str,
            ),
            'explore_enabled': explore_enabled,
            'explore_auto_save_on_complete': auto_save_on_complete,
            'explore_return_home_on_complete': return_home_on_complete,
            'explore_behavior_tree': behavior_tree,
            'return_home_behavior_tree': return_home_behavior_tree,
            'explore_clearance_m': clearance,
            'explore_start_footprint_half_length_m': start_footprint[0],
            'explore_start_footprint_half_width_m': start_footprint[1],
            'runtime_mode_manager_enabled': runtime_mode_manager_value == 'true',
            'runtime_topology_sim': runtime_topology_sim_value == 'true',
            'runtime_topology_use_sim_time': runtime_topology_use_sim_time_value == 'true',
            'runtime_topology_readiness_timeout': runtime_timeout,
            'runtime_topology_nav_motion_model': motion_model,
        }],
    )
    return [node]


def generate_launch_description():
    navigation_share = get_package_share_directory('vehicle_navigation')
    description_share = get_package_share_directory('vehicle_description')
    return LaunchDescription([
        DeclareLaunchArgument(
            'static_directory',
            default_value='',
            description='Directory containing the dashboard static client build.',
        ),
        DeclareLaunchArgument('terminal_obstacle_stop', default_value='false'),
        DeclareLaunchArgument('robot_mode', default_value='simulation'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # Robot mode only: local radar bridge that owns the LiDAR motor.
        DeclareLaunchArgument('lidar_radar_url', default_value=''),
        DeclareLaunchArgument('lidar_radar_token', default_value=''),
        DeclareLaunchArgument('maps_directory', default_value='~/maps'),
        DeclareLaunchArgument('explore_enabled', default_value='false'),
        DeclareLaunchArgument(
            'explore_auto_save_on_complete', default_value='false',
            description='Save the occupancy map and SLAM pose graph after exploration completes.',
        ),
        DeclareLaunchArgument(
            'explore_return_home_on_complete', default_value='false',
            description='Request real-robot Return Home after a safe planned route check.',
        ),
        DeclareLaunchArgument(
            'explore_behavior_tree',
            default_value=os.path.join(navigation_share, 'config', 'exploration_nav.xml'),
        ),
        DeclareLaunchArgument('explore_clearance_m', default_value=''),
        DeclareLaunchArgument('runtime_mode_manager_enabled', default_value='false'),
        DeclareLaunchArgument('runtime_topology_sim', default_value='true'),
        DeclareLaunchArgument('runtime_topology_use_sim_time', default_value='true'),
        DeclareLaunchArgument('runtime_topology_readiness_timeout', default_value='60.0'),
        DeclareLaunchArgument('runtime_topology_nav_motion_model', default_value='default'),
        DeclareLaunchArgument(
            'robot_params_file',
            default_value=os.path.join(
                description_share, 'config', 'robot', 'robot_params.yaml',
            ),
        ),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(navigation_share, 'config', 'nav2_mecanum.yaml'),
        ),
        OpaqueFunction(function=_dashboard_gateway),
    ])
