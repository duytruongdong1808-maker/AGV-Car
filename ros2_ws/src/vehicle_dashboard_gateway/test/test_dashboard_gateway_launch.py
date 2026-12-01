import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]


def _module():
    path = REPO_ROOT / 'ros2_ws/src/vehicle_dashboard_gateway/launch/dashboard_gateway.launch.py'
    spec = importlib.util.spec_from_file_location('dashboard_gateway_launch_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_scan_tf_wait_has_a_separate_callback_group_and_worker():
    gateway = (
        REPO_ROOT
        / 'ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py'
    ).read_text(encoding='utf-8')

    assert 'self._scan_callback_group = MutuallyExclusiveCallbackGroup()' in gateway
    assert 'callback_group=self._scan_callback_group' in gateway
    assert 'MultiThreadedExecutor(num_threads=3)' in gateway


def test_gateway_exploration_parameters_use_selected_profile_and_installed_tree():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    pytest.importorskip('ament_index_python.packages')
    from launch import LaunchContext

    module = _module()
    context = LaunchContext()
    context.launch_configurations.update({
        'static_directory': '/dashboard/dist',
        'robot_mode': 'simulation',
        'use_sim_time': 'true',
        'lidar_radar_url': '',
        'lidar_radar_token': '',
        'maps_directory': '~/maps',
        'explore_enabled': 'true',
        'explore_behavior_tree': '',
        'explore_clearance_m': '',
        'explore_auto_save_on_complete': 'true',
        'explore_return_home_on_complete': 'false',
        'runtime_mode_manager_enabled': 'true',
        'runtime_topology_sim': 'true',
        'runtime_topology_use_sim_time': 'true',
        'runtime_topology_readiness_timeout': '75.0',
        'runtime_topology_nav_motion_model': 'Omni',
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params.yaml'),
        'nav2_params_file': str(
            REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'
        ),
    })
    node = SimpleNamespace()
    nav_share = REPO_ROOT / 'ros2_ws/src/vehicle_navigation'
    with patch.object(
        module, 'Node', create=True,
        side_effect=lambda **kwargs: setattr(node, 'kwargs', kwargs),
    ), patch.object(
        module, 'get_package_share_directory', create=True, return_value=str(nav_share),
    ):
        module._dashboard_gateway(context)

    params = node.kwargs['parameters'][0]
    nav_params = yaml.safe_load(
        Path(context.launch_configurations['nav2_params_file']).read_text(encoding='utf-8')
    )
    local_costmap = nav_params['local_costmap']['local_costmap']['ros__parameters']
    global_costmap = nav_params['global_costmap']['global_costmap']['ros__parameters']
    assert local_costmap['footprint_padding'] == global_costmap['footprint_padding']
    robot_params_file = context.launch_configurations['robot_params_file']
    start_footprint = module.footprint_parameters(robot_params_file)
    robot_profile = yaml.safe_load(
        Path(robot_params_file).read_text(encoding='utf-8')
    )
    half_length = float(robot_profile['footprint_half_length'])
    half_width = float(robot_profile['footprint_half_width'])
    tolerance = nav_params['controller_server']['ros__parameters']
    tolerance = tolerance['general_goal_checker']['xy_goal_tolerance']
    expected_clearance = (half_length ** 2 + half_width ** 2) ** 0.5
    expected_clearance += 2 ** 0.5 * local_costmap['footprint_padding'] + tolerance

    assert params['explore_enabled'] is True
    assert params['explore_auto_save_on_complete'] is True
    assert params['explore_return_home_on_complete'] is False
    assert params['explore_behavior_tree'] == str(nav_share / 'config/exploration_nav.xml')
    assert params['return_home_behavior_tree'] == str(
        nav_share / 'config/return_home_nav.xml'
    )
    assert isinstance(params['explore_clearance_m'], float)
    assert params['explore_clearance_m'] == pytest.approx(expected_clearance)
    assert params['explore_start_footprint_half_length_m'] == pytest.approx(
        start_footprint['half_length'],
    )
    assert params['explore_start_footprint_half_width_m'] == pytest.approx(
        start_footprint['half_width'],
    )
    assert params['runtime_mode_manager_enabled'] is True
    assert params['runtime_topology_sim'] is True
    assert params['runtime_topology_use_sim_time'] is True
    assert params['runtime_topology_readiness_timeout'] == pytest.approx(75.0)
    assert params['runtime_topology_nav_motion_model'] == 'Omni'


def test_auto_return_home_can_be_enabled_in_simulation_mode():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    pytest.importorskip('ament_index_python.packages')
    from launch import LaunchContext

    module = _module()
    context = LaunchContext()
    context.launch_configurations.update({
        'static_directory': '',
        'robot_mode': 'simulation',
        'use_sim_time': 'true',
        'lidar_radar_url': '',
        'lidar_radar_token': '',
        'maps_directory': '~/maps',
        'explore_enabled': 'true',
        'explore_behavior_tree': '',
        'explore_clearance_m': '',
        'explore_auto_save_on_complete': 'false',
        'explore_return_home_on_complete': 'true',
        'runtime_mode_manager_enabled': 'false',
        'runtime_topology_sim': 'true',
        'runtime_topology_use_sim_time': 'true',
        'runtime_topology_readiness_timeout': '60.0',
        'runtime_topology_nav_motion_model': 'default',
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params.yaml'),
        'nav2_params_file': str(
            REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'
        ),
    })
    node = SimpleNamespace()
    navigation_share = REPO_ROOT / 'ros2_ws/src/vehicle_navigation'
    with patch.object(
        module, 'Node', create=True,
        side_effect=lambda **kwargs: setattr(node, 'kwargs', kwargs),
    ), patch.object(
        module, 'get_package_share_directory', create=True,
        return_value=str(navigation_share),
    ):
        module._dashboard_gateway(context)

    params = node.kwargs['parameters'][0]
    assert params['explore_enabled'] is True
    assert params['explore_return_home_on_complete'] is True
    assert params['return_home_behavior_tree'] == str(
        navigation_share / 'config/return_home_nav.xml'
    )
