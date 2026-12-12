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

from __future__ import annotations

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]

NAV2_NODES = frozenset({
    '/amcl',
    '/map_server',
    '/controller_server',
    '/local_costmap',
    '/global_costmap',
    '/planner_server',
    '/bt_navigator',
    '/velocity_smoother',
    '/collision_monitor',
})

LAUNCH_OWNED_NODES = NAV2_NODES | frozenset({
    '/slam_toolbox',
    '/twist_mux',
    '/cmd_vel_stamped_adapter',
    '/robot_state_publisher',
})

# These nodes are created inside Gazebo, so they bypass launch and
# RewrittenYaml. gz_ros2_control forces the embedded controller manager to use
# simulation time because wall-clock control would corrupt odometry. They do
# not exist on the real ESP32 vehicle, whose firmware replaces this layer, and
# use_sim_time:=false while Gazebo runs is therefore architecturally meaningless.
GZ_OWNED_NODES = frozenset({
    '/controller_manager',
    '/joint_state_broadcaster',
    '/mecanum_drive_controller',
})


def _load_launch_module(name: str, relative_path: str):
    path = REPO_ROOT / relative_path
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Unable to load launch module from {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _set_path(data: dict, path: str, value) -> None:
    current = data
    parts = path.split('.')
    for part in parts[:-1]:
        current = current.setdefault(part, {})
    current[parts[-1]] = value


def _get_path(data: dict, path: str):
    current = data
    for part in path.split('.'):
        current = current[part]
    return current


def _perform_substitutions(context, value) -> str:
    from launch.utilities import normalize_to_list_of_substitutions
    from launch.utilities import perform_substitutions

    return perform_substitutions(
        context,
        normalize_to_list_of_substitutions(value),
    )


def _node_name(node, context) -> str:
    # First, try to use the explicitly provided node name parameter.
    # The node.node_name property would be ideal here, but it raises RuntimeError
    # if accessed before the Node action is executed; launch_description just builds
    # the description without executing, so we must instead reach into the private
    # _Node__node_name attribute, which holds the name parameter if provided.
    name = getattr(node, '_Node__node_name', None)

    if name is None:
        # If no explicit name was provided, fall back to the executable name.
        # This is the only identifier we can safely access on an un-executed action.
        executable = getattr(node, '_Node__node_executable', None)
        if executable is None:
            raise ValueError('Node has neither name nor executable')
        # Extract just the stem (filename without extension) so that
        # twist_to_stamped.py becomes twist_to_stamped.
        name = Path(_perform_substitutions(context, executable)).stem
    else:
        # Perform substitutions on the explicit name if it was provided.
        name = _perform_substitutions(context, name)

    return f'/{name.lstrip("/")}'


def _node_parameters(node):
    return getattr(node, 'parameters', getattr(node, '_Node__parameters'))


def _direct_nodes_by_name(actions, context) -> dict[str, object]:
    return {
        _node_name(action, context): action
        for action in actions
        if action.__class__.__name__ == 'Node'
    }


def _node_use_sim_time(node, context) -> str:
    for parameters in _node_parameters(node):
        if not isinstance(parameters, dict):
            continue
        for name, value in parameters.items():
            if _perform_substitutions(context, name) == 'use_sim_time':
                return _perform_substitutions(context, value)
    raise AssertionError(
        f'{_node_name(node, context)} has no use_sim_time parameter'
    )


def _node_rewritten_use_sim_time(node, context) -> str:
    for parameter in _node_parameters(node):
        if parameter.__class__.__name__ != 'ParameterFile':
            continue
        for rewritten in getattr(parameter, '_ParameterFile__param_file'):
            if rewritten.__class__.__name__ != 'RewrittenYaml':
                continue
            for path, value in getattr(
                rewritten,
                '_RewrittenYaml__param_rewrites',
            ).items():
                if path.endswith('.use_sim_time'):
                    return _perform_substitutions(context, value)
    raise AssertionError(
        f'{_node_name(node, context)} has no rewritten use_sim_time parameter'
    )


def _include_use_sim_time(include, context) -> str:
    for name, value in include.launch_arguments:
        if _perform_substitutions(context, name) == 'use_sim_time':
            return _perform_substitutions(context, value)
    raise AssertionError('Included launch has no use_sim_time argument')


@pytest.fixture(scope='module')
def launch_modules():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    pytest.importorskip('nav2_common.launch')
    return {
        'navigation': _load_launch_module(
            'vehicle_navigation_launch',
            'ros2_ws/src/vehicle_navigation/launch/navigation.launch.py',
        ),
        'slam': _load_launch_module(
            'vehicle_slam_launch',
            'ros2_ws/src/vehicle_localization/launch/slam.launch.py',
        ),
        'localization': _load_launch_module(
            'vehicle_localization_launch',
            'ros2_ws/src/vehicle_localization/launch/localization.launch.py',
        ),
        'bringup': _load_launch_module(
            'vehicle_bringup_launch',
            'ros2_ws/src/vehicle_bringup/launch/bringup.launch.py',
        ),
        'simulation': _load_launch_module(
            'vehicle_simulation_launch',
            'ros2_ws/src/vehicle_simulation/launch/sim.launch.py',
        ),
    }


@pytest.mark.parametrize(
    ('module_name', 'rewrite_helper', 'paths'),
    [
        (
            'navigation',
            '_nav2_use_sim_time_rewrites',
            (
                'amcl.ros__parameters.use_sim_time',
                'map_server.ros__parameters.use_sim_time',
                'controller_server.ros__parameters.use_sim_time',
                'local_costmap.local_costmap.ros__parameters.use_sim_time',
                'global_costmap.global_costmap.ros__parameters.use_sim_time',
                'planner_server.ros__parameters.use_sim_time',
                'bt_navigator.ros__parameters.use_sim_time',
                'velocity_smoother.ros__parameters.use_sim_time',
                'collision_monitor.ros__parameters.use_sim_time',
            ),
        ),
        (
            'slam',
            '_slam_param_rewrites',
            ('slam_toolbox.ros__parameters.use_sim_time',),
        ),
        (
            'localization',
            '_localization_param_rewrites',
            (
                'map_server.ros__parameters.use_sim_time',
                'amcl.ros__parameters.use_sim_time',
            ),
        ),
    ],
)
@pytest.mark.parametrize(
    ('requested_value', 'expected_value'),
    [('false', False), ('true', True)],
)
def test_launch_time_use_sim_time_rewrite_is_typed_and_scoped(
    tmp_path,
    launch_modules,
    module_name,
    rewrite_helper,
    paths,
    requested_value,
    expected_value,
):
    from launch import LaunchContext
    from launch.substitutions import LaunchConfiguration
    from nav2_common.launch import RewrittenYaml

    source = {}
    for path in paths:
        _set_path(source, path, True)
    _set_path(source, 'unrelated_node.ros__parameters.sentinel', 'keep-me')
    source_path = tmp_path / f'{module_name}-params.yaml'
    source_path.write_text(yaml.safe_dump(source), encoding='utf-8')

    context = LaunchContext()
    context.launch_configurations['use_sim_time'] = requested_value
    module = launch_modules[module_name]
    configured = RewrittenYaml(
        source_file=str(source_path),
        param_rewrites=getattr(module, rewrite_helper)(
            LaunchConfiguration('use_sim_time')
        ),
        convert_types=True,
    )

    rewritten_path = Path(configured.perform(context))
    try:
        rewritten = yaml.safe_load(rewritten_path.read_text(encoding='utf-8'))
    finally:
        rewritten_path.unlink(missing_ok=True)

    for path in paths:
        assert _get_path(rewritten, path) is expected_value
    assert _get_path(
        rewritten, 'unrelated_node.ros__parameters.sentinel'
    ) == 'keep-me'


def test_clock_ownership_contract_is_explicit_and_complete():
    assert LAUNCH_OWNED_NODES.isdisjoint(GZ_OWNED_NODES)


@pytest.mark.parametrize('requested_value', ['false', 'true'])
def test_direct_launch_nodes_receive_selected_sim_time(
    launch_modules,
    requested_value,
):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': requested_value,
        'map': '/tmp/test-map.yaml',
        'autostart': 'true',
        'params_file': '/tmp/test-nav2-params.yaml',
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params.yaml'),
        'real_robot': 'false',
    })

    bringup_actions = (
        launch_modules['bringup'].generate_launch_description().entities
    )
    simulation_actions = (
        launch_modules['simulation'].generate_launch_description().entities
    )
    navigation_actions = (
        launch_modules['navigation']._navigation_actions(context)
    )
    slam_actions = launch_modules['slam'].generate_launch_description().entities
    localization_actions = launch_modules['localization']._start_localization(
        context
    )
    direct_nodes = _direct_nodes_by_name(
        [
            *bringup_actions,
            *simulation_actions,
            *localization_actions,
        ],
        context,
    )

    direct_value_nodes = {
        '/twist_mux',
        '/cmd_vel_stamped_adapter',
        '/robot_state_publisher',
    }
    rewritten_parameter_nodes = {
        '/map_server',
        '/amcl',
    }
    assert direct_value_nodes | rewritten_parameter_nodes <= LAUNCH_OWNED_NODES
    assert set(direct_nodes) >= direct_value_nodes | rewritten_parameter_nodes
    for node_name in direct_value_nodes:
        assert _node_use_sim_time(direct_nodes[node_name], context) == requested_value
    for node_name in rewritten_parameter_nodes:
        assert (
            _node_rewritten_use_sim_time(direct_nodes[node_name], context)
            == requested_value
        )

    navigation_include = next(
        action
        for action in navigation_actions
        if action.__class__.__name__ == 'IncludeLaunchDescription'
    )
    slam_include = next(
        action
        for action in slam_actions
        if action.__class__.__name__ == 'IncludeLaunchDescription'
    )
    assert _include_use_sim_time(navigation_include, context) == requested_value
    assert _include_use_sim_time(slam_include, context) == requested_value


def test_stop_box_is_footprint_plus_margin(launch_modules):
    params = {'footprint_half_length': 0.273, 'footprint_half_width': 0.161}
    stop_box = launch_modules['navigation']._format_stop_box(params)
    assert yaml.safe_load(stop_box) == [
        [0.323, 0.211], [0.323, -0.211], [-0.323, -0.211], [-0.323, 0.211],
    ]


def test_real_navigation_rewrites_geometry_and_command_limits(launch_modules):
    """Inspect the final live-SLAM Nav2 parameters for the real robot."""
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': 'false', 'autostart': 'true', 'real_robot': 'true',
        'fixed_path': 'true',
        'params_file': str(REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'),
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params_real.yaml'),
    })
    include, = launch_modules['navigation']._navigation_actions(context)
    source = include.launch_description_source
    source.get_launch_description(context)
    assert Path(source.location).name == 'single_goal.launch.py'
    arguments = dict(include.launch_arguments)
    assert arguments['mode'] == 'robot'
    path = Path(arguments['params_file'].perform(context))
    try:
        params = yaml.safe_load(path.read_text(encoding='utf-8'))
    finally:
        path.unlink()
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        assert costmap['use_sim_time'] is False
        assert yaml.safe_load(costmap['footprint']) == [
            [0.273, 0.161], [0.273, -0.161], [-0.273, -0.161], [-0.273, 0.161],
        ]
    controller = params['controller_server']['ros__parameters']
    assert controller['FollowPath']['plugin'].endswith('::RegulatedPurePursuitController')
    assert controller['progress_checker']['required_movement_radius'] == 0.08
    smoother = params['velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'] == [0.35, 0.35, 1.20]
    assert smoother['min_velocity'] == [-0.35, -0.35, -1.20]
    assert smoother['max_accel'] == [0.50, 0.50, 1.50]
    assert smoother['max_decel'] == [-0.50, -0.50, -1.50]
    monitor = params['collision_monitor']['ros__parameters']
    assert monitor['cmd_vel_in_topic'] == '/robot/nav2/cmd_vel_limited'
    assert monitor['cmd_vel_out_topic'] == '/cmd_vel_navigation'
    assert monitor['polygons'] == ['PolygonStop', 'FootprintApproach']
    assert monitor['PolygonStop']['action_type'] == 'stop'
    assert monitor['PolygonStop']['min_points'] == 3
    assert yaml.safe_load(monitor['PolygonStop']['points']) == [
        [0.323, 0.211], [0.323, -0.211], [-0.323, -0.211], [-0.323, 0.211],
    ]
    navigator = params['bt_navigator']['ros__parameters']
    assert navigator['navigators'] == ['navigate_to_pose']
    assert navigator['navigate_to_pose']['plugin'] == 'nav2_bt_navigator::NavigateToPoseNavigator'


def test_stop_box_uses_selected_robot_profile(launch_modules, tmp_path):
    from launch import LaunchContext

    profile = tmp_path / 'robot_params.yaml'
    profile.write_text(
        'footprint_half_length: 0.3\nfootprint_half_width: 0.2\n', encoding='utf-8',
    )
    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': 'true', 'autostart': 'true', 'real_robot': 'false',
        'params_file': str(REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'),
        'robot_params_file': str(profile),
    })
    include, = launch_modules['navigation']._navigation_actions(context)
    path = Path(dict(include.launch_arguments)['params_file'].perform(context))
    try:
        params = yaml.safe_load(path.read_text(encoding='utf-8'))
    finally:
        path.unlink()
    stop = params['collision_monitor']['ros__parameters']['PolygonStop']
    assert yaml.safe_load(stop['points']) == [
        [0.35, 0.25], [0.35, -0.25], [-0.35, -0.25], [-0.35, 0.25],
    ]


@pytest.mark.parametrize('slam, rolling', [('true', True), ('false', False)])
def test_global_costmap_rolls_only_while_mapping(launch_modules, slam, rolling):
    """AMCL plans over the whole saved map; SLAM keeps the robot-centred window."""
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': 'true', 'autostart': 'true', 'real_robot': 'false', 'slam': slam,
        'params_file': str(REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'),
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params.yaml'),
    })
    include, = launch_modules['navigation']._navigation_actions(context)
    path = Path(dict(include.launch_arguments)['params_file'].perform(context))
    try:
        params = yaml.safe_load(path.read_text(encoding='utf-8'))
    finally:
        path.unlink()
    costmap = params['global_costmap']['global_costmap']['ros__parameters']
    assert costmap['rolling_window'] is rolling


def test_simulation_navigation_defaults_to_omni():
    """The default mecanum simulation can command lateral motion."""
    path = REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'
    params = yaml.safe_load(path.read_text(encoding='utf-8'))
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    assert mppi['motion_model'] == 'Omni'
    assert mppi['vy_max'] == 0.25
    smoother = params['velocity_smoother']['ros__parameters']
    assert smoother['min_velocity'][1] == -0.25
    assert smoother['max_velocity'][1] == 0.25


@pytest.mark.parametrize(('motion_model', 'lateral_limit'), [('DiffDrive', 0.0), ('Omni', 0.25)])
def test_simulation_can_select_motion_model(launch_modules, motion_model, lateral_limit):
    """The smoother and MPPI use the same lateral limit in each profile."""
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': 'true', 'autostart': 'true', 'real_robot': 'false',
        'nav_motion_model': motion_model,
        'params_file': str(REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'),
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params.yaml'),
    })
    include, = launch_modules['navigation']._navigation_actions(context)
    path = Path(dict(include.launch_arguments)['params_file'].perform(context))
    try:
        params = yaml.safe_load(path.read_text(encoding='utf-8'))
    finally:
        path.unlink()
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    assert mppi['motion_model'] == motion_model
    assert mppi['vy_max'] == lateral_limit
    smoother = params['velocity_smoother']['ros__parameters']
    assert smoother['min_velocity'] == [-0.25, -lateral_limit, -0.7]
    assert smoother['max_velocity'] == [0.3, lateral_limit, 0.7]


def _navigation_params(launch_module, **overrides):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': 'true',
        'autostart': 'true',
        'real_robot': 'false',
        'slam': 'true',
        'params_file': str(REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'),
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params.yaml'),
        **overrides,
    })
    action, = launch_module._navigation_actions(context)
    include = action if hasattr(action, 'launch_arguments') else next(
        child for child in action.get_sub_entities() if hasattr(child, 'launch_arguments')
    )
    path = Path(dict(include.launch_arguments)['params_file'].perform(context))
    try:
        return yaml.safe_load(path.read_text(encoding='utf-8'))
    finally:
        path.unlink()


def test_real_navigation_rejects_nonfixed_profile(launch_modules):
    with pytest.raises(ValueError, match='real_robot:=true requires fixed_path:=true'):
        _navigation_params(
            launch_modules['navigation'], real_robot='true', fixed_path='false',
        )


@pytest.mark.parametrize('real_robot', ['false', 'true'])
def test_fixed_path_profile_keeps_forward_tracking_and_terminal_failure(
    launch_modules, real_robot,
):
    params = _navigation_params(
        launch_modules['navigation'], fixed_path='true', real_robot=real_robot,
    )
    controller = params['controller_server']['ros__parameters']
    follow = controller['FollowPath']
    assert follow['plugin'].endswith('::RegulatedPurePursuitController')
    assert follow['use_collision_detection'] is True
    assert follow['allow_reversing'] is False
    assert controller['failure_tolerance'] == 0.0
    planner = params['planner_server']['ros__parameters']['GridBased']
    assert planner['allow_unknown'] is False
    monitor = params['collision_monitor']['ros__parameters']
    assert 'PolygonStop' in monitor['polygons']
    if real_robot == 'true':
        assert monitor['cmd_vel_in_topic'] == '/robot/nav2/cmd_vel_limited'
    navigator = params['bt_navigator']['ros__parameters']
    assert Path(navigator['default_nav_to_pose_bt_xml']).name == 'navigation_fixed_path.xml'


@pytest.mark.parametrize('mode', ['robot', 'simulation'])
def test_single_goal_launch_only_starts_five_servers(launch_modules, monkeypatch, mode):
    from launch import LaunchContext

    module = _load_launch_module(
        'single_goal_launch', 'ros2_ws/src/vehicle_navigation/launch/single_goal.launch.py',
    )
    context = LaunchContext()
    context.launch_configurations['mode'] = mode
    captured = {}
    make_node = module.Node

    def capture_node(**kwargs):
        captured[kwargs['name']] = kwargs
        return make_node(**kwargs)

    monkeypatch.setattr(module, 'Node', capture_node)
    actions = module._navigation_nodes(context)
    if mode == 'simulation':
        group, = actions
        actions = group.get_sub_entities()
        assert any(isinstance(action, module.SetParameter) for action in actions)
    nodes = _direct_nodes_by_name(actions, context)
    assert set(nodes) == {
        '/controller_server', '/planner_server', '/velocity_smoother',
        '/collision_monitor', '/bt_navigator', '/lifecycle_manager_navigation',
    }
    lifecycle = captured['lifecycle_manager_navigation']['parameters'][0]
    assert set(lifecycle['node_names']) == {name.strip('/') for name in nodes} - {
        'lifecycle_manager_navigation',
    }
    smoother = captured['velocity_smoother']
    monitor = captured['collision_monitor']
    navigator_remaps = dict(captured['bt_navigator']['remappings'])
    if mode == 'simulation':
        assert (smoother['package'], smoother['executable']) == (
            'nav2_velocity_smoother', 'velocity_smoother',
        )
        assert (monitor['package'], monitor['executable']) == (
            'nav2_collision_monitor', 'collision_monitor',
        )
        assert dict(smoother['remappings'])['cmd_vel'] == 'cmd_vel_nav'
        assert 'navigate_to_pose' not in navigator_remaps
    else:
        assert smoother['executable'] == 'guarded_velocity_smoother'
        assert monitor['executable'] == 'guarded_collision_monitor'
        assert dict(smoother['remappings'])['cmd_vel'] == '/robot/nav2/controller_verified'
        assert navigator_remaps['navigate_to_pose'] == '/robot/nav2/navigate_to_pose'


def test_fixed_path_tree_checks_original_route_without_retry():
    path = REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/navigation_fixed_path.xml'
    sequence = ET.parse(path).getroot().find('./BehaviorTree/Sequence')
    assert [child.tag for child in sequence] == ['ComputePathToPose', 'PipelineSequence']
    plan, guarded_follow = sequence
    assert [child.tag for child in guarded_follow] == ['RateController', 'FollowPath']
    check, follow = guarded_follow
    assert [child.tag for child in check] == ['IsPathValid']
    assert plan.get('path') == check[0].get('path') == follow.get('path') == '{path}'
    assert plan.get('planner_id') == 'GridBased'
    assert follow.get('controller_id') == 'FollowPath'


@pytest.mark.parametrize(
    ('real_robot', 'nav_motion_model', 'fixed_path'),
    [
        ('false', 'default', 'false'),
        ('false', 'Omni', 'false'),
        ('false', 'default', 'true'),
        ('true', 'default', 'true'),
    ],
)
def test_only_grid_planner_is_enabled_across_nav_profiles(
    launch_modules, real_robot, nav_motion_model, fixed_path,
):
    params = _navigation_params(
        launch_modules['navigation'],
        real_robot=real_robot,
        nav_motion_model=nav_motion_model,
        fixed_path=fixed_path,
    )
    assert params['planner_server']['ros__parameters']['planner_plugins'] == ['GridBased']
    assert params['bt_navigator']['ros__parameters']['navigators'] == ['navigate_to_pose']


@pytest.mark.parametrize('fixed_path', ['false', 'true'])
def test_simulation_uses_project_single_goal_launch(launch_modules, fixed_path):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': 'true',
        'autostart': 'true',
        'real_robot': 'false',
        'fixed_path': fixed_path,
        'params_file': str(REPO_ROOT / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml'),
        'robot_params_file': str(REPO_ROOT / 'config/robot/robot_params.yaml'),
    })
    include, = launch_modules['navigation']._navigation_actions(context)
    source = include.launch_description_source
    source.get_launch_description(context)
    assert Path(source.location).name == 'single_goal.launch.py'
    assert dict(include.launch_arguments)['mode'] == 'simulation'


def test_navigation_does_not_expose_explore_flag(launch_modules):
    description = launch_modules['navigation'].generate_launch_description()
    assert all(
        getattr(entity, 'name', None) != 'explore'
        for entity in description.entities
    )


def test_default_navigation_uses_installed_no_recovery_tree(launch_modules):
    navigation = launch_modules['navigation']
    params = _navigation_params(navigation)
    tree_path = Path(
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']
    )

    assert tree_path.name == 'navigation_no_recovery.xml'
    assert tree_path.is_file()
    tree = ET.parse(tree_path).getroot()
    tree_text = tree_path.read_text(encoding='utf-8')
    assert tree.tag == 'root'
    assert 'planner_id="GridBased"' in tree_text
    assert 'controller_id="FollowPath"' in tree_text
    assert not any(tag in tree_text for tag in (
        '<Spin', '<BackUp', 'ClearEntireCostmap', 'ClearCostmap',
    ))
