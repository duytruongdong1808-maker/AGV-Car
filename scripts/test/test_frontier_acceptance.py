"""Unit checks for frontier simulation acceptance measurements."""

import asyncio
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET


SCRIPT = Path(__file__).with_name('acceptance_frontier_exploration.py')
SPEC = importlib.util.spec_from_file_location('frontier_acceptance', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC is not None and SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


def test_grid_coverage_counts_unknown_separately():
    """Known, free, and occupied cells remain separately measurable."""
    summary = MODULE.summarize_grid(2, 2, 0.5, [0, -1, 100, 50])

    assert summary == {
        'width': 2,
        'height': 2,
        'resolution_m': 0.5,
        'known_cells': 3,
        'free_cells': 1,
        'occupied_cells': 2,
        'known_area_m2': 0.75,
    }


def test_scan_diagnostics_count_valid_returns_in_each_sector():
    """Range limits, invalid returns, and scan directions stay observable."""
    from math import nan, inf, pi

    diagnostics = MODULE.summarize_scan(
        [1.0, nan, inf, 2.0, 3.0, 5.0, 7.0, 0.1],
        angle_min=0.0,
        angle_increment=pi / 4.0,
        range_min=0.2,
        range_max=6.0,
        scan_time=0.2,
    )

    assert diagnostics['sample_count'] == 8
    assert diagnostics['valid_count'] == 4
    assert diagnostics['nan_count'] == 1
    assert diagnostics['infinite_count'] == 1
    assert diagnostics['valid_range_min_m'] == 1.0
    assert diagnostics['valid_range_max_m'] == 5.0
    assert diagnostics['valid_per_sector'] == {
        'front': 1, 'front_left': 0, 'left': 0, 'rear_left': 1,
        'rear': 1, 'rear_right': 1, 'right': 0, 'front_right': 0,
    }


def test_scan_diagnostics_name_octants_by_their_center_direction():
    """A diagonal return is assigned to its nearest robot-relative heading."""
    from math import pi

    diagnostics = MODULE.summarize_scan(
        [1.0],
        angle_min=pi / 8.0,
        angle_increment=0.0,
        range_min=0.1,
        range_max=6.0,
        scan_time=0.2,
    )

    assert diagnostics['valid_per_sector']['front_left'] == 1
    assert diagnostics['valid_per_sector']['front'] == 0


def test_scan_subscription_uses_best_effort_sensor_qos():
    """The scan diagnostic must match Gazebo's best-effort sensor publisher."""
    from rclpy.qos import ReliabilityPolicy

    assert (
        MODULE.scan_subscription_qos().reliability
        == ReliabilityPolicy.BEST_EFFORT
    )


def test_raw_filtered_scan_diagnostics_count_masked_returns_without_filling_them():
    """A raw finite hit masked by the filter stays distinguishable from no return."""
    from math import inf, nan

    diagnostics = MODULE.scan_pair_diagnostics(
        [1.0, 2.0, nan, inf], [nan, 2.0, nan, inf], 0.1, 6.0,
    )

    assert diagnostics == {
        'raw_valid_count': 2,
        'filtered_valid_count': 1,
        'finite_to_nan_count': 1,
        'finite_to_infinite_count': 0,
    }


def test_scan_pair_svg_distinguishes_raw_and_filter_masked_returns():
    """A finite-to-NaN filter event remains visible in the diagnostic rendering."""
    from math import nan

    raw = SimpleNamespace(
        ranges=[1.0, 2.0], angle_min=0.0, angle_increment=0.5,
        range_min=0.1, range_max=6.0,
    )
    filtered = SimpleNamespace(
        ranges=[nan, 2.0], angle_min=0.0, angle_increment=0.5,
        range_min=0.1, range_max=6.0,
    )

    svg = MODULE.scan_pair_svg(raw, filtered, 'paired scan')

    assert 'paired scan' in svg
    assert '#73a9ff' in svg
    assert '#69e39b' in svg
    assert '#ff8a65' in svg


def test_diagnostic_map_export_keeps_unknown_cells_unknown_when_reloaded(tmp_path):
    """The diagnostic PGM must not turn NaN-occluded cells into free space."""
    grid = {
        'width': 3,
        'height': 1,
        'resolution_m': 0.05,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (-1, 0, 100),
    }
    probe = SimpleNamespace(latest_grid=grid, last_truth_xy=None)

    MODULE.FrontierProbe.write_map_diagnostics(probe, tmp_path, None)

    pixels = (tmp_path / 'latest-map.pgm').read_bytes().split(b'\n', 3)[3]
    unknown_occupancy = (255 - pixels[0]) / 255.0
    assert 0.25 <= unknown_occupancy <= 0.65
    assert pixels[1] == 254
    assert pixels[2] == 0


def test_goal_accuracy_transforms_map_goal_into_ground_truth_frame():
    """A one-metre map/world offset must not appear as one metre of goal error."""
    transform_goal = getattr(MODULE, 'map_goal_world_error', None)
    anchor_transform = getattr(MODULE, 'map_world_transform_from_pose_pair', None)
    assert callable(transform_goal)
    assert callable(anchor_transform)

    map_world = anchor_transform(
        map_pose=(0.0, 0.0, 0.0),
        world_pose=(0.0, -1.0, 0.0),
    )
    error, goal_world_xy = transform_goal(
        (2.0, 1.0),
        map_world_transform=map_world,
        world_xy=(2.0, 0.0),
    )

    assert error == 0.0
    assert goal_world_xy == (2.0, 0.0)


def test_goal_accuracy_anchor_preserves_map_rotation():
    """A rotated map frame transforms its goal into the Gazebo world frame."""
    map_world = MODULE.map_world_transform_from_pose_pair(
        map_pose=(1.0, 2.0, math.pi / 2.0),
        world_pose=(4.0, 6.0, math.pi),
    )
    error, goal_world_xy = MODULE.map_goal_world_error(
        (1.0, 2.0),
        map_world_transform=map_world,
        world_xy=(4.0, 6.0),
    )

    assert error == 0.0
    assert goal_world_xy == (4.0, 6.0)


def test_world_ground_truth_is_projected_back_into_map_frame():
    """Failure diagnostics must invert the frozen map/world anchor."""
    project = getattr(MODULE, 'world_to_map_xy', None)
    assert callable(project)
    map_world = (0.0, -1.0, 0.0)

    assert project((2.0, 0.0), map_world) == (2.0, 1.0)


def test_gateway_goal_result_uses_time_aligned_map_to_world_transform():
    """Gateway success diagnostics compare the goal and truth in one frame."""
    node = SimpleNamespace(
        map_world_alignment={
            'map_pose': (2.0, 0.0, 0.0),
            'world_pose': (2.0, 0.0, 0.0),
            'stamp_ns': 100,
        },
        map_world_transform=(0.0, -1.0, 0.0),
        initial_map_world_alignment={'stamp_ns': 100},
        last_truth_xy=(2.0, 0.0),
        goal_accuracy=[],
    )
    session = SimpleNamespace(
        acks={},
        exploration={},
        current_goal=None,
        last_goal={'x': 2.0, 'y': 1.0, 'yaw': 0.0},
        goals=[],
        node=node,
        previous_navigation_state='active',
        navigation_state='active',
        last_fresh_pose=None,
        diagnostics_directory=None,
        snapshot={},
    )

    MODULE.GatewaySession.consume(session, {
        'type': 'snapshot',
        'payload': {'pose': None, 'navigation': {'state': 'succeeded'}},
    })

    assert node.goal_accuracy[0]['error_m'] == 0.0
    assert node.goal_accuracy[0]['world_goal_xy'] == (2.0, 0.0)


def test_known_free_path_rejects_unknown_and_disconnected_shortcuts():
    """Exploration acceptance requires a mapped free route to each goal."""
    check_path = getattr(MODULE, 'known_free_path', None)
    assert callable(check_path)
    grid = {
        'width': 4,
        'height': 2,
        'resolution_m': 1.0,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (0, 0, -1, 0, 0, 0, 100, 0),
    }

    assert check_path(grid, (0.5, 0.5), (1.5, 0.5))
    assert not check_path(grid, (0.5, 0.5), (2.5, 0.5))
    assert not check_path(grid, (0.5, 0.5), (3.5, 0.5))


def test_goal_dispatch_is_checked_against_its_captured_map_and_pose():
    """A later map update cannot retroactively make an unknown route valid."""
    validate_dispatch = getattr(MODULE, 'validate_goal_dispatch', None)
    assert callable(validate_dispatch)
    dispatch_map = {
        'width': 3,
        'height': 1,
        'resolution_m': 1.0,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (0, -1, 0),
    }
    later_map = {**dispatch_map, 'cells': (0, 0, 0)}

    assert not validate_dispatch(dispatch_map, (0.5, 0.5), (2.5, 0.5))
    assert validate_dispatch(later_map, (0.5, 0.5), (2.5, 0.5))


def test_actual_global_path_rejects_unknown_shortcut_even_when_free_route_exists():
    """The published planner route itself must use only known-free cells."""
    validate_path = getattr(MODULE, 'validate_global_path', None)
    assert callable(validate_path)
    grid = {
        'width': 5,
        'height': 3,
        'resolution_m': 1.0,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (
            0, 0, 0, 0, 0,
            0, -1, -1, -1, 0,
            0, 0, 0, 0, 0,
        ),
    }
    start = (0.5, 1.5)
    goal = (4.5, 1.5)

    assert MODULE.known_free_path(grid, start, goal)
    assert not validate_path(
        grid,
        frame_id='map',
        path_xy=(start, (2.5, 1.5), goal),
        goal_map_xy=goal,
    )
    assert validate_path(
        grid,
        frame_id='map',
        path_xy=(start, (0.5, 0.5), (4.5, 0.5), goal),
        goal_map_xy=goal,
    )


def test_actual_global_path_rejects_wrong_frame_stale_goal_and_nonfinite_points():
    """A stale or invalid planner path cannot validate the current frontier."""
    validate_path = MODULE.validate_global_path
    grid = {
        'width': 3,
        'height': 1,
        'resolution_m': 1.0,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (0, 0, 0),
    }
    path = ((0.5, 0.5), (2.5, 0.5))

    assert not validate_path(
        grid, frame_id='odom', path_xy=path, goal_map_xy=(2.5, 0.5),
    )
    assert not validate_path(
        grid, frame_id='map', path_xy=path, goal_map_xy=(1.5, 0.5),
    )
    assert not validate_path(
        grid,
        frame_id='map',
        path_xy=((0.5, 0.5), (math.nan, 0.5)),
        goal_map_xy=(math.nan, 0.5),
    )


def test_goal_dispatch_event_retains_the_map_and_robot_pose_snapshot():
    """The captured dispatch snapshot is immutable when later maps arrive."""
    grid = {
        'width': 3,
        'height': 1,
        'resolution_m': 1.0,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (0, -1, 0),
    }
    node = SimpleNamespace(
        latest_grid=grid,
        map_receipt_count=7,
        latest_map_stamp_ns=123,
        map_world_alignment={'map_pose': (0.5, 0.5, 0.0)},
        map_world_transform=None,
        last_truth_xy=(0.5, 0.5),
        goal_accuracy=[],
    )
    session = MODULE.GatewaySession(node)

    MODULE.GatewaySession.consume(session, {
        'type': 'exploration_state',
        'payload': {
            'attempts': 1,
            'currentGoal': {'x': 2.5, 'y': 0.5, 'yaw': 0.0},
        },
    })
    node.latest_grid = {**grid, 'cells': (0, 0, 0)}

    dispatch = session.goal_dispatches[0]
    assert dispatch['map_receipt_count'] == 7
    assert dispatch['map']['cells'] == (0, -1, 0)
    assert dispatch['robot_map_xy'] == (0.5, 0.5)
    assert not dispatch['known_free_path']


def test_goal_dispatch_waits_for_and_checks_the_matching_nav2_plan():
    """A known route alternative cannot excuse Nav2's unknown-cell shortcut."""
    grid = {
        'width': 5,
        'height': 3,
        'resolution_m': 1.0,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (
            0, 0, 0, 0, 0,
            0, -1, -1, -1, 0,
            0, 0, 0, 0, 0,
        ),
    }
    stale_path = {
        'receipt_count': 1,
        'frame_id': 'map',
        'stamp_ns': 10,
        'path_xy': ((0.5, 1.5), (4.5, 1.5)),
    }
    node = SimpleNamespace(
        latest_grid=grid,
        map_receipt_count=7,
        latest_map_stamp_ns=123,
        map_world_alignment={'map_pose': (0.5, 1.5, 0.0)},
        map_world_transform=None,
        last_truth_xy=(0.5, 1.5),
        goal_accuracy=[],
        path_receipt_count=1,
        path_history=[stale_path],
    )
    session = MODULE.GatewaySession(node)
    session.consume({
        'type': 'exploration_state',
        'payload': {
            'attempts': 1,
            'currentGoal': {'x': 4.5, 'y': 1.5, 'yaw': 0.0},
        },
    })
    dispatch = session.goal_dispatches[0]
    assert dispatch['known_free_path']
    session._match_goal_paths()
    assert not dispatch['global_path_matched']

    node.path_receipt_count += 1
    node.path_history.append({
        'receipt_count': node.path_receipt_count,
        'frame_id': 'map',
        'stamp_ns': 11,
        'path_xy': ((0.5, 1.5), (2.5, 1.5), (4.5, 1.5)),
    })
    session._match_goal_paths()

    assert dispatch['global_path_matched']
    assert not dispatch['global_path_known_free']


def test_map_world_anchor_waits_for_delayed_tf_and_truth_callbacks():
    """The acceptance runner allows its own ROS subscriptions to catch up."""
    class DelayedNode:
        def __init__(self):
            self.calls = 0

        def freeze_map_world_transform(self):
            self.calls += 1
            return self.calls >= 3

    async def receive_one(_socket, timeout=0.1):
        return None

    session = MODULE.GatewaySession(DelayedNode())
    session.receive_one = receive_one

    asyncio.run(MODULE.GatewaySession.wait_for_map_world_anchor(
        session, None, timeout=1.0,
    ))

    assert session.node.calls == 3


def test_predeclared_hidden_region_requires_twenty_new_free_samples():
    """Starter-room coverage does not substitute for map growth beyond the partition."""
    points = MODULE.hidden_region_sample_points()
    measure_growth = getattr(MODULE, 'hidden_region_free_growth', None)
    assert callable(measure_growth)
    assert len(points) >= 20

    baseline = tuple(None for _ in points)
    starter_room_only = [tuple(None for _ in points)]
    beyond_partition = [tuple(0 if index < 20 else None for index in range(len(points)))]

    assert measure_growth(baseline, starter_room_only)['newly_free_samples'] == 0
    assert measure_growth(baseline, beyond_partition)['newly_free_samples'] == 20


def test_predeclared_region_is_free_floor_hidden_by_the_fixed_partition():
    """The sampled east-room floor is clear and initially occluded from spawn."""
    points = MODULE.hidden_region_sample_points()
    world_path = (
        SCRIPT.parents[2]
        / 'ros2_ws/src/vehicle_simulation/worlds/frontier_exploration.sdf'
    )
    geometry = MODULE._load_world_geometry(world_path)
    partition = next(
        box for box in geometry.boxes
        if box.model_name == 'north_partition_lower'
    )
    robot_params = MODULE.yaml.safe_load(
        (SCRIPT.parents[2] / 'config/robot/robot_params.yaml').read_text(
            encoding='utf-8',
        )
    )
    lidar_origin = (robot_params['lidar_offset_x'], -1.0)

    def segment_hits_partition(endpoint):
        start_x, start_y = lidar_origin
        end_x, end_y = endpoint
        minimum_fraction, maximum_fraction = 0.0, 1.0
        for start, delta, low, high in (
            (start_x, end_x - start_x, partition.min_x, partition.max_x),
            (start_y, end_y - start_y, partition.min_y, partition.max_y),
        ):
            if abs(delta) < 1e-12:
                if not low <= start <= high:
                    return False
                continue
            first, second = (low - start) / delta, (high - start) / delta
            minimum_fraction = max(minimum_fraction, min(first, second))
            maximum_fraction = min(maximum_fraction, max(first, second))
            if minimum_fraction > maximum_fraction:
                return False
        return 0.0 <= minimum_fraction <= 1.0

    assert len(points) == 110
    assert all(segment_hits_partition(point) for point in points)
    assert not any(
        box.min_x <= x <= box.max_x and box.min_y <= y <= box.max_y
        for x, y in points
        for box in geometry.obstacles
    )


def test_hidden_region_growth_counts_only_samples_unknown_at_start():
    """Already-known free floor cannot count as exploration coverage growth."""
    measure_growth = getattr(MODULE, 'hidden_region_free_growth', None)
    assert callable(measure_growth)

    growth = measure_growth(
        (0, -1, None),
        [(0, 0, 0)],
    )

    assert growth == {
        'initial_unknown_samples': 2,
        'newly_free_samples': 2,
        'minimum_samples_required': 20,
        'passed': False,
    }


def test_map_growth_requires_more_free_cells_not_only_occupied_cells():
    """Observing walls alone must not satisfy exploration coverage growth."""
    check_growth = getattr(MODULE, 'free_map_coverage_increased', None)
    assert callable(check_growth)
    baseline = {'free_cells': 100}

    assert not check_growth(baseline, [{'free_cells': 100, 'occupied_cells': 90}])
    assert check_growth(baseline, [{'free_cells': 101, 'occupied_cells': 1}])


def test_stop_acceptance_rejects_any_nonzero_sample_after_settling():
    """A later zero sample must not hide motion during the Stop window."""
    check_stop = getattr(MODULE, 'post_stop_reference_failures', None)
    assert callable(check_stop)

    failures = check_stop(
        [(1.0, 0.02), (1.5, 0.0), (2.5, 0.0)],
        settled_at=1.0,
        observation_s=1.5,
    )
    assert 'nonzero controller reference appeared after settled Stop' in failures

    assert check_stop(
        [(1.0, 0.0), (1.5, 0.0), (2.0, 0.0), (2.5, 0.0)],
        settled_at=1.0,
        observation_s=1.5,
    ) == []


def test_stop_acceptance_rejects_nonfinite_reference_samples():
    """Non-finite values are invalid controller telemetry, not zero output."""
    check_stop = MODULE.post_stop_reference_failures

    failures = check_stop(
        [(1.0, 0.0), (1.5, math.nan), (2.0, 0.0)],
        settled_at=1.0,
        observation_s=1.0,
    )

    assert 'non-finite controller reference appeared after settled Stop' in failures


def test_stop_acceptance_requires_full_window_sampling_with_bounded_gaps():
    """Two endpoint samples cannot conceal a telemetry gap during Stop."""
    check_stop = MODULE.post_stop_reference_failures

    failures = check_stop(
        [(1.0, 0.0), (3.0, 0.0)],
        settled_at=1.0,
        observation_s=2.0,
    )

    assert 'controller-reference samples do not cover the full Stop window' in failures


def test_scan_endpoint_is_transformed_to_base_frame_at_scan_stamp():
    """Raw finite returns can be compared with support geometry in base frame."""
    transform_point = getattr(MODULE, 'laser_endpoint_in_base', None)
    assert callable(transform_point)
    half_sqrt = math.sqrt(0.5)
    transform = SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=1.0, y=0.0, z=0.1),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=half_sqrt, w=half_sqrt),
    ))

    point = transform_point(transform, distance_m=1.0, angle_rad=0.0)

    assert all(
        math.isclose(actual, expected, abs_tol=1e-9)
        for actual, expected in zip(point, (1.0, 1.0, 0.1))
    )


def test_scan_endpoint_accepts_tf_lookup_transform_stamped():
    """A real TF lookup result can be used to record scan endpoints."""
    import pytest
    geometry_msgs = pytest.importorskip('geometry_msgs.msg')
    stamped = geometry_msgs.TransformStamped()
    stamped.transform.translation.x = 1.0
    stamped.transform.translation.z = 0.1
    stamped.transform.rotation.z = math.sqrt(0.5)
    stamped.transform.rotation.w = math.sqrt(0.5)

    point = MODULE.laser_endpoint_in_base(stamped, distance_m=1.0, angle_rad=0.0)

    assert point == pytest.approx((1.0, 1.0, 0.1))


def test_alignment_uses_recent_truth_when_latest_tf_is_delayed():
    """Use an exact older pair when TF lags the latest ground-truth message."""
    import pytest
    geometry_msgs = pytest.importorskip('geometry_msgs.msg')
    clock = pytest.importorskip('rclpy.clock').Clock()
    tf = geometry_msgs.TransformStamped()
    tf.header.stamp.sec = 10
    tf.transform.rotation.w = 1.0
    tf.transform.translation.x = 2.0

    class DelayedBuffer:
        def lookup_transform(self, target, source, stamp):
            if stamp.nanoseconds != 10_000_000_000:
                raise ValueError('transform not available at this timestamp')
            return tf

    probe = SimpleNamespace(
        latest_truth_stamp_ns=10_500_000_000,
        latest_truth_pose=(9.0, 9.0, 0.0),
        latest_truth_frame_id='world',
        truth_history=[
            {'stamp_ns': 10_000_000_000, 'frame_id': 'world', 'pose': (1.0, 3.0, 0.0)},
            {'stamp_ns': 10_500_000_000, 'frame_id': 'world', 'pose': (9.0, 9.0, 0.0)},
        ],
        map_world_alignment=None,
        map_world_alignment_error=None,
        tf_buffer=DelayedBuffer(),
        get_clock=lambda: clock,
    )

    MODULE.FrontierProbe.update_map_world_alignment(probe)

    assert probe.map_world_alignment['stamp_ns'] == 10_000_000_000
    assert probe.map_world_alignment['tf_stamp_ns'] == 10_000_000_000
    assert probe.map_world_alignment['world_pose'] == (1.0, 3.0, 0.0)
    assert probe.map_world_alignment['map_pose'] == (2.0, 0.0, 0.0)


def test_map_world_anchor_rejects_alignment_older_than_latest_truth():
    """Do not freeze an old anchor when no recent exact TF pair exists."""
    probe = SimpleNamespace(
        latest_truth_stamp_ns=12_000_000_000,
        sim_clock_ns=12_000_000_000,
        map_world_alignment={
            'stamp_ns': 10_000_000_000,
            'map_pose': (0.0, 0.0, 0.0),
            'world_pose': (0.0, 0.0, 0.0),
        },
        map_world_transform=None,
        initial_map_world_alignment=None,
    )

    assert not MODULE.FrontierProbe.freeze_map_world_transform(probe)
    assert probe.map_world_transform is None


def test_stopped_exploration_fails_acceptance_immediately_with_reason():
    """An unexpected safety stop must not be mistaken for a 20-minute timeout."""
    assert MODULE.unexpected_terminal_state('stopped', 0) == (
        'exploration entered stopped before the acceptance harness requested '
        'Stop (distinct_goals=0)'
    )
    assert MODULE.unexpected_terminal_state('paused', 0) is None
    assert MODULE.unexpected_terminal_state('stopped', 2) is not None
    assert MODULE.unexpected_terminal_state(
        'stopped', 2, stop_requested=True,
    ) is None


def test_terminal_frontier_state_after_two_goals_fails_before_stop():
    """Two selected goals do not excuse a blocked or completed early session."""
    for state in ('blocked', 'completed', 'failed'):
        assert MODULE.unexpected_terminal_state(state, 2) == (
            f'exploration entered {state} before the acceptance harness '
            'requested Stop (distinct_goals=2)'
        )


def test_harness_waits_for_partition_map_growth_before_requesting_stop():
    """The deliberate Stop must not truncate the required hidden-room mapping."""
    should_stop = getattr(MODULE, 'should_request_acceptance_stop', None)
    assert callable(should_stop)

    shared = {
        'distinct_goal_count': 2,
        'successful_goal_count': 1,
        'current_goal_active': True,
    }
    assert not should_stop(
        **shared,
        hidden_region_growth={
            'initial_unknown_samples': 110,
            'newly_free_samples': 19,
            'minimum_samples_required': 20,
            'passed': False,
        },
    )
    assert should_stop(
        **shared,
        hidden_region_growth={
            'initial_unknown_samples': 110,
            'newly_free_samples': 20,
            'minimum_samples_required': 20,
            'passed': True,
        },
    )


def test_simulation_slam_grid_matches_observed_lds02rr_beam_spacing():
    """The map cell width must match the measured near-range scan spacing."""
    slam_config = SCRIPT.parents[2] / 'ros2_ws/src/vehicle_localization/config/slam.yaml'
    parameters = MODULE.yaml.safe_load(slam_config.read_text(encoding='utf-8'))

    assert parameters['slam_toolbox']['ros__parameters']['resolution'] == 0.05


def test_goal_cell_uses_rotated_map_origin():
    """World-to-grid lookup applies the occupancy grid origin yaw."""
    grid = {
        'width': 2,
        'height': 2,
        'resolution_m': 1.0,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 1.5707963267948966,
        'cells': (0, -1, 100, 0),
    }

    assert MODULE.world_cell_value(grid, -0.5, 0.5) == 0
    assert MODULE.world_cell_value(grid, 0.5, 0.5) is None


def test_pose_diagnostics_report_cell_and_clearance_context():
    """Blocked starts can be traced to map cells or available clearance."""
    grid = {
        'width': 3,
        'height': 3,
        'resolution_m': 0.5,
        'origin_x': 0.0,
        'origin_y': 0.0,
        'origin_yaw': 0.0,
        'cells': (100, 0, 0, 0, 0, 0, 0, 0, -1),
    }

    diagnostics = MODULE.pose_map_diagnostics(grid, (0.75, 0.75))

    assert diagnostics['cell_value'] == 0
    assert diagnostics['edge_clearance_m'] == 0.75
    assert diagnostics['conservative_cell_clearance_m'] == 0.146
    assert diagnostics['nearest_nonfree_cell_center_m'] == 0.707
    neighborhood = diagnostics['neighborhood_cells_5x5']
    assert neighborhood[2][2] == 0
    assert neighborhood[1][1] == 100
    assert neighborhood[3][3] == -1
    local_window = diagnostics['local_map_window_1m']
    assert local_window['rows_y_descending'] == ['..?', '...', '#..']
    assert local_window['codes']['?'] == 'unknown'


def test_gateway_session_keeps_last_fresh_pose_when_snapshot_goes_stale():
    """Keep the last usable map-frame pose after a stale snapshot arrives."""
    session = MODULE.GatewaySession(None)
    session.consume({
        'type': 'snapshot',
        'payload': {'pose': {'x': 1.25, 'y': -0.5, 'yaw': 0.2}},
    })
    session.consume({'type': 'snapshot', 'payload': {'pose': None}})

    assert session.last_fresh_pose == {'x': 1.25, 'y': -0.5, 'yaw': 0.2}


def test_goals_are_distinct_by_reachable_separation():
    """Repeated nearby poses do not count as separate exploration goals."""
    points = [{'x': 1.0, 'y': 2.0, 'yaw': 0.0}]

    assert not MODULE.distinct_goal(points, {'x': 1.1, 'y': 2.0, 'yaw': 0.0})
    assert MODULE.distinct_goal(points, {'x': 1.3, 'y': 2.0, 'yaw': 0.0})


def test_frontier_world_has_bounded_rooms_and_collision_geometry():
    """The test course has bounded rooms and an intentionally sealed pocket."""
    sys.path.insert(0, str(SCRIPT.parents[2] / 'tools' / 'simulation'))
    from sdf_geometry import parse_world_geometry

    world = SCRIPT.parents[2] / 'ros2_ws/src/vehicle_simulation/worlds/frontier_exploration.sdf'
    geometry = parse_world_geometry(world)

    assert len(geometry.walls) == 4
    assert {box.model_name for box in geometry.obstacles} >= {
        'partition_entry_west', 'hall_west', 'north_partition_lower',
        'sealed_pocket_south', 'south_room_obstacle', 'starter_room_west',
        'starter_room_east', 'starter_room_south',
    }
    starter_walls = {
        box.model_name: box for box in geometry.obstacles
        if box.model_name.startswith('starter_room_')
    }
    lidar_model = SCRIPT.parents[2] / (
        'ros2_ws/src/vehicle_description/urdf/vehicle.urdf.xacro'
    )
    lidar = next(
        node for node in ET.parse(lidar_model).getroot().iter('sensor')
        if node.get('name') == 'lidar'
    )
    max_range = float(lidar.findtext('./lidar/range/max'))
    lidar_start = (0.19, -1.0)
    for wall in starter_walls.values():
        distance_x = max(0.0, abs(lidar_start[0] - wall.x) - wall.size_x / 2)
        distance_y = max(0.0, abs(lidar_start[1] - wall.y) - wall.size_y / 2)
        assert math.hypot(distance_x, distance_y) < max_range


def test_frontier_shell_keeps_launch_and_acceptance_logs_separate():
    """Acceptance output must not truncate the live ROS/Gazebo launch log."""
    shell_script = SCRIPT.with_suffix('.sh').read_text(encoding='utf-8')

    assert 'start_stack frontier-exploration.launch' in shell_script
    assert 'tee "${LOG_DIR}/frontier-exploration.acceptance.log"' in shell_script


def test_gateway_readiness_timeout_reports_the_last_reason():
    """A failed preflight should include the gateway's current readiness reason."""
    import asyncio

    session = MODULE.GatewaySession.__new__(MODULE.GatewaySession)
    session.exploration = {
        'state': 'idle',
        'canStart': False,
        'readinessReason': 'LiDAR scan is stale',
    }

    async def receive_one(*_, **__):
        return None

    session.receive_one = receive_one

    async def wait_for_readiness():
        await session.wait_for(None, lambda: False, 0.0, 'Auto Mapping readiness')

    try:
        asyncio.run(wait_for_readiness())
    except TimeoutError as error:
        assert 'LiDAR scan is stale' in str(error)
    else:
        raise AssertionError('readiness timeout unexpectedly succeeded')
