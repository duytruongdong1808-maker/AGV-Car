"""Unit checks for frontier simulation acceptance measurements."""

import importlib.util
import math
import sys
from pathlib import Path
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
