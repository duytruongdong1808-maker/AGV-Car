"""RViz mission lifecycle regressions without a ROS executor."""
import ast
from concurrent.futures import Future
from pathlib import Path
from threading import RLock
from types import SimpleNamespace
import unittest

from vehicle_dashboard_gateway.exploration import ExplorationRun
from vehicle_dashboard_gateway.frontier import Viewpoint


def gateway_methods(*names):
    path = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'
    code = ast.parse(path.read_text(encoding='utf-8'))
    gateway = next(node for node in code.body if isinstance(node, ast.ClassDef)
                   and node.name == 'DashboardGateway')
    scope = {}
    exec(compile(ast.Module(
        body=[method for method in gateway.body if getattr(method, 'name', None) in names],
        type_ignores=[]), str(path), 'exec'), scope)
    return [scope[name] for name in names]


class RvizMappingLifecycleTest(unittest.TestCase):
    def test_resume_keeps_attempted_points_and_active_budget_without_reusing_goal(self):
        old = ExplorationRun()
        self.assertTrue(old.start(session_id=1, now=10.0, map_receipt=1))
        old.observe_map(map_receipt=2, now=11.0)
        self.assertTrue(old.begin_goal(Viewpoint(1.0, 1.0, 0.0), 'old', 12.0))
        old.goal_response(
            'old', accepted=False, now=13.0, map_receipt=2,
        )
        progress = old.progress(14.0)
        replacement = ExplorationRun()
        self.assertTrue(replacement.start(
            session_id=2, now=30.0, map_receipt=3, progress=progress,
        ))
        self.assertEqual(replacement.attempted_xy, ((1.0, 1.0),))
        self.assertEqual(replacement.attempts, 1)
        self.assertEqual(replacement.started_at, 26.0)
        self.assertIsNone(replacement.current_goal_id)
        self.assertTrue(replacement.waiting_for_map)

    def test_advance_requires_fresh_scan_and_map_from_stationary_period(self):
        check, = gateway_methods('_rviz_bootstrap_sensing_ready')
        node = SimpleNamespace(
            _lock=RLock(), _stationary_since_ros_ns=120_000_000_000,
            _scan_stamp_ns=119_000_000_000, _map_ros_stamp_ns=121_000_000_000,
            _map_base_stamp_ns=121_000_000_000,
            _last_seen={'odom': 121.0},
            _teleop=SimpleNamespace(gate=SimpleNamespace(
                is_fresh=lambda source, now, seen: now - seen[source] < 1.0,
            )),
        )
        run = {'started_ros_ns': 120_000_000_000}
        self.assertFalse(check(node, run, 121.0))
        node._scan_stamp_ns = 121_000_000_000
        self.assertTrue(check(node, run, 121.0))
        self.assertFalse(check(node, run, 124.0))
        node._stationary_since_ros_ns = None
        self.assertFalse(check(node, run, 121.0))

    def test_reset_ignores_messages_stamped_before_service_confirmation(self):
        check, = gateway_methods('_rviz_reset_has_fresh_map')
        node = SimpleNamespace(
            _lock=RLock(), _map_receipt=5, _map={'data': (0,)},
            _map_ros_stamp_ns=20, _slam_graph_stamp_ns=22, _slam_graph_node_count=1,
        )
        run = {'reset_receipt': 4, 'reset_confirmed_ros_ns': 21}
        self.assertFalse(check(node, run))
        node._map_ros_stamp_ns = 22
        self.assertTrue(check(node, run))
        node._slam_graph_stamp_ns = 20
        self.assertFalse(check(node, run))
        node._slam_graph_node_count = 2
        node._slam_graph_stamp_ns = 23
        self.assertFalse(check(node, run))

    def test_return_waits_for_late_arm_before_confirming_handoff(self):
        settle, = gateway_methods('_settle_rviz_handoff')
        pending = Future()
        run = {'state': 'returning', 'terminal': 'stopped', 'settling_arm_future': pending}
        node = SimpleNamespace(
            _mode='simulation', _runtime_mode_motion_settled=lambda _: True,
            _rviz_coverage=object(),
        )
        settle(node, run, 10.0)
        self.assertEqual(run['state'], 'returning')
        pending.set_result(SimpleNamespace(success=True))
        settle(node, run, 11.0)
        self.assertEqual(run['state'], 'stopped')


if __name__ == '__main__':
    unittest.main()
