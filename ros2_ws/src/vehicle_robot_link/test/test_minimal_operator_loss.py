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

"""Regression for the no-automatic-return real-robot profile, without ROS I/O."""

import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest


def _method(name):
    source = Path(__file__).resolve().parents[1] / 'vehicle_robot_link/nav_supervisor.py'
    tree = ast.parse(source.read_text())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                and n.name == 'NavSupervisor')
    method = next(n for n in node.body if isinstance(n, ast.FunctionDef)
                  and n.name == name)
    ns = {'math': math, 'time': SimpleNamespace(monotonic=lambda: 10.0,
                                                  monotonic_ns=lambda: 10_000_000_000),
          'GoalResponse': SimpleNamespace(ACCEPT='accept', REJECT='reject'),
          '_Goal': object}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), ns)
    return ns[name]


def _quiet_logger():
    return SimpleNamespace(warning=lambda _: None)


def _quiet_warn(*_args, **_kwargs):
    return None


class MinimalOperatorLossTest(unittest.TestCase):

    def test_operator_loss_never_dispatches_home(self):
        # Healthy ESP32 feedback cannot replace a lost operator lease.
        stopped = []
        node = SimpleNamespace(
            _drive_at=9.9, _drive={'armed': True}, _present_until=4.0,
            _link_fault=False, _degraded_since=None, _collision_blocked=False,
            _goal=SimpleNamespace(cancel=False, output_timeout=lambda now: None),
            _navigation_missing=lambda **_: (),
            _stop_goal=lambda reason, *_args, **_kwargs: stopped.append(reason),
        )
        _method('_evaluate')(node)
        self.assertEqual(stopped, ['operator_lease_expired'])

    def test_goal_is_rejected_until_operator_is_present(self):
        node = SimpleNamespace(
            _present_until=4.0, _goal=None, _link_fault=False, _collision_blocked=False,
            _navigation_missing=lambda **_: (),
            _warn=_quiet_warn,
            get_logger=_quiet_logger,
        )
        node._admission_blocker = _method('_admission_blocker').__get__(node)
        self.assertEqual(_method('_admit_goal')(node, object()), 'reject')

    def test_real_launch_disables_automatic_return(self):
        src = Path(__file__).resolve().parents[2]
        path = src / "vehicle_bringup/launch/robot_mapping.launch.py"
        root = ast.parse(path.read_text())
        executables = {
            kw.value.value for node in ast.walk(root) if isinstance(node, ast.Call)
            for kw in node.keywords if kw.arg == 'executable'
            and isinstance(kw.value, ast.Constant)
        }
        self.assertIn('nav_supervisor', executables)
        self.assertNotIn('return_home', executables)

    def test_real_profile_has_no_legacy_return_home_service(self):
        path = Path(__file__).resolve().parents[1] / 'vehicle_robot_link/nav_supervisor.py'
        tree = ast.parse(path.read_text())
        literals = {node.value for node in ast.walk(tree) if isinstance(node, ast.Constant)
                    and isinstance(node.value, str)}
        self.assertIn('/robot/navigation/stop', literals)
        self.assertFalse(any(item.startswith('/robot/return_home') for item in literals))

    def test_stop_cancels_a_late_downstream_acceptance(self):
        calls = []
        goal = SimpleNamespace(handle=None, cancel=False)
        node = SimpleNamespace(
            _goal=goal, _publish_velocity=lambda twist: calls.append('zero'),
            _revoke_goal_epoch=lambda current: None,
        )
        node._cancel_upstream = lambda current: calls.append('cancel')
        node._log_goal_stop = lambda *_args, **_kwargs: None
        stop = _method('_stop_goal')
        # No ROS I/O: a Twist constructor is sufficient to exercise the zero path.
        stop.__globals__['Twist'] = object
        stop(node)
        result_future = SimpleNamespace(add_done_callback=lambda _: None)
        late_handle = SimpleNamespace(accepted=True, get_result_async=lambda: result_future)
        _method('_on_accepted')(node, goal, SimpleNamespace(result=lambda: late_handle))
        self.assertTrue(goal.cancel)
        self.assertEqual(calls, ['zero', 'cancel'])

    def test_dragged_goal_uses_map_and_operator_lease(self):
        pose = SimpleNamespace(
            position=SimpleNamespace(x=0.25, y=0.0, z=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )
        goal = SimpleNamespace(
            pose=SimpleNamespace(header=SimpleNamespace(frame_id='odom'), pose=pose),
            behavior_tree='',
        )
        node = SimpleNamespace(_goal=None, _link_fault=False, _present_until=11.0,
                               _collision_blocked=False, _handoff_pending=False,
                               _navigation_missing=lambda **_: (),
                               _warn=_quiet_warn,
                               get_logger=_quiet_logger)
        node._fence = SimpleNamespace(path=SimpleNamespace(exists=lambda: False))
        node._admission_blocker = _method('_admission_blocker').__get__(node)
        admit = _method('_admit_goal')
        self.assertEqual(admit(node, goal), 'reject')
        goal.pose.header.frame_id = 'map'
        self.assertEqual(admit(node, goal), 'accept')
        node._collision_blocked = True
        self.assertEqual(admit(node, goal), 'reject')
        node._collision_blocked = False
        goal.behavior_tree = 'return_home_nav.xml'
        self.assertEqual(admit(node, goal), 'reject')
        goal.behavior_tree = ''
        pose.position.x = float('nan')
        self.assertEqual(admit(node, goal), 'reject')
        pose.position.x = 0.25
        node._present_until = 9.0
        self.assertEqual(admit(node, goal), 'reject')
