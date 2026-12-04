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
from pathlib import Path
from types import SimpleNamespace
import unittest

from vehicle_robot_link.return_home import ReturnHomePolicy


def _method(name):
    source = Path(__file__).resolve().parents[1] / 'vehicle_robot_link/return_home_node.py'
    tree = ast.parse(source.read_text())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                and n.name == 'ReturnHomeNode')
    method = next(n for n in node.body if isinstance(n, ast.FunctionDef)
                  and n.name == name)
    ns = {'time': SimpleNamespace(monotonic=lambda: 10.0),
          'GoalResponse': SimpleNamespace(ACCEPT='accept', REJECT='reject'),
          '_Goal': object}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), ns)
    return ns[name]


class MinimalOperatorLossTest(unittest.TestCase):

    def test_operator_loss_never_dispatches_home(self):
        # Recreate a qualified outage with healthy ESP32 feedback and a known Home.
        policy = ReturnHomePolicy()
        policy.update(0.0, armed=True, present=True, pose={'x': 1., 'y': 2., 'yaw': 0.})
        policy.update(4.0, armed=True, present=False)
        sent, stopped = [], []
        node = SimpleNamespace(
            _drive_at=9.9, _drive={'armed': True}, _present_until=4.0,
            _policy=policy, _allow_return_home=False,
            _goal=SimpleNamespace(cancel=False, dashboard=object(), managed_return_home=False),
            _downstream=object(), _navigation_missing=lambda *_: (),
            _begin_return=lambda reason: sent.append(reason),
            _stop_goal=lambda: stopped.append(True),
        )
        _method('_evaluate')(node)
        self.assertEqual(sent, [])
        self.assertEqual(stopped, [True])

    def test_goal_is_rejected_until_operator_is_present(self):
        node = SimpleNamespace(
            _allow_return_home=False, _present_until=4.0,
            _managed_home=None, _goal=None,
            _policy=SimpleNamespace(armed=True, returning=False),
            _navigation_missing=lambda **_: (),
        )
        self.assertEqual(_method('_admit_goal')(node, object()), 'reject')

    def test_real_launch_disables_automatic_return(self):
        path = Path(__file__).resolve().parents[2] / 'vehicle_bringup/launch/robot_mapping.launch.py'
        root = ast.parse(path.read_text())
        entries = [(node, key) for node in ast.walk(root) if isinstance(node, ast.Dict)
                   for key in node.keys if isinstance(key, ast.Constant)
                   and key.value == 'allow_return_home']
        self.assertEqual(len(entries), 1)
        config, key = entries[0]
        self.assertIs(ast.literal_eval(config.values[config.keys.index(key)]), False)

    def test_real_profile_rejects_legacy_return_home_service(self):
        node = SimpleNamespace(
            _allow_return_home=False,
            _downstream=SimpleNamespace(server_is_ready=lambda: True),
            _navigation_missing=lambda **_: ('fallback admission',),
        )
        self.assertEqual(_method('_begin_return')(node, 'manual'),
                         'Return Home is disabled for this profile')

    def test_stop_cancels_a_late_downstream_acceptance(self):
        calls = []
        goal = SimpleNamespace(handle=None, cancel=False)
        node = SimpleNamespace(_goal=goal, _velocity=SimpleNamespace(
            publish=lambda twist: calls.append('zero')))
        node._cancel_upstream = lambda current: calls.append('cancel')
        stop = _method('_stop_goal')
        # No ROS I/O: a Twist constructor is sufficient to exercise the zero path.
        stop.__globals__['Twist'] = object
        stop(node)
        result_future = SimpleNamespace(add_done_callback=lambda _: None)
        late_handle = SimpleNamespace(accepted=True, get_result_async=lambda: result_future)
        _method('_on_accepted')(node, goal, SimpleNamespace(result=lambda: late_handle))
        self.assertTrue(goal.cancel)
        self.assertEqual(calls, ['zero', 'cancel'])
