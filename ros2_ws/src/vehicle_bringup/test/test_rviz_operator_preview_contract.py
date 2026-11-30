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

import ast
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[4]
LAUNCH = ROOT / 'ros2_ws/src/vehicle_bringup/launch/rviz_operator_preview.launch.py'
MOCK = ROOT / 'ros2_ws/src/vehicle_bringup/scripts/rviz_operator_preview_mock.py'


class RvizOperatorPreviewContractTest(unittest.TestCase):
    def test_launch_isolated_domain_starts_only_mock_and_rviz(self):
        self.assertTrue(LAUNCH.is_file(), 'offline preview launch is missing')
        tree = ast.parse(LAUNCH.read_text(encoding='utf-8'))
        calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)]
        node_packages = {
            keyword.value.value
            for call in calls if isinstance(call.func, ast.Name) and call.func.id == 'Node'
            for keyword in call.keywords
            if keyword.arg == 'package' and isinstance(keyword.value, ast.Constant)
        }

        self.assertEqual(node_packages, {'vehicle_bringup', 'rviz2'})
        self.assertIn('SetEnvironmentVariable', {
            call.func.id for call in calls if isinstance(call.func, ast.Name)
        })
        self.assertIn('ROS_DOMAIN_ID', LAUNCH.read_text(encoding='utf-8'))
        self.assertIn('mock', LAUNCH.read_text(encoding='utf-8'))

    def test_mock_state_is_explicitly_offline_and_hardware_commands_reject(self):
        self.assertTrue(MOCK.is_file(), 'offline preview mock is missing')
        source = MOCK.read_text(encoding='utf-8')
        self.assertIn('offline_preview', source)
        self.assertIn('OFFLINE PREVIEW', source)
        self.assertIn('hardware commands are disabled', source)


if __name__ == '__main__':
    unittest.main()
