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

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[4]
PROFILES = (
    ROOT / 'ros2_ws' / 'src' / 'vehicle_navigation' / 'rviz' / 'navigation.rviz',
    ROOT / 'ros2_ws' / 'src' / 'vehicle_bringup' / 'rviz' / 'robot_mapping.rviz',
)


class RVizOperatorPanelConfigurationTest(unittest.TestCase):
    def test_both_profiles_load_the_shared_operator_panel(self):
        for profile in PROFILES:
            with self.subTest(profile=profile):
                content = profile.read_text(encoding='utf-8')
                panels = content.split('Visualization Manager:', 1)[0]
                self.assertIn('Class: vehicle_rviz_control/OperatorPanel', panels)

    def test_navigation_profile_keeps_motion_commands_on_gateway(self):
        content = PROFILES[0].read_text(encoding='utf-8')
        self.assertNotIn('nav2_rviz_plugins/Navigation 2', content)
        self.assertNotIn('nav2_rviz_plugins/GoalTool', content)
        self.assertNotIn('Topic: /initialpose', content)
        self.assertIn('Class: rviz_default_plugins/SetInitialPose', content)
        self.assertIn('Topic: /operator/map_alignment_pose', content)

    def test_mapping_profile_uses_a_dedicated_graphical_alignment_pose_topic(self):
        content = PROFILES[1].read_text(encoding='utf-8')
        self.assertIn('Value: /operator/saved_map', content)
        self.assertIn('Class: rviz_default_plugins/SetInitialPose', content)
        self.assertIn('Topic: /operator/map_alignment_pose', content)
        self.assertNotIn('Topic: /initialpose', content)

    def test_navigation_profile_previews_saved_map_for_auto_mapping_extension(self):
        content = PROFILES[0].read_text(encoding='utf-8')
        self.assertIn('Name: Saved Map Preview', content)
        self.assertIn('Value: /operator/saved_map', content)

    def test_panel_uses_autonomy_status_and_guarded_commands(self):
        source = (ROOT / 'ros2_ws' / 'src' / 'vehicle_rviz_control' / 'src'
                  / 'operator_panel.cpp').read_text(encoding='utf-8')
        for value in ('autonomy', 'start_mapping', 'resume_mapping', 'stop_autonomy',
                      'remove_working_map', 'operator_return_home', 'operator_navigate_goal'):
            self.assertIn(value, source)
        for value in (
            'teleop_heartbeat', 'Claim control', 'Release control', 'Navigation goal · map frame',
        ):
            self.assertNotIn(value, source)
        self.assertIn('QMessageBox::question', source)
        self.assertIn('alignment_pose_valid_', source)
        self.assertIn('preview_map_id_', source)

    def test_stop_clears_pending_motion_before_claim_returns(self):
        source = (ROOT / 'ros2_ws/src/vehicle_rviz_control/src/operator_panel.cpp').read_text()
        dispatch = source.split('void OperatorPanel::sendCommand', 1)[1].split(
            'void OperatorPanel::onRenew', 1)[0]
        self.assertIn('if (claim_pending_ &&', dispatch)
        self.assertLess(dispatch.index('pending_claim_command_ = QJsonObject();'),
                        dispatch.index('if (lease_id_.isEmpty())'))
        self.assertIn('if (!pending.isEmpty())', dispatch)

    def test_extra_buffer_uses_confirmed_firmware_state_and_expires(self):
        source = (ROOT / 'ros2_ws/src/vehicle_rviz_control/src/operator_panel.cpp').read_text()
        self.assertIn('/robot/drive/extra_buffer_state', source)
        self.assertIn('extra_buffer_cm_->setRange(0, 20)', source)
        self.assertIn('Extra LiDAR buffer: Unavailable', source)
        self.assertIn('confirmed_extra_buffer_cm_ = -1;', source)
        self.assertIn('&OperatorPanel::clearExtraBuffer', source)
        self.assertIn('set_extra_buffer', source)
        self.assertNotIn('disable_safety', source)


if __name__ == '__main__':
    unittest.main()
