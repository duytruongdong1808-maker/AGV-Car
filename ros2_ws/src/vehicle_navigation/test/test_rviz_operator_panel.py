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
        self.assertIn('Class: vehicle_rviz_control/GuardedNavGoalTool', content)

    def test_real_profiles_have_no_saved_map_tool_or_display(self):
        for profile in PROFILES:
            content = profile.read_text(encoding='utf-8')
            self.assertNotIn('/operator/saved_map', content)
            self.assertNotIn('/operator/map_alignment_pose', content)
            self.assertNotIn('Class: rviz_default_plugins/SetInitialPose', content)

    def test_panel_displays_terminal_mission_state_and_reason(self):
        source = (ROOT / 'ros2_ws' / 'src' / 'vehicle_rviz_control' / 'src'
                  / 'operator_panel.cpp').read_text(encoding='utf-8')
        self.assertIn('state.value(QStringLiteral("mission"))', source)
        self.assertNotIn('"resume_navigation"', source)
        self.assertNotIn('"resume_goal"', source)
        self.assertIn('mission.value(QStringLiteral("reason"))', source)

    def test_status_panel_exposes_usb_source_scan_and_odometry_freshness(self):
        source = (ROOT / 'ros2_ws' / 'src' / 'vehicle_rviz_control' / 'src'
                  / 'operator_panel.cpp').read_text(encoding='utf-8')
        for field in ('transport', 'control_source'):
            self.assertIn(f'state.value(QStringLiteral("{field}"))', source)
        for field in ('scan_age_s', 'odometry_age_s'):
            self.assertIn(f'health.value(QStringLiteral("{field}"))', source)
        self.assertIn('Auto locked', source)

    def test_panel_exposes_only_live_mapping_and_supervised_motion(self):
        source = (ROOT / 'ros2_ws/src/vehicle_rviz_control/src/operator_panel.cpp').read_text()
        for command in ('save_map', 'load_map', 'extend_map', 'return_home',
                        'start_exploration'):
            self.assertNotIn('"' + command + '"', source)
        self.assertIn('beginSourceHandoff(QStringLiteral("rviz"))', source)
        self.assertIn('beginSourceHandoff(QStringLiteral("ps4"))', source)
        self.assertIn('source_reply_ok_ && current_control_source_ == source_target_', source)
        self.assertIn('return !observe_only_ && source_target_.isEmpty() && hasLease()', source)
        for command in ('soft_stop', 'lidar_motor', 'drive_arm', 'drive_disarm', 'navigate_goal'):
            self.assertIn('"' + command + '"', source)
        self.assertIn('key_event->key() == Qt::Key_Space', source)
        self.assertNotIn('"teleop_heartbeat"', source)

    def test_waiting_mission_blocks_start_without_resuming(self):
        source = (ROOT / 'ros2_ws/src/vehicle_rviz_control/src/operator_panel.cpp').read_text()
        ready = source.split('bool OperatorPanel::canStart() const', 1)[1]
        ready = ready.split('void OperatorPanel::showGoalPreview', 1)[0]
        self.assertIn('!mission_active_', ready)
        self.assertIn('mission_label == QStringLiteral("waiting_for_obstacle")', source)

    def test_drag_stages_goal_and_only_start_dispatches_it(self):
        source = (ROOT / 'ros2_ws/src/vehicle_rviz_control/src/operator_panel.cpp').read_text()
        candidate = source.split('void OperatorPanel::updateNavGoalCandidate', 1)[1]
        candidate = candidate.split('void OperatorPanel::updateReply', 1)[0]
        self.assertIn('selected_goal_ = QJsonObject', candidate)
        self.assertIn('showGoalPreview();', candidate)
        self.assertNotIn('sendCommand(', candidate)
        stop = source.split('void OperatorPanel::onStop()', 1)[1]
        stop = stop.split('void OperatorPanel::abortStart', 1)[0]
        self.assertIn('resetStart();', stop)
        self.assertNotIn('lidar_motor', stop)
        self.assertIn('WindowDeactivate', source)


if __name__ == '__main__':
    unittest.main()
