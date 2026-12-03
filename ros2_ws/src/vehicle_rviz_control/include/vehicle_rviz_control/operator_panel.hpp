// Copyright 2026 Truong Dong Duy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <QJsonObject>
#include <QSet>
#include <QString>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>
#include <vehicle_operator_interfaces/srv/claim_operator.hpp>
#include <vehicle_operator_interfaces/srv/operator_command.hpp>
#include <vehicle_operator_interfaces/srv/release_operator.hpp>
#include <vehicle_operator_interfaces/srv/renew_operator.hpp>

class QLabel;
class QComboBox;
class QPushButton;
class QDoubleSpinBox;
class QSlider;
class QTimer;
class QEvent;

namespace vehicle_rviz_control
{

class OperatorPanel final : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit OperatorPanel(QWidget * parent = nullptr);
  ~OperatorPanel() override;

  void onInitialize() override;

protected:
  bool eventFilter(QObject * watched, QEvent * event) override;

private Q_SLOTS:
  void onClaim();
  void onRelease();
  void onRenew();
  void onKeyboardTick();
  void updateState(const QString & json);
  void updateReply(const QString & json);
  void updateMapManager(const QString & json);
  void updateAlignmentPose(const QString & json);
  void updateNavGoalCandidate(const QString & json);

Q_SIGNALS:
  void stateMessage(const QString & json);
  void replyMessage(const QString & json);
  void mapManagerMessage(const QString & json);
  void alignmentPoseMessage(const QString & json);
  void navGoalCandidateMessage(const QString & json);

private:
  void sendCommand(QJsonObject command);
  void sendHeartbeat();
  void clearKeys();
  void setReadOnly(bool read_only);
  void setStatus(const QString & text);
  void refreshMapControls();
  void refreshSourceControls();
  QString nextRequestId();
  bool hasLease() const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<vehicle_operator_interfaces::srv::ClaimOperator>::SharedPtr claim_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::RenewOperator>::SharedPtr renew_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::ReleaseOperator>::SharedPtr release_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::OperatorCommand>::SharedPtr command_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_manager_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reply_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    alignment_pose_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
    nav_goal_candidate_subscriber_;

  QString client_id_;
  QString lease_id_;
  QString current_mode_;
  QString current_drive_mode_;
  QString current_control_source_{QStringLiteral("unavailable")};
  QString source_switch_status_{QStringLiteral("unavailable")};
  QString map_manager_mode_;
  QString runtime_mode_;
  QString runtime_mode_status_;
  QString runtime_mode_reason_;
  QString preview_map_name_;
  QString preview_map_id_;
  QString preview_status_;
  QString extend_reason_;
  QString pending_request_id_;
  quint64 request_counter_{0};
  QSet<int> held_keys_;
  bool renew_pending_{false};
  bool map_can_preview_{false};
  bool map_can_extend_{false};
  bool map_can_load_{false};
  bool map_can_set_initial_pose_{false};
  bool runtime_mode_enabled_{false};
  bool runtime_mode_requires_mapping_restart_{false};
  bool read_only_{true};
  bool alignment_pose_valid_{false};
  bool current_armed_{false};
  bool current_ps4_status_known_{false};
  bool manual_clearance_ready_{false};
  bool button_motion_active_{false};
  double button_forward_{0.0};
  double button_strafe_{0.0};
  double button_yaw_{0.0};
  double alignment_x_{0.0};
  double alignment_y_{0.0};
  double alignment_yaw_{0.0};

  QLabel * ownership_label_{};
  QLabel * offline_preview_label_{};
  QLabel * control_source_status_label_{};
  QLabel * ps4_status_label_{};
  QLabel * manual_clearance_status_label_{};
  QLabel * speed_label_{};
  QLabel * diagnostics_label_{};
  QLabel * state_label_{};
  QLabel * status_label_{};
  QPushButton * claim_button_{};
  QPushButton * release_button_{};
  QPushButton * arm_button_{};
  QPushButton * disarm_button_{};
  QPushButton * manual_button_{};
  QPushButton * auto_button_{};
  QPushButton * lidar_start_button_{};
  QPushButton * lidar_stop_button_{};
  QPushButton * explore_start_button_{};
  QPushButton * explore_pause_button_{};
  QPushButton * explore_resume_button_{};
  QPushButton * explore_stop_button_{};
  QPushButton * navigate_button_{};
  QPushButton * cancel_navigation_button_{};
  QPushButton * stop_button_{};
  QPushButton * rotate_left_button_{};
  QPushButton * rotate_right_button_{};
  QPushButton * diagnostics_toggle_{};
  QPushButton * set_home_button_{};
  QPushButton * return_home_button_{};
  QPushButton * cancel_home_button_{};
  QPushButton * save_map_button_{};
  QPushButton * load_map_button_{};
  QPushButton * extend_map_button_{};
  QPushButton * preview_map_button_{};
  QLabel * map_preview_label_{};
  QLabel * runtime_mode_label_{};
  QPushButton * switch_map_mode_button_{};
  QComboBox * saved_map_combo_{};
  QComboBox * control_source_combo_{};
  QSlider * speed_slider_{};
  QPushButton * set_initial_pose_button_{};
  QDoubleSpinBox * pose_x_{};
  QDoubleSpinBox * pose_y_{};
  QDoubleSpinBox * pose_yaw_{};
  QDoubleSpinBox * manual_clearance_spin_{};
  QDoubleSpinBox * sigma_x_{};
  QDoubleSpinBox * sigma_y_{};
  QDoubleSpinBox * sigma_yaw_{};
  QDoubleSpinBox * goal_x_{};
  QDoubleSpinBox * goal_y_{};
  QDoubleSpinBox * goal_yaw_{};
  QTimer * renew_timer_{};
  QTimer * keyboard_timer_{};
};

}  // namespace vehicle_rviz_control
