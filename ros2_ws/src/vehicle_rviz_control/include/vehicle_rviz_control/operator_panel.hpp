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
#include "vehicle_rviz_control/start_sequence.hpp"
#include <QString>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>
#include <vehicle_operator_interfaces/srv/claim_operator.hpp>
#include <vehicle_operator_interfaces/srv/operator_command.hpp>
#include <vehicle_operator_interfaces/srv/release_operator.hpp>
#include <vehicle_operator_interfaces/srv/renew_operator.hpp>
#include <visualization_msgs/msg/marker.hpp>

class QComboBox;
class QLabel;
class QPushButton;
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
  void onStart();
  void onStop();
  void updateState(const QString & json);
  void updateReply(const QString & json);
  void updateMapManager(const QString & json);
  void updateNavGoalCandidate(const QString & json);

Q_SIGNALS:
  void stateMessage(const QString & json);
  void replyMessage(const QString & json);
  void mapManagerMessage(const QString & json);
  void navGoalCandidateMessage(const QString & json);

private:
  QString sendCommand(QJsonObject command);
  void resetStart();
  void showGoalPreview();
  void abortStart(const QString & reason);
  void advanceStart();
  bool canStart() const;
  void setReadOnly(bool read_only);
  void setStatus(const QString & text);
  void refreshMapControls();
  bool sourceStateFresh() const;
  bool canSwitchSource(const QString & target) const;
  void requestSourceSwitch(const QString & target);
  void finishSourceSwitch(const QString & message);
  void checkSourceSwitchConfirmation();
  void refreshSourceControls();
  QString nextRequestId();
  bool hasLease() const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<vehicle_operator_interfaces::srv::ClaimOperator>::SharedPtr claim_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::RenewOperator>::SharedPtr renew_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::ReleaseOperator>::SharedPtr release_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::OperatorCommand>::SharedPtr command_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reply_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_manager_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
    nav_goal_candidate_subscriber_;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr preview_publisher_;

  QString client_id_;
  QString lease_id_;
  QString current_mode_;
  QString current_drive_mode_;
  QString current_control_source_{QStringLiteral("unavailable")};
  QString source_switch_status_{QStringLiteral("unavailable")};
  QString pending_request_id_;
  QString source_request_id_;
  QString source_target_;
  bool source_acknowledged_{false};
  bool drive_linked_{false};
  bool drive_disarmed_and_stopped_{false};
  bool ps4_neutral_{false};
  quint64 request_counter_{0};
  QJsonObject selected_goal_;
  QJsonObject map_manager_;
  QString home_request_id_;
  QString remove_request_id_;
  bool home_goal_{false};
  QString start_request_id_;
  StartSequence start_;
  quint64 start_generation_{0};
  qint64 gateway_stamp_ms_{0};
  qint64 candidate_cutoff_ns_{0};
  bool navigation_ready_{false};
  bool mission_active_{false};
  bool renew_pending_{false};
  bool read_only_{true};
  bool owner_confirmed_{false};
  bool current_armed_{false};
  bool current_auto_lock_{false};
  bool start_seen_armed_{false};

  QLabel * ownership_label_{};
  QLabel * offline_preview_label_{};
  QLabel * state_label_{};
  QLabel * status_label_{};
  QPushButton * claim_button_{};
  QPushButton * release_button_{};
  QWidget * source_controls_{};
  QLabel * source_label_{};
  QPushButton * switch_ps4_button_{};
  QPushButton * switch_rviz_button_{};
  QLabel * goal_label_{};
  QPushButton * start_button_{};
  QPushButton * lidar_start_button_{};
  QPushButton * lidar_stop_button_{};
  QPushButton * stop_button_{};
  QWidget * map_panel_{};
  QComboBox * saved_maps_{};
  QLabel * map_status_{};
  QPushButton * preview_map_button_{};
  QPushButton * save_map_button_{};
  QPushButton * remove_map_button_{};
  QPushButton * set_home_button_{};
  QPushButton * return_home_button_{};
  QPushButton * cancel_home_button_{};
  QTimer * renew_timer_{};
};

}  // namespace vehicle_rviz_control
