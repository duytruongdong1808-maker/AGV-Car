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
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>
#include <vehicle_operator_interfaces/srv/claim_operator.hpp>
#include <vehicle_operator_interfaces/srv/operator_command.hpp>
#include <vehicle_operator_interfaces/srv/release_operator.hpp>
#include <vehicle_operator_interfaces/srv/renew_operator.hpp>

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
  void onKeyboardTick();
  void updateState(const QString & json);
  void updateReply(const QString & json);
  void updateNavGoalCandidate(const QString & json);

Q_SIGNALS:
  void stateMessage(const QString & json);
  void replyMessage(const QString & json);
  void navGoalCandidateMessage(const QString & json);

private:
  void sendCommand(QJsonObject command);
  void sendHeartbeat();
  void clearKeys();
  void setReadOnly(bool read_only);
  void setStatus(const QString & text);
  QString nextRequestId();
  bool hasLease() const;
  bool canManualMotion() const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<vehicle_operator_interfaces::srv::ClaimOperator>::SharedPtr claim_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::RenewOperator>::SharedPtr renew_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::ReleaseOperator>::SharedPtr release_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::OperatorCommand>::SharedPtr command_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reply_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
    nav_goal_candidate_subscriber_;

  QString client_id_;
  QString lease_id_;
  QString current_mode_;
  QString current_drive_mode_;
  QString current_control_source_{QStringLiteral("unavailable")};
  QString source_switch_status_{QStringLiteral("unavailable")};
  QString pending_request_id_;
  quint64 request_counter_{0};
  QSet<int> held_keys_;
  bool renew_pending_{false};
  bool read_only_{true};
  bool current_armed_{false};

  QLabel * ownership_label_{};
  QLabel * offline_preview_label_{};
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
  QPushButton * stop_button_{};
  QTimer * renew_timer_{};
  QTimer * keyboard_timer_{};
};

}  // namespace vehicle_rviz_control
