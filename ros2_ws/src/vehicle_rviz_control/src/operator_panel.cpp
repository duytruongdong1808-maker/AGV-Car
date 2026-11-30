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

#include "vehicle_rviz_control/operator_panel.hpp"

#include <QAbstractSpinBox>
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QTimer>
#include <QUuid>
#include <QVBoxLayout>

#include <cmath>
#include <algorithm>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>

namespace vehicle_rviz_control
{

namespace
{

constexpr double kMaxTranslationMps = 0.35;
constexpr double kMaxYawRadps = 1.2;

QPushButton * makeButton(const QString & text, QWidget * parent)
{
  auto * button = new QPushButton(text, parent);
  button->setFocusPolicy(Qt::NoFocus);
  return button;
}

QDoubleSpinBox * makeNumber(QWidget * parent, double minimum, double maximum)
{
  auto * number = new QDoubleSpinBox(parent);
  number->setRange(minimum, maximum);
  number->setDecimals(3);
  number->setSingleStep(0.1);
  number->setKeyboardTracking(false);
  return number;
}

}  // namespace

OperatorPanel::OperatorPanel(QWidget * parent)
: rviz_common::Panel(parent),
  client_id_(QStringLiteral("rviz-%1").arg(
      QUuid::createUuid().toString(QUuid::WithoutBraces)))
{
  setObjectName(QStringLiteral("ORC K2 Control Center"));
  setFocusPolicy(Qt::StrongFocus);

  auto * outer_layout = new QVBoxLayout(this);
  auto * scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  auto * content = new QWidget(scroll);
  auto * layout = new QVBoxLayout(content);
  scroll->setWidget(content);
  outer_layout->addWidget(scroll);

  offline_preview_label_ = new QLabel(QStringLiteral("OFFLINE PREVIEW"), content);
  offline_preview_label_->setStyleSheet(
    QStringLiteral("background: #7a2600; color: white; font-weight: bold; padding: 6px;"));
  offline_preview_label_->setAlignment(Qt::AlignCenter);
  offline_preview_label_->setVisible(false);
  layout->addWidget(offline_preview_label_);

  auto * ownership = new QGroupBox(QStringLiteral("Operator ownership"), content);
  auto * ownership_layout = new QVBoxLayout(ownership);
  ownership_label_ = new QLabel(QStringLiteral("Connecting to shared gateway…"), ownership);
  auto * ownership_buttons = new QHBoxLayout();
  claim_button_ = makeButton(QStringLiteral("Claim control"), ownership);
  release_button_ = makeButton(QStringLiteral("Release control"), ownership);
  ownership_buttons->addWidget(claim_button_);
  ownership_buttons->addWidget(release_button_);
  ownership_layout->addWidget(ownership_label_);
  ownership_layout->addLayout(ownership_buttons);
  layout->addWidget(ownership);

  auto * drive = new QGroupBox(QStringLiteral("Drive"), content);
  auto * drive_layout = new QVBoxLayout(drive);
  auto * drive_mode_buttons = new QHBoxLayout();
  manual_button_ = makeButton(QStringLiteral("Manual"), drive);
  auto_button_ = makeButton(QStringLiteral("Auto"), drive);
  arm_button_ = makeButton(QStringLiteral("Arm"), drive);
  disarm_button_ = makeButton(QStringLiteral("Disarm"), drive);
  drive_mode_buttons->addWidget(manual_button_);
  drive_mode_buttons->addWidget(auto_button_);
  drive_mode_buttons->addWidget(arm_button_);
  drive_mode_buttons->addWidget(disarm_button_);
  auto * lidar_buttons = new QHBoxLayout();
  lidar_start_button_ = makeButton(QStringLiteral("LiDAR start"), drive);
  lidar_stop_button_ = makeButton(QStringLiteral("LiDAR stop"), drive);
  stop_button_ = makeButton(QStringLiteral("STOP (Space)"), drive);
  lidar_buttons->addWidget(lidar_start_button_);
  lidar_buttons->addWidget(lidar_stop_button_);
  lidar_buttons->addWidget(stop_button_);
  drive_layout->addLayout(drive_mode_buttons);
  drive_layout->addLayout(lidar_buttons);
  drive_layout->addWidget(new QLabel(
      QStringLiteral("Hold W/A/S/D and Q/E while this panel has focus. "
                     "Translation is capped at 0.35 m/s; turn at 1.20 rad/s."), drive));
  layout->addWidget(drive);

  auto * navigation = new QGroupBox(QStringLiteral("Navigation goal · map frame"), content);
  auto * navigation_form = new QFormLayout(navigation);
  goal_x_ = makeNumber(navigation, -100.0, 100.0);
  goal_y_ = makeNumber(navigation, -100.0, 100.0);
  goal_yaw_ = makeNumber(navigation, -3.142, 3.142);
  navigation_form->addRow(QStringLiteral("X (m)"), goal_x_);
  navigation_form->addRow(QStringLiteral("Y (m)"), goal_y_);
  navigation_form->addRow(QStringLiteral("Yaw (rad)"), goal_yaw_);
  auto * navigation_buttons = new QHBoxLayout();
  navigate_button_ = makeButton(QStringLiteral("Send goal"), navigation);
  cancel_navigation_button_ = makeButton(QStringLiteral("Cancel goal"), navigation);
  navigation_buttons->addWidget(navigate_button_);
  navigation_buttons->addWidget(cancel_navigation_button_);
  navigation_form->addRow(navigation_buttons);
  layout->addWidget(navigation);

  auto * mapping = new QGroupBox(QStringLiteral("Frontier mapping"), content);
  auto * mapping_buttons = new QHBoxLayout(mapping);
  explore_start_button_ = makeButton(QStringLiteral("Start"), mapping);
  explore_pause_button_ = makeButton(QStringLiteral("Pause"), mapping);
  explore_resume_button_ = makeButton(QStringLiteral("Resume"), mapping);
  explore_stop_button_ = makeButton(QStringLiteral("Stop"), mapping);
  mapping_buttons->addWidget(explore_start_button_);
  mapping_buttons->addWidget(explore_pause_button_);
  mapping_buttons->addWidget(explore_resume_button_);
  mapping_buttons->addWidget(explore_stop_button_);
  layout->addWidget(mapping);

  auto * map_manager = new QGroupBox(QStringLiteral("Map and Home"), content);
  auto * map_layout = new QVBoxLayout(map_manager);
  auto * saved_map_row = new QHBoxLayout();
  saved_map_combo_ = new QComboBox(map_manager);
  preview_map_button_ = makeButton(QStringLiteral("Preview saved map"), map_manager);
  saved_map_row->addWidget(saved_map_combo_);
  saved_map_row->addWidget(preview_map_button_);
  map_layout->addLayout(saved_map_row);
  map_preview_label_ = new QLabel(
    QStringLiteral("Choose a verified saved map, then preview it before extending."), map_manager);
  map_preview_label_->setWordWrap(true);
  map_layout->addWidget(map_preview_label_);
  runtime_mode_label_ = new QLabel(QStringLiteral("Runtime mode unavailable."), map_manager);
  runtime_mode_label_->setWordWrap(true);
  map_layout->addWidget(runtime_mode_label_);
  switch_map_mode_button_ = makeButton(QStringLiteral("Switch map mode"), map_manager);
  map_layout->addWidget(switch_map_mode_button_);
  auto * map_buttons = new QHBoxLayout();
  save_map_button_ = makeButton(QStringLiteral("Save map + pose graph"), map_manager);
  load_map_button_ = makeButton(QStringLiteral("Load map"), map_manager);
  extend_map_button_ = makeButton(QStringLiteral("Extend existing map"), map_manager);
  set_home_button_ = makeButton(QStringLiteral("Set Home"), map_manager);
  return_home_button_ = makeButton(QStringLiteral("Return Home"), map_manager);
  cancel_home_button_ = makeButton(QStringLiteral("Cancel Home"), map_manager);
  map_buttons->addWidget(save_map_button_);
  map_buttons->addWidget(load_map_button_);
  map_buttons->addWidget(extend_map_button_);
  map_buttons->addWidget(set_home_button_);
  map_buttons->addWidget(return_home_button_);
  map_buttons->addWidget(cancel_home_button_);
  map_layout->addLayout(map_buttons);

  auto * pose_form = new QFormLayout();
  pose_x_ = makeNumber(map_manager, -100.0, 100.0);
  pose_y_ = makeNumber(map_manager, -100.0, 100.0);
  pose_yaw_ = makeNumber(map_manager, -3.142, 3.142);
  sigma_x_ = makeNumber(map_manager, 0.0, 10.0);
  sigma_y_ = makeNumber(map_manager, 0.0, 10.0);
  sigma_yaw_ = makeNumber(map_manager, 0.0, 10.0);
  auto * pose_row = new QHBoxLayout();
  pose_row->addWidget(pose_x_);
  pose_row->addWidget(pose_y_);
  pose_row->addWidget(pose_yaw_);
  pose_form->addRow(pose_row);
  auto * sigma_row = new QHBoxLayout();
  sigma_row->addWidget(sigma_x_);
  sigma_row->addWidget(sigma_y_);
  sigma_row->addWidget(sigma_yaw_);
  pose_form->addRow(QStringLiteral("Pose σx / σy / σyaw"), sigma_row);
  set_initial_pose_button_ = makeButton(QStringLiteral("Set initial pose"), map_manager);
  pose_form->addRow(set_initial_pose_button_);
  map_layout->addLayout(pose_form);
  layout->addWidget(map_manager);

  state_label_ = new QLabel(QStringLiteral("Robot status unavailable"), content);
  state_label_->setWordWrap(true);
  status_label_ = new QLabel(QStringLiteral("Read-only until control is claimed."), content);
  status_label_->setWordWrap(true);
  layout->addWidget(state_label_);
  layout->addWidget(status_label_);
  layout->addStretch(1);

  connect(claim_button_, &QPushButton::clicked, this, &OperatorPanel::onClaim);
  connect(release_button_, &QPushButton::clicked, this, &OperatorPanel::onRelease);
  connect(manual_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "set_drive_mode"}, {"mode", "manual"}});
  });
  connect(auto_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "set_drive_mode"}, {"mode", "auto"}});
  });
  connect(arm_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "drive_arm"}});
  });
  connect(disarm_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "drive_disarm"}});
  });
  connect(lidar_start_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "lidar_motor"}, {"action", "start"}});
  });
  connect(lidar_stop_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "lidar_motor"}, {"action", "stop"}});
  });
  connect(stop_button_, &QPushButton::clicked, this, [this]() {
    clearKeys();
    sendCommand(QJsonObject{{"type", "soft_stop"}});
  });
  connect(navigate_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{
      {"type", "navigate_goal"}, {"x", goal_x_->value()},
      {"y", goal_y_->value()}, {"yaw", goal_yaw_->value()}});
  });
  connect(cancel_navigation_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "cancel_navigation"}});
  });
  connect(explore_start_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "start_exploration"}});
  });
  connect(explore_pause_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "pause_exploration"}});
  });
  connect(explore_resume_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "resume_exploration"}});
  });
  connect(explore_stop_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "cancel_exploration"}});
  });
  connect(save_map_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "save_map"}});
  });
  connect(load_map_button_, &QPushButton::clicked, this, [this]() {
    bool accepted = false;
    const auto name = QInputDialog::getText(
      this, QStringLiteral("Load map"), QStringLiteral("Map YAML filename:"),
      QLineEdit::Normal, QString(), &accepted);
    if (accepted && !name.trimmed().isEmpty()) {
      sendCommand(QJsonObject{{"type", "load_map"}, {"name", name.trimmed()}});
    }
  });
  connect(extend_map_button_, &QPushButton::clicked, this, [this]() {
    const auto name = saved_map_combo_->currentText().trimmed();
    if (name.isEmpty() || preview_map_name_ != name || preview_map_id_.isEmpty()) {
      setStatus(QStringLiteral("Preview the selected verified map before extending."));
      return;
    }
    if (!alignment_pose_valid_) {
      setStatus(QStringLiteral(
        "Select robot position and yaw on the saved map with RViz Set Initial Pose."));
      return;
    }
    sendCommand(QJsonObject{
      {"type", "extend_map"}, {"name", name}, {"map_id", preview_map_id_},
      {"x", alignment_x_}, {"y", alignment_y_}, {"yaw", alignment_yaw_}});
  });
  connect(preview_map_button_, &QPushButton::clicked, this, [this]() {
    const auto name = saved_map_combo_->currentText().trimmed();
    if (name.isEmpty()) {
      setStatus(QStringLiteral("Select a saved map to preview."));
      return;
    }
    alignment_pose_valid_ = false;
    sendCommand(QJsonObject{{"type", "preview_map"}, {"name", name}});
  });
  connect(switch_map_mode_button_, &QPushButton::clicked, this, [this]() {
    if (runtime_mode_status_ == QStringLiteral("fault") ||
      runtime_mode_requires_mapping_restart_)
    {
      sendCommand(QJsonObject{{"type", "switch_map_mode"}, {"mode", "mapping"}});
      return;
    }
    if (runtime_mode_ == QStringLiteral("mapping")) {
      const auto name = saved_map_combo_->currentText().trimmed();
      if (name.isEmpty() || preview_map_name_ != name || preview_map_id_.isEmpty()) {
        setStatus(QStringLiteral("Preview the selected verified map before Localization."));
        return;
      }
      if (!alignment_pose_valid_) {
        setStatus(QStringLiteral(
          "Select the robot position and yaw on the saved map with RViz Set Initial Pose."));
        return;
      }
      sendCommand(QJsonObject{
        {"type", "switch_map_mode"}, {"mode", "localization"},
        {"name", name}, {"map_id", preview_map_id_},
        {"x", alignment_x_}, {"y", alignment_y_}, {"yaw", alignment_yaw_}});
    } else if (runtime_mode_ == QStringLiteral("localization")) {
      sendCommand(QJsonObject{{"type", "switch_map_mode"}, {"mode", "mapping"}});
    }
  });
  connect(saved_map_combo_, &QComboBox::currentTextChanged, this, [this](const QString &) {
    alignment_pose_valid_ = false;
    map_preview_label_->setText(QStringLiteral(
      "Preview the selected map, then choose position and yaw with RViz Set Initial Pose."));
    refreshMapControls();
  });
  connect(set_home_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "set_home"}});
  });
  connect(return_home_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "return_home"}});
  });
  connect(cancel_home_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "cancel_return_home"}});
  });
  connect(set_initial_pose_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{
      {"type", "set_initial_pose"}, {"x", pose_x_->value()},
      {"y", pose_y_->value()}, {"yaw", pose_yaw_->value()},
      {"sigma_x", sigma_x_->value()}, {"sigma_y", sigma_y_->value()},
      {"sigma_yaw", sigma_yaw_->value()}});
  });

  release_button_->setEnabled(false);
  setReadOnly(true);
}

OperatorPanel::~OperatorPanel()
{
  if (qApp) {
    qApp->removeEventFilter(this);
  }
}

void OperatorPanel::onInitialize()
{
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    setStatus(QStringLiteral("RViz ROS node is unavailable."));
    return;
  }
  node_ = abstraction->get_raw_node();
  claim_client_ = node_->create_client<vehicle_operator_interfaces::srv::ClaimOperator>(
    "/robot/operator/claim");
  renew_client_ = node_->create_client<vehicle_operator_interfaces::srv::RenewOperator>(
    "/robot/operator/renew");
  release_client_ = node_->create_client<vehicle_operator_interfaces::srv::ReleaseOperator>(
    "/robot/operator/release");
  command_client_ = node_->create_client<vehicle_operator_interfaces::srv::OperatorCommand>(
    "/robot/operator/command");

  const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
  QPointer<OperatorPanel> guard(this);
  state_subscriber_ = node_->create_subscription<std_msgs::msg::String>(
    "/robot/operator/state", state_qos,
    [guard](const std_msgs::msg::String::ConstSharedPtr message) {
      if (!guard) {
        return;
      }
      Q_EMIT guard->stateMessage(QString::fromStdString(message->data));
    });
  map_manager_subscriber_ = node_->create_subscription<std_msgs::msg::String>(
    "/robot/operator/map_manager", state_qos,
    [guard](const std_msgs::msg::String::ConstSharedPtr message) {
      if (guard) {
        Q_EMIT guard->mapManagerMessage(QString::fromStdString(message->data));
      }
    });
  alignment_pose_subscriber_ = node_->create_subscription<
    geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/operator/map_alignment_pose", rclcpp::QoS(5).reliable(),
    [guard](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
      if (!guard) {
        return;
      }
      const auto & pose = message->pose.pose;
      Q_EMIT guard->alignmentPoseMessage(QJsonDocument(QJsonObject{
        {"frame_id", QString::fromStdString(message->header.frame_id)},
        {"x", pose.position.x}, {"y", pose.position.y}, {"z", pose.position.z},
        {"qx", pose.orientation.x}, {"qy", pose.orientation.y},
        {"qz", pose.orientation.z}, {"qw", pose.orientation.w},
      }).toJson(QJsonDocument::Compact));
    });
  reply_subscriber_ = node_->create_subscription<std_msgs::msg::String>(
    "/robot/operator/replies", rclcpp::QoS(10),
    [guard](const std_msgs::msg::String::ConstSharedPtr message) {
      if (!guard) {
        return;
      }
      Q_EMIT guard->replyMessage(QString::fromStdString(message->data));
    });
  connect(this, &OperatorPanel::stateMessage, this, &OperatorPanel::updateState,
    Qt::QueuedConnection);
  connect(this, &OperatorPanel::mapManagerMessage, this, &OperatorPanel::updateMapManager,
    Qt::QueuedConnection);
  connect(this, &OperatorPanel::alignmentPoseMessage, this, &OperatorPanel::updateAlignmentPose,
    Qt::QueuedConnection);
  connect(this, &OperatorPanel::replyMessage, this, &OperatorPanel::updateReply,
    Qt::QueuedConnection);

  qApp->installEventFilter(this);
  renew_timer_ = new QTimer(this);
  renew_timer_->setInterval(400);
  connect(renew_timer_, &QTimer::timeout, this, &OperatorPanel::onRenew);
  renew_timer_->start();
  keyboard_timer_ = new QTimer(this);
  keyboard_timer_->setInterval(50);
  connect(keyboard_timer_, &QTimer::timeout, this, &OperatorPanel::onKeyboardTick);
  keyboard_timer_->start();
  ownership_label_->setText(QStringLiteral("Read-only · claim control to operate."));
  setReadOnly(true);
}

void OperatorPanel::onClaim()
{
  if (!claim_client_ || !claim_client_->service_is_ready()) {
    setStatus(QStringLiteral("Operator claim service is unavailable."));
    return;
  }
  auto request = std::make_shared<vehicle_operator_interfaces::srv::ClaimOperator::Request>();
  request->client_id = client_id_.toStdString();
  QPointer<OperatorPanel> guard(this);
  claim_client_->async_send_request(request,
    [guard](rclcpp::Client<vehicle_operator_interfaces::srv::ClaimOperator>::SharedFuture future) {
      const auto response = future.get();
      const auto granted = response->granted;
      const auto lease = QString::fromStdString(response->lease_id);
      const auto reason = QString::fromStdString(response->reason);
      if (!guard) {
        return;
      }
      QMetaObject::invokeMethod(guard.data(), [guard, granted, lease, reason]() {
        if (!guard) {
          return;
        }
        if (granted) {
          guard->lease_id_ = lease;
          guard->setReadOnly(false);
          guard->ownership_label_->setText(QStringLiteral("Exclusive operator lease active."));
          guard->setStatus(QStringLiteral("Control claimed."));
        } else {
          guard->setStatus(reason.isEmpty() ? QStringLiteral("Control claim was denied.") : reason);
        }
      }, Qt::QueuedConnection);
    });
}

void OperatorPanel::onRelease()
{
  if (!hasLease() || !release_client_ || !release_client_->service_is_ready()) {
    setStatus(QStringLiteral("Operator release service is unavailable."));
    return;
  }
  clearKeys();
  auto request = std::make_shared<vehicle_operator_interfaces::srv::ReleaseOperator::Request>();
  request->client_id = client_id_.toStdString();
  request->lease_id = lease_id_.toStdString();
  QPointer<OperatorPanel> guard(this);
  release_client_->async_send_request(request,
    [guard](rclcpp::Client<vehicle_operator_interfaces::srv::ReleaseOperator>::SharedFuture future) {
      const auto response = future.get();
      const auto accepted = response->accepted;
      const auto reason = QString::fromStdString(response->reason);
      if (!guard) {
        return;
      }
      QMetaObject::invokeMethod(guard.data(), [guard, accepted, reason]() {
        if (!guard) {
          return;
        }
        if (accepted) {
          guard->lease_id_.clear();
          guard->setReadOnly(true);
          guard->ownership_label_->setText(QStringLiteral("Handoff in progress · read-only."));
          guard->setStatus(reason);
        } else {
          guard->setStatus(reason.isEmpty() ? QStringLiteral("Release was denied.") : reason);
        }
      }, Qt::QueuedConnection);
    });
}

void OperatorPanel::onRenew()
{
  if (!hasLease() || renew_pending_ || !renew_client_ || !renew_client_->service_is_ready()) {
    return;
  }
  renew_pending_ = true;
  auto request = std::make_shared<vehicle_operator_interfaces::srv::RenewOperator::Request>();
  request->client_id = client_id_.toStdString();
  request->lease_id = lease_id_.toStdString();
  QPointer<OperatorPanel> guard(this);
  renew_client_->async_send_request(request,
    [guard](rclcpp::Client<vehicle_operator_interfaces::srv::RenewOperator>::SharedFuture future) {
      const auto response = future.get();
      const auto renewed = response->renewed;
      const auto reason = QString::fromStdString(response->reason);
      if (!guard) {
        return;
      }
      QMetaObject::invokeMethod(guard.data(), [guard, renewed, reason]() {
        if (!guard) {
          return;
        }
        guard->renew_pending_ = false;
        if (!renewed) {
          guard->lease_id_.clear();
          guard->clearKeys();
          guard->setReadOnly(true);
          guard->ownership_label_->setText(QStringLiteral("Read-only · operator lease lost."));
          guard->setStatus(reason.isEmpty() ? QStringLiteral("Operator lease expired.") : reason);
        }
      }, Qt::QueuedConnection);
    });
}

void OperatorPanel::sendCommand(QJsonObject command)
{
  if (!hasLease()) {
    setStatus(QStringLiteral("Read-only · claim control before sending commands."));
    return;
  }
  if (!command_client_ || !command_client_->service_is_ready()) {
    setStatus(QStringLiteral("Shared command service is unavailable."));
    return;
  }
  const auto request_id = nextRequestId();
  command.insert(QStringLiteral("requestId"), request_id);
  auto request = std::make_shared<vehicle_operator_interfaces::srv::OperatorCommand::Request>();
  request->client_id = client_id_.toStdString();
  request->lease_id = lease_id_.toStdString();
  request->command_json = QJsonDocument(command).toJson(QJsonDocument::Compact).toStdString();
  if (command.value(QStringLiteral("type")).toString() != QStringLiteral("teleop_heartbeat")) {
    pending_request_id_ = request_id;
  }
  QPointer<OperatorPanel> guard(this);
  command_client_->async_send_request(request,
    [guard, request_id](rclcpp::Client<vehicle_operator_interfaces::srv::OperatorCommand>::SharedFuture future) {
      const auto response = future.get();
      const auto accepted = response->accepted;
      const auto reason = QString::fromStdString(response->reason);
      if (!guard) {
        return;
      }
      QMetaObject::invokeMethod(guard.data(), [guard, request_id, accepted, reason]() {
        if (!guard) {
          return;
        }
        if (!accepted && guard->pending_request_id_ == request_id) {
          guard->setStatus(reason.isEmpty() ? QStringLiteral("Command was rejected.") : reason);
        }
      }, Qt::QueuedConnection);
    });
}

void OperatorPanel::sendHeartbeat()
{
  if (!hasLease() || current_drive_mode_ != QStringLiteral("manual")) {
    return;
  }
  const auto forward = static_cast<double>(
    held_keys_.contains(Qt::Key_W)) - static_cast<double>(held_keys_.contains(Qt::Key_S));
  const auto strafe = static_cast<double>(
    held_keys_.contains(Qt::Key_A)) - static_cast<double>(held_keys_.contains(Qt::Key_D));
  const auto yaw = static_cast<double>(
    held_keys_.contains(Qt::Key_Q)) - static_cast<double>(held_keys_.contains(Qt::Key_E));
  const auto scale = kMaxTranslationMps / std::max(1.0, std::hypot(forward, strafe));
  sendCommand(QJsonObject{
    {"type", "teleop_heartbeat"}, {"vx", forward * scale},
    {"vy", strafe * scale}, {"wz", yaw * kMaxYawRadps},
    {"deadman", !held_keys_.isEmpty()}});
}

void OperatorPanel::clearKeys()
{
  if (held_keys_.isEmpty()) {
    return;
  }
  held_keys_.clear();
  sendHeartbeat();
}

bool OperatorPanel::eventFilter(QObject * watched, QEvent * event)
{
  if (event->type() == QEvent::ApplicationDeactivate ||
    event->type() == QEvent::WindowDeactivate)
  {
    clearKeys();
    return false;
  }
  if (event->type() == QEvent::FocusOut) {
    QTimer::singleShot(0, this, [this]() {
      const auto * focus = QApplication::focusWidget();
      if (focus == nullptr || (focus != this && !isAncestorOf(focus))) {
        clearKeys();
      }
    });
    return false;
  }
  if (event->type() != QEvent::KeyPress && event->type() != QEvent::KeyRelease) {
    return rviz_common::Panel::eventFilter(watched, event);
  }
  auto * focus = QApplication::focusWidget();
  if (focus == nullptr || (focus != this && !isAncestorOf(focus))) {
    return false;
  }
  auto * key_event = static_cast<QKeyEvent *>(event);
  if (key_event->isAutoRepeat()) {
    return true;
  }
  const auto key = key_event->key();
  if (event->type() == QEvent::KeyPress && key == Qt::Key_Space) {
    clearKeys();
    sendCommand(QJsonObject{{"type", "soft_stop"}});
    return true;
  }
  if (qobject_cast<QLineEdit *>(focus) != nullptr ||
    qobject_cast<QAbstractSpinBox *>(focus) != nullptr)
  {
    return false;
  }
  if (key == Qt::Key_W || key == Qt::Key_A || key == Qt::Key_S ||
    key == Qt::Key_D || key == Qt::Key_Q || key == Qt::Key_E)
  {
    if (event->type() == QEvent::KeyPress) {
      held_keys_.insert(key);
      setFocus(Qt::OtherFocusReason);
      sendHeartbeat();
    } else {
      held_keys_.remove(key);
      sendHeartbeat();
    }
    return true;
  }
  return rviz_common::Panel::eventFilter(watched, event);
}

void OperatorPanel::onKeyboardTick()
{
  if (!held_keys_.isEmpty()) {
    sendHeartbeat();
  }
}

void OperatorPanel::updateState(const QString & json)
{
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    return;
  }
  const auto envelope = document.object();
  const auto state = envelope.value(QStringLiteral("payload")).toObject();
  if (state.isEmpty()) {
    return;
  }
  const auto owner = state.value(QStringLiteral("operator")).toObject();
  const auto owner_id = owner.value(QStringLiteral("owner_client_id")).toString();
  const auto handoff = owner.value(QStringLiteral("handoff_pending")).toBool();
  if (handoff) {
    lease_id_.clear();
    clearKeys();
    ownership_label_->setText(QStringLiteral("Safety handoff in progress · read-only."));
  } else if (owner.value(QStringLiteral("owner_present")).toBool()) {
    ownership_label_->setText(owner_id == client_id_
      ? QStringLiteral("Exclusive operator lease active.")
      : QStringLiteral("Read-only · another operator owns control."));
    if (owner_id != client_id_) {
      lease_id_.clear();
      clearKeys();
    }
  } else if (!hasLease()) {
    ownership_label_->setText(QStringLiteral("Read-only · claim control to operate."));
  }
  current_mode_ = state.value(QStringLiteral("mode")).toString();
  current_drive_mode_ = state.value(QStringLiteral("drive_mode")).toString();
  const auto offline_preview = state.value(QStringLiteral("offline_preview")).toBool();
  offline_preview_label_->setVisible(offline_preview);
  if (current_drive_mode_ != QStringLiteral("manual")) {
    clearKeys();
  }
  const auto navigation = state.value(QStringLiteral("navigation")).toObject();
  const auto mission = state.value(QStringLiteral("mission")).toObject();
  const auto exploration = state.value(QStringLiteral("exploration")).toObject();
  const auto health = state.value(QStringLiteral("health")).toObject();
  const auto exploration_state = exploration.value(QStringLiteral("state")).toString();
  const auto mission_state = mission.value(QStringLiteral("state")).toString();
  const auto mission_source = mission.value(QStringLiteral("source")).toString();
  const auto mission_active = mission_state == QStringLiteral("planning") ||
    mission_state == QStringLiteral("navigating") ||
    mission_state == QStringLiteral("waiting_for_obstacle") ||
    mission_state == QStringLiteral("verifying_clearance") ||
    mission_state == QStringLiteral("resuming") ||
    mission_state == QStringLiteral("paused");
  const auto mission_label = mission_active
    ? (mission_source == QStringLiteral("exploration")
        ? QStringLiteral("Mapping %1").arg(mission_state)
        : QStringLiteral("Nav %1").arg(mission_state))
    : exploration_state == QStringLiteral("running") ||
    exploration_state == QStringLiteral("paused") ||
    exploration_state == QStringLiteral("stopping") ||
    exploration_state == QStringLiteral("waiting_for_obstacle")
    ? QStringLiteral("Mapping %1").arg(exploration_state)
    : QStringLiteral("Nav %1").arg(
        navigation.value(QStringLiteral("state")).toString(QStringLiteral("idle")));
  const auto health_text = QStringLiteral("ROS %1 · LiDAR %2 · odom %3 · localization %4")
    .arg(health.value(QStringLiteral("ros")).toBool() ? QStringLiteral("ready") : QStringLiteral("stale"))
    .arg(health.value(QStringLiteral("lidar")).toBool() ? QStringLiteral("fresh") : QStringLiteral("stale"))
    .arg(health.value(QStringLiteral("odometry")).toBool() ? QStringLiteral("fresh") : QStringLiteral("stale"))
    .arg(health.value(QStringLiteral("localization")).toBool() ? QStringLiteral("fresh") : QStringLiteral("stale"));
  const auto status_text = QStringLiteral("%1 · Drive %2 · Mission %3 (%4%)\n%5")
    .arg(current_mode_.isEmpty() ? QStringLiteral("mode unknown") : current_mode_)
    .arg(current_drive_mode_.isEmpty() ? QStringLiteral("unknown") : current_drive_mode_)
    .arg(mission_label)
    .arg(navigation.value(QStringLiteral("progress")).toInt())
    .arg(health_text);
  const auto mission_reason = mission.value(QStringLiteral("reason")).toString();
  state_label_->setText(mission_reason.isEmpty()
    ? status_text
    : QStringLiteral("%1\n%2").arg(status_text, mission_reason));
  const auto robot = current_mode_ == QStringLiteral("robot");
  arm_button_->setVisible(robot || offline_preview);
  disarm_button_->setVisible(robot || offline_preview);
  lidar_start_button_->setVisible(robot || offline_preview);
  lidar_stop_button_->setVisible(robot || offline_preview);
  set_home_button_->setVisible(robot);
  return_home_button_->setVisible(robot);
  cancel_home_button_->setVisible(robot);
  setReadOnly(!hasLease());
  refreshMapControls();
}

void OperatorPanel::updateMapManager(const QString & json)
{
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    return;
  }
  const auto state = document.object().value(QStringLiteral("payload")).toObject();
  if (state.isEmpty()) {
    return;
  }

  const auto previous_name = saved_map_combo_->currentText();
  const auto old_preview_name = preview_map_name_;
  const auto old_preview_id = preview_map_id_;
  const auto old_preview_status = preview_status_;
  {
    const QSignalBlocker blocker(saved_map_combo_);
    saved_map_combo_->clear();
    const auto maps = state.value(QStringLiteral("maps")).toArray();
    for (const auto value : maps) {
      const auto map = value.toObject();
      const auto name = map.value(QStringLiteral("name")).toString();
      if (!name.isEmpty()) {
        saved_map_combo_->addItem(name);
      }
    }
    const auto previous_index = saved_map_combo_->findText(previous_name);
    if (previous_index >= 0) {
      saved_map_combo_->setCurrentIndex(previous_index);
    }
  }
  map_manager_mode_ = state.value(QStringLiteral("mode")).toString();
  const auto runtime = state.value(QStringLiteral("runtimeMode")).toObject();
  runtime_mode_enabled_ = runtime.value(QStringLiteral("enabled")).toBool();
  runtime_mode_ = runtime.value(QStringLiteral("mode")).toString();
  runtime_mode_status_ = runtime.value(QStringLiteral("state")).toString();
  runtime_mode_reason_ = runtime.value(QStringLiteral("reason")).toString();
  runtime_mode_requires_mapping_restart_ = runtime.value(
    QStringLiteral("requiresMappingRestart")).toBool();
  map_can_preview_ = state.value(QStringLiteral("canPreview")).toBool();
  map_can_extend_ = state.value(QStringLiteral("canExtend")).toBool();
  map_can_load_ = state.value(QStringLiteral("canLoad")).toBool();
  map_can_set_initial_pose_ = state.value(QStringLiteral("canSetInitialPose")).toBool();
  preview_map_name_ = state.value(QStringLiteral("previewMap")).toString();
  preview_map_id_ = state.value(QStringLiteral("previewMapId")).toString();
  preview_status_ = state.value(QStringLiteral("previewStatus")).toString();
  extend_reason_ = state.value(QStringLiteral("extendReason")).toString();

  if (!runtime_mode_enabled_) {
    runtime_mode_label_->setText(QStringLiteral(
      "Runtime mode switching is unavailable in this launch."));
    switch_map_mode_button_->setText(QStringLiteral("Switch map mode"));
  } else if (runtime_mode_status_ == QStringLiteral("fault")) {
    runtime_mode_label_->setText(QStringLiteral("Runtime topology fault: %1")
      .arg(runtime_mode_reason_));
    switch_map_mode_button_->setText(QStringLiteral("Restart Mapping"));
  } else if (runtime_mode_requires_mapping_restart_) {
    runtime_mode_label_->setText(QStringLiteral(
      "The extension outcome is uncertain. Restart Mapping while stopped."));
    switch_map_mode_button_->setText(QStringLiteral("Restart Mapping"));
  } else if (runtime_mode_status_ != QStringLiteral("ready")) {
    runtime_mode_label_->setText(QStringLiteral("Runtime topology %1: %2")
      .arg(runtime_mode_status_, runtime_mode_reason_));
    switch_map_mode_button_->setText(QStringLiteral("Switching map mode…"));
  } else {
    runtime_mode_label_->setText(QStringLiteral("Runtime mode: %1")
      .arg(runtime_mode_ == QStringLiteral("mapping")
        ? QStringLiteral("Mapping") : QStringLiteral("Localization / Navigation")));
    switch_map_mode_button_->setText(runtime_mode_ == QStringLiteral("mapping")
      ? QStringLiteral("Switch to Localization") : QStringLiteral("Switch to Mapping"));
  }

  if (saved_map_combo_->currentText() != previous_name ||
    preview_map_name_ != old_preview_name || preview_map_id_ != old_preview_id ||
    preview_status_ != old_preview_status || preview_status_ != QStringLiteral("ready") ||
    preview_map_name_ != saved_map_combo_->currentText())
  {
    alignment_pose_valid_ = false;
  }
  const auto status = state.value(QStringLiteral("previewMessage")).toString();
  map_preview_label_->setText(status.isEmpty()
    ? QStringLiteral("Preview a verified map, then choose position and yaw with RViz Set Initial Pose.")
    : status);
  refreshMapControls();
}

void OperatorPanel::updateAlignmentPose(const QString & json)
{
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    alignment_pose_valid_ = false;
    refreshMapControls();
    return;
  }
  const auto pose = document.object();
  const auto qx = pose.value(QStringLiteral("qx")).toDouble();
  const auto qy = pose.value(QStringLiteral("qy")).toDouble();
  const auto qz = pose.value(QStringLiteral("qz")).toDouble();
  const auto qw = pose.value(QStringLiteral("qw")).toDouble();
  const auto x = pose.value(QStringLiteral("x")).toDouble();
  const auto y = pose.value(QStringLiteral("y")).toDouble();
  const auto norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (pose.value(QStringLiteral("frame_id")).toString() != QStringLiteral("map") ||
    preview_status_ != QStringLiteral("ready") ||
    preview_map_name_ != saved_map_combo_->currentText() ||
    !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(norm) || norm < 1e-9 ||
    std::abs(qx / norm) > 1e-3 || std::abs(qy / norm) > 1e-3)
  {
    alignment_pose_valid_ = false;
    refreshMapControls();
    return;
  }
  const auto normalized_z = qz / norm;
  const auto normalized_w = qw / norm;
  alignment_x_ = x;
  alignment_y_ = y;
  alignment_yaw_ = std::atan2(
    2.0 * normalized_w * normalized_z,
    1.0 - 2.0 * normalized_z * normalized_z);
  alignment_pose_valid_ = std::isfinite(alignment_yaw_);
  if (alignment_pose_valid_) {
    map_preview_label_->setText(QStringLiteral("Map-frame alignment pose: %1, %2 · yaw %3 rad")
      .arg(alignment_x_, 0, 'f', 2).arg(alignment_y_, 0, 'f', 2)
      .arg(alignment_yaw_, 0, 'f', 2));
  }
  refreshMapControls();
}

void OperatorPanel::updateReply(const QString & json)
{
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    return;
  }
  const auto envelope = document.object();
  const auto reply = envelope.value(QStringLiteral("payload")).toObject();
  if (reply.value(QStringLiteral("client_id")).toString() != client_id_) {
    return;
  }
  const auto request_id = reply.value(QStringLiteral("requestId")).toString();
  const auto ok = reply.value(QStringLiteral("ok")).toBool();
  const auto result = reply.value(QStringLiteral("result")).toObject();
  if (request_id == pending_request_id_) {
    pending_request_id_.clear();
    setStatus(ok ? QStringLiteral("Command completed.") :
      result.value(QStringLiteral("error")).toString(QStringLiteral("Command failed.")));
  } else if (!ok && request_id.startsWith(QStringLiteral("rviz-control-%1-").arg(client_id_))) {
    setStatus(result.value(QStringLiteral("error")).toString(
      QStringLiteral("Command failed.")));
  }
}

void OperatorPanel::setReadOnly(bool read_only)
{
  read_only_ = read_only;
  claim_button_->setEnabled(read_only);
  release_button_->setEnabled(!read_only);
  for (auto * button : findChildren<QPushButton *>()) {
    if (button != claim_button_ && button != release_button_) {
      button->setEnabled(!read_only);
    }
  }
  refreshMapControls();
}

void OperatorPanel::refreshMapControls()
{
  const auto mapping = map_manager_mode_ == QStringLiteral("mapping");
  const auto localization = map_manager_mode_ == QStringLiteral("localization");
  const auto has_selected_alignment = alignment_pose_valid_ &&
    preview_map_name_ == saved_map_combo_->currentText() && !preview_map_id_.isEmpty();
  const auto runtime_ready = runtime_mode_status_ == QStringLiteral("ready");
  const auto fault_recovery = runtime_mode_status_ == QStringLiteral("fault");
  const auto mapping_restart = runtime_mode_requires_mapping_restart_;
  saved_map_combo_->setVisible(mapping);
  preview_map_button_->setVisible(mapping);
  map_preview_label_->setVisible(mapping);
  save_map_button_->setVisible(mapping);
  extend_map_button_->setVisible(mapping);
  load_map_button_->setVisible(localization);
  set_initial_pose_button_->setVisible(localization);
  runtime_mode_label_->setVisible(runtime_mode_enabled_);
  switch_map_mode_button_->setVisible(runtime_mode_enabled_);
  if (fault_recovery || mapping_restart) {
    switch_map_mode_button_->setToolTip(runtime_mode_reason_);
  } else if (runtime_mode_ == QStringLiteral("mapping")) {
    switch_map_mode_button_->setToolTip(
      has_selected_alignment ? QString() :
      QStringLiteral("Preview a saved map and select its starting pose in RViz."));
  } else {
    switch_map_mode_button_->setToolTip(runtime_mode_reason_);
  }
  switch_map_mode_button_->setEnabled(!read_only_ && runtime_mode_enabled_ &&
    (fault_recovery || mapping_restart || (runtime_ready &&
      (runtime_mode_ == QStringLiteral("localization") ||
      (runtime_mode_ == QStringLiteral("mapping") && has_selected_alignment)))));
  preview_map_button_->setEnabled(
    !read_only_ && map_can_preview_ && !saved_map_combo_->currentText().isEmpty());
  extend_map_button_->setEnabled(
    !read_only_ && map_can_extend_ && alignment_pose_valid_ &&
    preview_map_name_ == saved_map_combo_->currentText() && !preview_map_id_.isEmpty());
  extend_map_button_->setToolTip(extend_reason_);
  load_map_button_->setEnabled(!read_only_ && map_can_load_);
  set_initial_pose_button_->setEnabled(!read_only_ && map_can_set_initial_pose_);
}

void OperatorPanel::setStatus(const QString & text)
{
  status_label_->setText(text);
}

QString OperatorPanel::nextRequestId()
{
  return QStringLiteral("rviz-control-%1-%2").arg(client_id_).arg(++request_counter_);
}

bool OperatorPanel::hasLease() const
{
  return !lease_id_.isEmpty();
}

}  // namespace vehicle_rviz_control

PLUGINLIB_EXPORT_CLASS(vehicle_rviz_control::OperatorPanel, rviz_common::Panel)
