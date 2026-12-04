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

#include <QApplication>
#include <QEvent>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QLabel>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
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

}  // namespace

OperatorPanel::OperatorPanel(QWidget * parent)
: rviz_common::Panel(parent),
  client_id_(QStringLiteral("rviz-%1").arg(
      QUuid::createUuid().toString(QUuid::WithoutBraces)))
{
  setObjectName(QStringLiteral("ORC K2 Operator"));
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
  ownership_label_ = new QLabel(QStringLiteral("Connecting to the operator service…"), ownership);
  auto * ownership_buttons = new QHBoxLayout();
  claim_button_ = makeButton(QStringLiteral("Claim control"), ownership);
  release_button_ = makeButton(QStringLiteral("Release control"), ownership);
  ownership_buttons->addWidget(claim_button_);
  ownership_buttons->addWidget(release_button_);
  ownership_layout->addWidget(ownership_label_);
  ownership_layout->addLayout(ownership_buttons);
  layout->addWidget(ownership);

  auto * status = new QGroupBox(QStringLiteral("Status"), content);
  auto * status_layout = new QVBoxLayout(status);
  state_label_ = new QLabel(QStringLiteral("Robot status unavailable"), status);
  state_label_->setWordWrap(true);
  status_label_ = new QLabel(QStringLiteral("Read-only until control is claimed."), status);
  status_label_->setWordWrap(true);
  status_layout->addWidget(state_label_);
  status_layout->addWidget(status_label_);
  layout->addWidget(status);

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
    QStringLiteral("Manual: click this panel, then hold W/A/S/D or Q/E. Space stops. "
      "Auto: drag Guarded Nav Goal on the live map."), drive));
  layout->addWidget(drive);

  layout->addStretch(1);

  connect(claim_button_, &QPushButton::clicked, this, &OperatorPanel::onClaim);
  connect(release_button_, &QPushButton::clicked, this, &OperatorPanel::onRelease);
  connect(manual_button_, &QPushButton::clicked, this, [this]() {
    clearKeys();
    sendCommand(QJsonObject{{"type", "set_drive_mode"}, {"mode", "manual"}});
  });
  connect(auto_button_, &QPushButton::clicked, this, [this]() {
    clearKeys();
    sendCommand(QJsonObject{{"type", "set_drive_mode"}, {"mode", "auto"}});
  });
  connect(arm_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "drive_arm"}});
  });
  connect(disarm_button_, &QPushButton::clicked, this, [this]() {
    clearKeys();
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
  nav_goal_candidate_subscriber_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/operator/rviz_goal_candidate", rclcpp::QoS(1).reliable(),
    [guard](const geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
      if (!guard) {
        return;
      }
      const auto & pose = message->pose;
      Q_EMIT guard->navGoalCandidateMessage(QJsonDocument(QJsonObject{
        {"frame_id", QString::fromStdString(message->header.frame_id)},
        {"x", pose.position.x}, {"y", pose.position.y},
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
  connect(this, &OperatorPanel::replyMessage, this, &OperatorPanel::updateReply,
    Qt::QueuedConnection);
  connect(this, &OperatorPanel::navGoalCandidateMessage,
    this, &OperatorPanel::updateNavGoalCandidate, Qt::QueuedConnection);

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
  if (!canManualMotion()) {
    return;
  }
  const auto forward = static_cast<double>(held_keys_.contains(Qt::Key_W)) -
    static_cast<double>(held_keys_.contains(Qt::Key_S));
  const auto strafe = static_cast<double>(held_keys_.contains(Qt::Key_A)) -
    static_cast<double>(held_keys_.contains(Qt::Key_D));
  const auto yaw = static_cast<double>(held_keys_.contains(Qt::Key_Q)) -
    static_cast<double>(held_keys_.contains(Qt::Key_E));
  constexpr double speed = 0.5;
  const auto scale = speed * kMaxTranslationMps /
    std::max(1.0, std::hypot(forward, strafe));
  sendCommand(QJsonObject{
    {"type", "teleop_heartbeat"}, {"vx", forward * scale},
    {"vy", strafe * scale}, {"wz", yaw * speed * kMaxYawRadps},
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
  if (key == Qt::Key_W || key == Qt::Key_A || key == Qt::Key_S ||
    key == Qt::Key_D || key == Qt::Key_Q || key == Qt::Key_E)
  {
    if (event->type() == QEvent::KeyPress && canManualMotion()) {
      held_keys_.insert(key);
      setFocus(Qt::OtherFocusReason);
      sendHeartbeat();
    } else if (event->type() == QEvent::KeyRelease) {
      held_keys_.remove(key);
      sendHeartbeat();
    }
    return true;
  }
  return rviz_common::Panel::eventFilter(watched, event);
}

bool OperatorPanel::canManualMotion() const
{
  const auto armed_or_simulated = current_mode_ == QStringLiteral("simulation") || current_armed_;
  return hasLease() && !read_only_ && armed_or_simulated &&
         current_control_source_ == QStringLiteral("rviz") &&
         source_switch_status_ != QStringLiteral("pending") &&
         current_drive_mode_ == QStringLiteral("manual");
}

void OperatorPanel::onKeyboardTick()
{
  if (!canManualMotion()) {
    clearKeys();
  } else if (!held_keys_.isEmpty()) {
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
  } else {
    clearKeys();
    if (!hasLease()) {
      ownership_label_->setText(QStringLiteral("Read-only · claim control to operate."));
    }
  }
  current_mode_ = state.value(QStringLiteral("mode")).toString();
  current_drive_mode_ = state.value(QStringLiteral("drive_mode")).toString();
  const auto offline_preview = state.value(QStringLiteral("offline_preview")).toBool();
  offline_preview_label_->setVisible(offline_preview);
  const auto control_source = state.value(QStringLiteral("control_source")).toObject();
  current_control_source_ = control_source.value(QStringLiteral("actual")).toString(
    QStringLiteral("unavailable"));
  source_switch_status_ = control_source.value(QStringLiteral("status")).toString(
    QStringLiteral("unavailable"));
  const auto mission = state.value(QStringLiteral("mission")).toObject();
  const auto health = state.value(QStringLiteral("health")).toObject();
  const auto drive_status = state.value(QStringLiteral("drive_status")).toObject();
  current_armed_ = drive_status.value(QStringLiteral("armed")).isBool()
    ? drive_status.value(QStringLiteral("armed")).toBool()
    : state.value(QStringLiteral("armed")).toBool();
  if (!canManualMotion()) {
    clearKeys();
  }
  const auto mission_label = mission.value(QStringLiteral("state")).toString(
    QStringLiteral("idle"));
  const auto hardware_status = state.value(QStringLiteral("hardware_status")).toObject()
    .value(QStringLiteral("status")).toObject();
  const auto lidar_status = state.value(QStringLiteral("lidar_status")).toObject();
  const auto connection = drive_status.value(QStringLiteral("linked")).isBool()
    ? (drive_status.value(QStringLiteral("linked")).toBool()
      ? QStringLiteral("Connected") : QStringLiteral("Disconnected"))
    : QStringLiteral("Unavailable");
  const auto armed = drive_status.value(QStringLiteral("armed")).isBool()
    ? (drive_status.value(QStringLiteral("armed")).toBool()
      ? QStringLiteral("Armed") : QStringLiteral("Disarmed"))
    : QStringLiteral("Unavailable");
  const auto battery_value = hardware_status.value(QStringLiteral("battery_v"));
  const auto battery = battery_value.isDouble()
    ? QStringLiteral("%1%2 V").arg(
        offline_preview ? QStringLiteral("Simulated ") : QString(),
        QString::number(battery_value.toDouble(), 'f', 2))
    : QStringLiteral("Unavailable");
  auto lidar = QStringLiteral("Unavailable");
  if (lidar_status.value(QStringLiteral("available")).toBool()) {
    const auto motor = lidar_status.value(QStringLiteral("motor")).toString();
    lidar = lidar_status.value(QStringLiteral("pending")).toBool()
      ? QStringLiteral("Pending")
      : motor == QStringLiteral("RUN") ? QStringLiteral("Running")
      : motor == QStringLiteral("STOP") ? QStringLiteral("Stopped")
      : motor == QStringLiteral("FAULT") ? QStringLiteral("Fault")
      : lidar_status.value(QStringLiteral("status")).toString(QStringLiteral("Unavailable"));
  } else if (lidar_status.value(QStringLiteral("status")).isString()) {
    lidar = lidar_status.value(QStringLiteral("status")).toString();
  }
  const auto stop_reason = drive_status.value(QStringLiteral("stop_reason")).toString();
  const auto safety = stop_reason.isEmpty() ? QStringLiteral("Unavailable") :
    stop_reason == QStringLiteral("none") ? QStringLiteral("Clear") : stop_reason;
  const auto ros = health.value(QStringLiteral("ros")).isBool()
    ? (health.value(QStringLiteral("ros")).toBool()
      ? QStringLiteral("ROS ready") : QStringLiteral("ROS not ready"))
    : QStringLiteral("ROS Unavailable");
  const auto status_text = QStringLiteral(
    "Link %1 · %2 · Battery %3 · LiDAR %4\nSafety %5 · Mission %6 · %7")
    .arg(connection, armed, battery, lidar, safety, mission_label, ros);
  const auto mission_reason = mission.value(QStringLiteral("reason")).toString();
  state_label_->setText(mission_reason.isEmpty()
    ? status_text
    : QStringLiteral("%1\n%2").arg(status_text, mission_reason));
  const auto robot = current_mode_ == QStringLiteral("robot");
  arm_button_->setVisible(robot || offline_preview);
  disarm_button_->setVisible(robot || offline_preview);
  lidar_start_button_->setVisible(robot || offline_preview);
  lidar_stop_button_->setVisible(robot || offline_preview);
  setReadOnly(!hasLease());
}

void OperatorPanel::updateNavGoalCandidate(const QString & json)
{
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    setStatus(QStringLiteral("RViz Nav Goal was invalid."));
    return;
  }
  const auto candidate = document.object();
  if (candidate.value(QStringLiteral("frame_id")).toString() != QStringLiteral("map")) {
    setStatus(QStringLiteral("RViz Nav Goal must use the map frame."));
    return;
  }
  if (!hasLease()) {
    setStatus(QStringLiteral("Claim control before submitting an RViz Nav Goal."));
    return;
  }
  if (current_control_source_ != QStringLiteral("rviz") ||
    source_switch_status_ == QStringLiteral("pending"))
  {
    setStatus(QStringLiteral("Motion is locked until the drive reports RViz as the active source."));
    return;
  }
  if (current_drive_mode_ != QStringLiteral("auto")) {
    setStatus(QStringLiteral("Switch to Auto mode before submitting an RViz Nav Goal."));
    return;
  }
  const auto x = candidate.value(QStringLiteral("x")).toDouble();
  const auto y = candidate.value(QStringLiteral("y")).toDouble();
  const auto qz = candidate.value(QStringLiteral("qz")).toDouble();
  const auto qw = candidate.value(QStringLiteral("qw")).toDouble();
  const auto quaternion_norm = std::hypot(qz, qw);
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(qz) ||
    !std::isfinite(qw) || !std::isfinite(quaternion_norm) || quaternion_norm < 1e-9)
  {
    setStatus(QStringLiteral("RViz Nav Goal pose is invalid."));
    return;
  }
  const auto normalized_z = qz / quaternion_norm;
  const auto normalized_w = qw / quaternion_norm;
  const auto yaw = std::atan2(
    2.0 * normalized_w * normalized_z, 1.0 - 2.0 * normalized_z * normalized_z);
  sendCommand(QJsonObject{
    {"type", "navigate_goal"}, {"x", x}, {"y", y}, {"yaw", yaw}});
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
  const auto rviz_ready = current_control_source_ == QStringLiteral("rviz") &&
    source_switch_status_ != QStringLiteral("pending");
  manual_button_->setEnabled(!read_only && rviz_ready);
  auto_button_->setEnabled(!read_only && rviz_ready);
  arm_button_->setEnabled(!read_only && rviz_ready);
  disarm_button_->setEnabled(!read_only);
  lidar_start_button_->setEnabled(!read_only);
  lidar_stop_button_->setEnabled(!read_only);
  stop_button_->setEnabled(!read_only);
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
