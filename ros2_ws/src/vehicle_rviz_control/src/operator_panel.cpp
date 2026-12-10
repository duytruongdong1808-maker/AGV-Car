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

#include "vehicle_rviz_control/control_source_switch.hpp"

#include <QApplication>
#include <QComboBox>
#include <QDateTime>
#include <QEvent>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QKeyEvent>
#include <QMessageBox>
#include <QSignalBlocker>
#include <QStringList>
#include <QLabel>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QTimer>
#include <QUuid>
#include <QVBoxLayout>

#include <cmath>
#include <exception>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>

namespace vehicle_rviz_control
{

namespace
{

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

  auto * source = new QGroupBox(QStringLiteral("Vehicle control source"), content);
  source_controls_ = source;
  auto * source_layout = new QVBoxLayout(source);
  source_label_ = new QLabel(QStringLiteral("Stop/disarm, wait for odometry, and release the PS4 controls."), source);
  source_label_->setWordWrap(true);
  source_layout->addWidget(source_label_);
  auto * source_buttons = new QHBoxLayout();
  switch_ps4_button_ = makeButton(QStringLiteral("Switch to PS4"), source);
  switch_rviz_button_ = makeButton(QStringLiteral("Switch to RViz"), source);
  source_buttons->addWidget(switch_ps4_button_);
  source_buttons->addWidget(switch_rviz_button_);
  source_layout->addLayout(source_buttons);
  source_controls_->hide();
  layout->addWidget(source);
  connect(switch_ps4_button_, &QPushButton::clicked, this, [this]() {
    requestSourceSwitch(QStringLiteral("ps4"));
  });
  connect(switch_rviz_button_, &QPushButton::clicked, this, [this]() {
    requestSourceSwitch(QStringLiteral("rviz"));
  });

  auto * status = new QGroupBox(QStringLiteral("Status"), content);
  auto * status_layout = new QVBoxLayout(status);
  state_label_ = new QLabel(QStringLiteral("Robot status unavailable"), status);
  state_label_->setWordWrap(true);
  status_label_ = new QLabel(QStringLiteral("Read-only until control is claimed."), status);
  status_label_->setWordWrap(true);
  status_layout->addWidget(state_label_);
  status_layout->addWidget(status_label_);
  layout->addWidget(status);

  auto * lidar = new QGroupBox(QStringLiteral("LiDAR"), content);
  auto * lidar_layout = new QHBoxLayout(lidar);
  lidar_start_button_ = makeButton(QStringLiteral("Start LiDAR"), lidar);
  lidar_stop_button_ = makeButton(QStringLiteral("Stop LiDAR"), lidar);
  lidar_layout->addWidget(lidar_start_button_);
  lidar_layout->addWidget(lidar_stop_button_);
  layout->addWidget(lidar);

  auto * drive = new QGroupBox(QStringLiteral("Vehicle"), content);
  auto * drive_layout = new QVBoxLayout(drive);
  auto * drive_buttons = new QHBoxLayout();
  start_button_ = makeButton(QStringLiteral("Start"), drive);
  stop_button_ = makeButton(QStringLiteral("Stop"), drive);
  stop_button_->setStyleSheet(QStringLiteral(
    "QPushButton:enabled { background: #b4232e; color: white; font-weight: bold; }"));
  drive_buttons->addWidget(start_button_);
  drive_buttons->addWidget(stop_button_);
  drive_layout->addLayout(drive_buttons);
  goal_label_ = new QLabel(QStringLiteral("Select a goal, then press Start."), drive);
  goal_label_->setWordWrap(true);
  drive_layout->addWidget(goal_label_);
  layout->addWidget(drive);

  auto * maps = new QGroupBox(QStringLiteral("Map and Home"), content);
  map_panel_ = maps;
  auto * map_layout = new QVBoxLayout(maps);
  saved_maps_ = new QComboBox(maps);
  saved_maps_->setPlaceholderText(QStringLiteral("Select map"));
  map_layout->addWidget(saved_maps_);
  preview_map_button_ = makeButton(QStringLiteral("Preview saved map"), maps);
  map_layout->addWidget(preview_map_button_);
  auto * map_buttons = new QHBoxLayout();
  save_map_button_ = makeButton(QStringLiteral("Save map"), maps);
  remove_map_button_ = makeButton(QStringLiteral("Remove map"), maps);
  map_buttons->addWidget(save_map_button_);
  map_buttons->addWidget(remove_map_button_);
  map_layout->addLayout(map_buttons);
  auto * home_buttons = new QHBoxLayout();
  set_home_button_ = makeButton(QStringLiteral("Set Home"), maps);
  return_home_button_ = makeButton(QStringLiteral("Return Home"), maps);
  home_buttons->addWidget(set_home_button_);
  home_buttons->addWidget(return_home_button_);
  map_layout->addLayout(home_buttons);
  cancel_home_button_ = makeButton(QStringLiteral("Cancel home"), maps);
  map_layout->addWidget(cancel_home_button_);
  map_status_ = new QLabel(maps);
  map_status_->setWordWrap(true);
  map_layout->addWidget(map_status_);
  layout->addWidget(maps);
  map_panel_->hide();

  connect(saved_maps_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
    refreshMapControls();
  });
  connect(preview_map_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "preview_map"}, {"name", saved_maps_->currentText()}});
  });
  connect(save_map_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "save_map"}});
  });
  connect(remove_map_button_, &QPushButton::clicked, this, [this]() {
    if (QMessageBox::question(this, QStringLiteral("Remove working map"),
      QStringLiteral("Discard the current working map and start a new scan? Saved maps are kept."),
      QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
    {
      return;
    }
    if (!remove_map_button_->isEnabled()) {
      return;
    }
    resetStart();
    remove_request_id_ = sendCommand(QJsonObject{{"type", "remove_working_map"}});
    refreshMapControls();
  });
  connect(set_home_button_, &QPushButton::clicked, this, [this]() {
    if (home_goal_) {
      resetStart();
    }
    sendCommand(QJsonObject{{"type", "set_home"}});
  });
  connect(return_home_button_, &QPushButton::clicked, this, [this]() {
    resetStart();
    home_request_id_ = sendCommand(QJsonObject{{"type", "stage_home"}});
    refreshMapControls();
  });
  connect(cancel_home_button_, &QPushButton::clicked, this, [this]() {
    if (home_goal_ && (start_.busy() || selected_goal_.isEmpty())) {
      onStop();
    } else {
      resetStart();
    }
    refreshMapControls();
  });
  layout->addStretch(1);

  connect(claim_button_, &QPushButton::clicked, this, &OperatorPanel::onClaim);
  connect(release_button_, &QPushButton::clicked, this, &OperatorPanel::onRelease);
  connect(start_button_, &QPushButton::clicked, this, &OperatorPanel::onStart);
  connect(stop_button_, &QPushButton::clicked, this, &OperatorPanel::onStop);
  connect(lidar_start_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "lidar_motor"}, {"action", "start"}});
  });
  connect(lidar_stop_button_, &QPushButton::clicked, this, [this]() {
    sendCommand(QJsonObject{{"type", "lidar_motor"}, {"action", "stop"}});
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
  preview_publisher_ = node_->create_publisher<visualization_msgs::msg::Marker>(
    "/operator/rviz_goal_preview", state_qos);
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
  nav_goal_candidate_subscriber_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/operator/rviz_goal_candidate", rclcpp::QoS(1).reliable(),
    [guard](const geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
      if (!guard) {
        return;
      }
      const auto & pose = message->pose;
      Q_EMIT guard->navGoalCandidateMessage(QJsonDocument(QJsonObject{
        {"frame_id", QString::fromStdString(message->header.frame_id)},
        {"stamp_sec", message->header.stamp.sec},
        {"stamp_nsec", static_cast<int>(message->header.stamp.nanosec)},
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
  connect(this, &OperatorPanel::mapManagerMessage, this, &OperatorPanel::updateMapManager,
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
          guard->owner_confirmed_ = false;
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
  resetStart();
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
          guard->setReadOnly(true);
          guard->ownership_label_->setText(QStringLiteral("Read-only · operator lease lost."));
          guard->setStatus(reason.isEmpty() ? QStringLiteral("Operator lease expired.") : reason);
        }
      }, Qt::QueuedConnection);
    });
}

QString OperatorPanel::sendCommand(QJsonObject command)
{
  if (!hasLease()) {
    setStatus(QStringLiteral("Read-only · claim control before sending commands."));
    return {};
  }
  if (!command_client_ || !command_client_->service_is_ready()) {
    setStatus(QStringLiteral("Shared command service is unavailable."));
    return {};
  }
  const auto request_id = nextRequestId();
  command.insert(QStringLiteral("requestId"), request_id);
  auto request = std::make_shared<vehicle_operator_interfaces::srv::OperatorCommand::Request>();
  request->client_id = client_id_.toStdString();
  request->lease_id = lease_id_.toStdString();
  request->command_json = QJsonDocument(command).toJson(QJsonDocument::Compact).toStdString();
  pending_request_id_ = request_id;
  QPointer<OperatorPanel> guard(this);
  command_client_->async_send_request(
    request, [guard, request_id](
      rclcpp::Client<vehicle_operator_interfaces::srv::OperatorCommand>::SharedFuture future)
    {
      bool accepted = false;
      QString reason;
      try {
        const auto response = future.get();
        accepted = response->accepted;
        reason = QString::fromStdString(response->reason);
      } catch (const std::exception &) {
        reason = QStringLiteral("Command response unavailable.");
      }
      if (!guard || accepted) {
        return;
      }
      QMetaObject::invokeMethod(guard.data(), [guard, request_id, reason]() {
        if (!guard) {
          return;
        }
        if (guard->home_request_id_ == request_id) {
          guard->home_request_id_.clear();
        }
        if (guard->remove_request_id_ == request_id) {
          guard->remove_request_id_.clear();
        }
        guard->refreshMapControls();
        if (guard->source_request_id_ == request_id) {
          guard->finishSourceSwitch(reason.isEmpty() ?
            QStringLiteral("Source switch was rejected.") : reason);
        } else if (guard->start_request_id_ == request_id) {
          guard->abortStart(reason);
        } else if (guard->pending_request_id_ == request_id) {
          guard->setStatus(reason.isEmpty() ? QStringLiteral("Command was rejected.") : reason);
        }
      }, Qt::QueuedConnection);
    });
  return request_id;
}

bool OperatorPanel::eventFilter(QObject * watched, QEvent * event)
{
  if (event->type() == QEvent::ApplicationDeactivate ||
    (event->type() == QEvent::WindowDeactivate && watched == window()))
  {
    if (start_.busy()) {
      abortStart(QStringLiteral("Vehicle Start canceled when RViz lost focus."));
    } else {
      resetStart();
    }
  }
  if (event->type() == QEvent::KeyPress && window()->isActiveWindow()) {
    const auto * key_event = static_cast<QKeyEvent *>(event);
    if (key_event->key() == Qt::Key_Space && !key_event->isAutoRepeat()) {
      onStop();
      return true;
    }
  }
  return rviz_common::Panel::eventFilter(watched, event);
}

bool OperatorPanel::sourceStateFresh() const
{
  const auto age = QDateTime::currentMSecsSinceEpoch() - gateway_stamp_ms_;
  return drive_linked_ && age >= 0 && age <= 1500;
}

bool OperatorPanel::canSwitchSource(const QString & target) const
{
  const bool known_source = current_control_source_ == QStringLiteral("rviz") ||
    current_control_source_ == QStringLiteral("ps4");
  const bool valid_target = target == QStringLiteral("rviz") || target == QStringLiteral("ps4");
  const bool busy = start_.busy() || mission_active_ || !source_request_id_.isEmpty() ||
    source_switch_status_ == QStringLiteral("pending");
  return current_mode_ == QStringLiteral("robot") && can_request_source_switch(
    hasLease() && owner_confirmed_ && !read_only_, sourceStateFresh(),
    drive_disarmed_and_stopped_, ps4_neutral_, busy,
    known_source && valid_target && target != current_control_source_);
}

void OperatorPanel::requestSourceSwitch(const QString & target)
{
  if (!canSwitchSource(target)) {
    refreshSourceControls();
    return;
  }
  resetStart();  // Never reuse a goal staged before a change of authority.
  const auto request_id = sendCommand(QJsonObject{
    {"type", "set_control_source"}, {"source", target}});
  if (request_id.isEmpty()) {
    return;
  }
  source_request_id_ = request_id;
  source_target_ = target;
  source_acknowledged_ = false;
  source_label_->setText(QStringLiteral("Waiting for firmware to confirm %1…").arg(target.toUpper()));
  setReadOnly(read_only_);
  QTimer::singleShot(8000, this, [this, request_id]() {
    if (source_request_id_ == request_id) {
      finishSourceSwitch(QStringLiteral("Source switch was not confirmed. Check the actual source."));
    }
  });
}

void OperatorPanel::finishSourceSwitch(const QString & message)
{
  if (pending_request_id_ == source_request_id_) {
    pending_request_id_.clear();
  }
  source_request_id_.clear();
  source_target_.clear();
  source_acknowledged_ = false;
  source_label_->setText(message);
  setReadOnly(read_only_);
}

void OperatorPanel::checkSourceSwitchConfirmation()
{
  if (!source_request_id_.isEmpty() && is_source_switch_confirmed(
      source_acknowledged_, sourceStateFresh(),
      source_switch_status_ == QStringLiteral("confirmed") &&
      current_control_source_ == source_target_))
  {
    const auto target = source_target_.toUpper();
    finishSourceSwitch(QStringLiteral("Firmware confirmed: %1").arg(target));
  }
}

void OperatorPanel::refreshSourceControls()
{
  switch_ps4_button_->setEnabled(canSwitchSource(QStringLiteral("ps4")));
  switch_rviz_button_->setEnabled(canSwitchSource(QStringLiteral("rviz")));
}

bool OperatorPanel::canStart() const
{
  const auto age = QDateTime::currentMSecsSinceEpoch() - gateway_stamp_ms_;
  // Only the real robot has an ESP32 control-source selector.
  const bool source_ready = current_mode_ == QStringLiteral("simulation") ||
    (current_mode_ == QStringLiteral("robot") &&
    current_control_source_ == QStringLiteral("rviz") &&
    source_switch_status_ != QStringLiteral("pending") && source_request_id_.isEmpty());
  return hasLease() && owner_confirmed_ && !read_only_ && age >= 0 && age <= 1500 &&
         navigation_ready_ && !mission_active_ && source_ready &&
         remove_request_id_.isEmpty() &&
         !map_manager_.value(QStringLiteral("workingResetPending")).toBool() &&
         !map_manager_.value(QStringLiteral("workingResetUncertain")).toBool();
}

void OperatorPanel::showGoalPreview()
{
  if (!preview_publisher_) {
    return;
  }
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "map";
  marker.ns = "staged_goal";
  marker.type = visualization_msgs::msg::Marker::ARROW;
  marker.action = selected_goal_.isEmpty() ?
    visualization_msgs::msg::Marker::DELETE : visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = selected_goal_.value(QStringLiteral("x")).toDouble();
  marker.pose.position.y = selected_goal_.value(QStringLiteral("y")).toDouble();
  marker.pose.position.z = 0.06;
  const auto yaw = selected_goal_.value(QStringLiteral("yaw")).toDouble();
  marker.pose.orientation.z = std::sin(yaw / 2.0);
  marker.pose.orientation.w = std::cos(yaw / 2.0);
  marker.scale.x = 0.35;
  marker.scale.y = 0.10;
  marker.scale.z = 0.10;
  marker.color.r = 1.0f;
  marker.color.g = 0.65f;
  marker.color.a = 1.0f;
  preview_publisher_->publish(marker);
}

void OperatorPanel::resetStart()
{
  ++start_generation_;
  const auto had_goal = !selected_goal_.isEmpty();
  selected_goal_ = {};
  if (had_goal) {
    showGoalPreview();
  }
  if (node_) {
    candidate_cutoff_ns_ = node_->get_clock()->now().nanoseconds();
  }
  home_request_id_.clear();
  home_goal_ = false;
  start_.reset();
  start_seen_armed_ = false;
  start_request_id_.clear();
  goal_label_->setText(QStringLiteral("Select a goal, then press Start."));
  start_button_->setEnabled(false);
}

void OperatorPanel::onStart()
{
  if (selected_goal_.isEmpty() || !canStart() || !start_.begin()) {
    return;
  }
  start_button_->setEnabled(false);
  goal_label_->setText(QStringLiteral("Checking drive and navigation…"));
  const auto generation = ++start_generation_;
  QTimer::singleShot(6000, this, [this, generation]() {
    if (generation == start_generation_ && start_.busy()) {
      const auto reason = !current_armed_ && current_mode_ == QStringLiteral("robot")
        ? QStringLiteral("Start timed out waiting for firmware ARM.")
        : !current_auto_lock_
        ? QStringLiteral("Start timed out waiting for firmware Auto lock.")
        : QStringLiteral("Start timed out waiting for the Navigation reply.");
      abortStart(QStringLiteral("%1 See the ROS log, then select a new goal.").arg(reason));
    }
  });
  advanceStart();
}

void OperatorPanel::onStop()
{
  resetStart();
  const auto command = current_mode_ == QStringLiteral("simulation") ? "soft_stop" : "drive_disarm";
  if (!sendCommand(QJsonObject{{"type", command}}).isEmpty()) {
    setStatus(QStringLiteral("Vehicle stop requested · LiDAR unchanged."));
  }
}

void OperatorPanel::abortStart(const QString & reason)
{
  onStop();
  if (!reason.isEmpty()) {
    goal_label_->setText(reason);
  }
}

void OperatorPanel::advanceStart()
{
  if (!start_.busy()) {
    return;
  }
  if (!canStart() && !start_.submitted()) {
    abortStart(QStringLiteral("Safety readiness lost. Select a new goal."));
    return;
  }
  const bool armed = current_mode_ == QStringLiteral("simulation") || current_armed_;
  if (start_seen_armed_ && !armed && !start_.submitted()) {
    abortStart(QStringLiteral("Drive disarmed. Select a new goal."));
    return;
  }
  start_seen_armed_ = armed;
  const auto action = start_.next(
    armed, current_drive_mode_ == QStringLiteral("auto"), current_auto_lock_);
  if (action == StartSequence::Action::none) {
    return;
  }

  if (action == StartSequence::Action::arm) {
    start_request_id_ = sendCommand(QJsonObject{{"type", "drive_arm"}});
  } else if (action == StartSequence::Action::enable_auto) {
    start_request_id_ = sendCommand(QJsonObject{{"type", "set_drive_mode"}, {"mode", "auto"}});
  } else {
    const auto goal = std::exchange(selected_goal_, QJsonObject{});
    showGoalPreview();
    start_request_id_ = sendCommand(goal);
    goal_label_->setText(QStringLiteral("Nav Goal submitted."));
  }
  if (start_request_id_.isEmpty()) {
    abortStart(QStringLiteral("Could not send Start. Select a new goal."));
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
    owner_confirmed_ = false;
    lease_id_.clear();
    ownership_label_->setText(QStringLiteral("Safety handoff in progress · read-only."));
  } else if (owner.value(QStringLiteral("owner_present")).toBool()) {
    ownership_label_->setText(owner_id == client_id_
      ? QStringLiteral("Exclusive operator lease active.")
      : QStringLiteral("Read-only · another operator owns control."));
    owner_confirmed_ = owner_id == client_id_;
    if (!owner_confirmed_) {
      lease_id_.clear();
    }
  } else {
    if (owner_confirmed_) {
      lease_id_.clear();
    }
    owner_confirmed_ = false;
    ownership_label_->setText(QStringLiteral("Read-only · claim control to operate."));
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
  const auto armed_flag = drive_status.value(QStringLiteral("armed"));
  const auto motion_flag = drive_status.value(QStringLiteral("motion_enabled"));
  const auto ps4_input = drive_status.value(QStringLiteral("ps4_active"));
  drive_linked_ = drive_status.value(QStringLiteral("linked")).toBool();
  const auto velocity = state.value(QStringLiteral("velocity")).toObject();
  const auto near_zero = [&velocity](const char * axis) {
      const auto component = velocity.value(QString::fromLatin1(axis));
      return component.isDouble() && std::abs(component.toDouble()) <= 0.01;
    };
  drive_disarmed_and_stopped_ = armed_flag.isBool() && !armed_flag.toBool() &&
    motion_flag.isBool() && !motion_flag.toBool() &&
    near_zero("vx") && near_zero("vy") && near_zero("wz");
  ps4_neutral_ = ps4_input.isBool() && !ps4_input.toBool();
  current_armed_ = drive_status.value(QStringLiteral("armed")).isBool()
    ? drive_status.value(QStringLiteral("armed")).toBool()
    : state.value(QStringLiteral("armed")).toBool();
  current_auto_lock_ = offline_preview || current_mode_ != QStringLiteral("robot") ||
    drive_status.value(QStringLiteral("auto_locked")).toBool();
  const auto mission_label = mission.value(QStringLiteral("state")).toString(
    QStringLiteral("idle"));
  const auto navigation = state.value(QStringLiteral("navigation")).toObject()
    .value(QStringLiteral("state")).toString();
  mission_active_ = mission_label == QStringLiteral("planning") ||
    mission_label == QStringLiteral("navigating") ||
    mission_label == QStringLiteral("waiting_for_obstacle") ||
    mission_label == QStringLiteral("running") ||
    navigation == QStringLiteral("pending") || navigation == QStringLiteral("active") ||
    navigation == QStringLiteral("canceling");
  const auto unready = health.value(QStringLiteral("nav2_unready"));
  gateway_stamp_ms_ = static_cast<qint64>(state.value(QStringLiteral("stamp")).toDouble());
  if (offline_preview && gateway_stamp_ms_ == 0) {
    gateway_stamp_ms_ = QDateTime::currentMSecsSinceEpoch();
  }
  const auto previously_ready = navigation_ready_;
  navigation_ready_ = (state.value(QStringLiteral("valid")).toBool() || offline_preview) &&
    (offline_preview || health.value(QStringLiteral("controller")).toBool()) &&
    health.value(QStringLiteral("lidar")).toBool() &&
    health.value(QStringLiteral("odometry")).toBool() &&
    health.value(QStringLiteral("localization")).toBool() &&
    (offline_preview || (unready.isArray() && unready.toArray().isEmpty())) &&
    (current_mode_ == QStringLiteral("simulation") ||
    drive_status.value(QStringLiteral("linked")).toBool());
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
  auto status_text = QStringLiteral(
    "Link %1 · %2 · Battery %3 · LiDAR %4\nSafety %5 · Mission %6 · %7")
    .arg(connection, armed, battery, lidar, safety, mission_label, ros);
  if (current_mode_ == QStringLiteral("robot") && !offline_preview) {
    const auto ps4_connected = control_source.value(QStringLiteral("ps4_connected"));
    const auto ps4 = ps4_connected.isBool()
      ? (ps4_connected.toBool() ? QStringLiteral("connected") : QStringLiteral("not connected"))
      : QStringLiteral("unknown");
    const auto gate = hardware_status.value(QStringLiteral("ps4_drive_gate")).toString();
    const auto snapshot_stale = hardware_status.value(QStringLiteral("control")).toObject()
      .value(QStringLiteral("snapshot_stale"));
    const auto age_s = state.value(QStringLiteral("hardware_status")).toObject()
      .value(QStringLiteral("age_s"));
    status_text += QStringLiteral("\nSource %1 · PS4 %2").arg(current_control_source_, ps4);
    if (!gate.isEmpty() && snapshot_stale.isBool() && !snapshot_stale.toBool() &&
      age_s.isDouble() && age_s.toDouble() < 1.0)
    {
      status_text += QStringLiteral(" · %1").arg(gate);
    }
  }
  const auto admission = state.value(QStringLiteral("last_admission_diagnostic")).toObject();
  auto admission_reason = admission.value(QStringLiteral("reason")).toString();
  if (!admission_reason.isEmpty()) {
    status_text += QStringLiteral("\nLast goal rejected before Nav2: %1").arg(
      admission_reason.replace(QLatin1Char('_'), QLatin1Char(' ')));
  }
  const auto mission_reason = mission.value(QStringLiteral("reason")).toString();
  state_label_->setText(mission_reason.isEmpty()
    ? status_text
    : QStringLiteral("%1\n%2").arg(status_text, mission_reason));
  const auto robot = current_mode_ == QStringLiteral("robot");
  if (previously_ready && !navigation_ready_ && !start_.busy()) {
    resetStart();
  }
  lidar_start_button_->setVisible(robot || offline_preview);
  lidar_stop_button_->setVisible(robot || offline_preview);
  source_controls_->setVisible(robot && !offline_preview);
  setReadOnly(!hasLease());
  checkSourceSwitchConfirmation();
  advanceStart();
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
  if (!node_ || !hasLease() || mission_active_ || start_.busy() ||
    !remove_request_id_.isEmpty() ||
    map_manager_.value(QStringLiteral("workingResetPending")).toBool() ||
    map_manager_.value(QStringLiteral("workingResetUncertain")).toBool())
  {
    return;
  }
  const auto ns = static_cast<qint64>(candidate.value(QStringLiteral("stamp_sec")).toInt()) *
    1000000000LL + candidate.value(QStringLiteral("stamp_nsec")).toInt();
  const auto age = node_->get_clock()->now().nanoseconds() - ns;
  if (ns <= candidate_cutoff_ns_ || age < 0 || age > 2000000000LL) {
    return;
  }
  for (const auto * key : {"x", "y", "qz", "qw"}) {
    if (!candidate.value(QString::fromLatin1(key)).isDouble()) {
      return;
    }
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
  home_goal_ = false;
  home_request_id_.clear();
  selected_goal_ = QJsonObject{
    {"type", "navigate_goal"}, {"x", x}, {"y", y}, {"yaw", yaw}};
  goal_label_->setText(QStringLiteral("Goal selected (%1, %2) · Waiting for Start")
    .arg(x, 0, 'f', 2).arg(y, 0, 'f', 2));
  showGoalPreview();
  start_button_->setEnabled(canStart());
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
  if (!source_request_id_.isEmpty() && request_id == source_request_id_) {
    if (ok) {
      source_acknowledged_ = true;
      checkSourceSwitchConfirmation();
    } else {
      finishSourceSwitch(result.value(QStringLiteral("error")).toString(
          QStringLiteral("Source switch failed.")));
    }
    return;
  }
  if (request_id == remove_request_id_) {
    remove_request_id_.clear();
  }
  if (request_id == home_request_id_) {
    home_request_id_.clear();
    if (ok && hasLease() && !mission_active_ && !start_.busy()) {
      const auto home = result.value(QStringLiteral("home")).toObject();
      if (home.value("x").isDouble() && home.value("y").isDouble() && home.value("yaw").isDouble()) {
        selected_goal_ = QJsonObject{
          {"type", "navigate_goal"}, {"x", home.value("x")}, {"y", home.value("y")},
          {"yaw", home.value("yaw")}};
        home_goal_ = true;
        showGoalPreview();
        goal_label_->setText(QStringLiteral("Home selected. Press Start to return."));
        start_button_->setEnabled(canStart());
      }
    }
  }
  refreshMapControls();
  if (request_id == start_request_id_) {
    start_request_id_.clear();
    if (!ok) {
      abortStart(result.value(QStringLiteral("error")).toString(QStringLiteral("Start failed.")));
      return;
    }
    const auto submitted = start_.submitted();
    start_.acknowledge();
    if (submitted) {
      goal_label_->setText(QStringLiteral("Nav Goal accepted."));
    }
  }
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
  release_button_->setEnabled(!read_only && source_request_id_.isEmpty() &&
    source_switch_status_ != QStringLiteral("pending"));
  if (read_only) {
    resetStart();
  }
  start_button_->setEnabled(canStart() && !selected_goal_.isEmpty() && !start_.busy());
  lidar_start_button_->setEnabled(!read_only);
  lidar_stop_button_->setEnabled(!read_only);
  stop_button_->setEnabled(!read_only);
  refreshSourceControls();
  refreshMapControls();
}

void OperatorPanel::updateMapManager(const QString & json)
{
  const auto payload = QJsonDocument::fromJson(json.toUtf8()).object()
    .value(QStringLiteral("payload")).toObject();
  if (payload.isEmpty()) {
    return;
  }
  map_manager_ = payload;
  QStringList names;
  for (const auto & entry : payload.value(QStringLiteral("maps")).toArray()) {
    const auto name = entry.toObject().value(QStringLiteral("name")).toString();
    if (!name.isEmpty()) {
      names.append(name);
    }
  }
  QStringList displayed;
  for (int i = 0; i < saved_maps_->count(); ++i) {
    displayed.append(saved_maps_->itemText(i));
  }
  if (names != displayed) {
    const QSignalBlocker blocker(saved_maps_);
    const auto selected = saved_maps_->currentText();
    saved_maps_->clear();
    saved_maps_->addItems(names);
    saved_maps_->setCurrentIndex(saved_maps_->findText(selected));
  }
  const auto reset = payload.value(QStringLiteral("workingResetPending")).toBool();
  const auto uncertain = payload.value(QStringLiteral("workingResetUncertain")).toBool();
  if ((reset || uncertain) && !start_.busy() && !selected_goal_.isEmpty()) {
    resetStart();
  }
  const auto preview_message = payload.value(QStringLiteral("previewMessage")).toString();
  map_status_->setText(reset ? QStringLiteral("Waiting for a fresh SLAM map.") :
    uncertain ? QStringLiteral("Map reset was not confirmed. Retry Remove map.") :
    preview_message.isEmpty() ? payload.value(QStringLiteral("catalogError")).toString() :
    preview_message);
  map_panel_->show();
  start_button_->setEnabled(canStart() && !selected_goal_.isEmpty() && !start_.busy());
  refreshMapControls();
}

void OperatorPanel::refreshMapControls()
{
  const auto mapping = map_manager_.value(QStringLiteral("mode")).toString() ==
    QStringLiteral("mapping");
  const auto reset = !remove_request_id_.isEmpty() ||
    map_manager_.value(QStringLiteral("workingResetPending")).toBool();
  const auto uncertain = map_manager_.value(QStringLiteral("workingResetUncertain")).toBool();
  const auto waiting_home = !home_request_id_.isEmpty();
  const auto idle = hasLease() && !read_only_ && !current_armed_ && !mission_active_ &&
    !start_.busy() && !reset && !waiting_home && source_request_id_.isEmpty() &&
    source_switch_status_ != QStringLiteral("pending");
  const auto ready = idle && mapping && !uncertain;
  saved_maps_->setEnabled(ready);
  preview_map_button_->setEnabled(ready && saved_maps_->currentIndex() >= 0 &&
    map_manager_.value(QStringLiteral("canPreview")).toBool());
  save_map_button_->setEnabled(ready);
  remove_map_button_->setEnabled(idle && mapping);
  set_home_button_->setEnabled(ready);
  return_home_button_->setEnabled(ready &&
    map_manager_.value(QStringLiteral("workingHomeSet")).toBool());
  cancel_home_button_->setEnabled(hasLease() && !read_only_ &&
    (waiting_home || (home_goal_ && (start_.busy() || mission_active_ ||
    !selected_goal_.isEmpty()))));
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
