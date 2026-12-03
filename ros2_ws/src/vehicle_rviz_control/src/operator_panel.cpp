#include "vehicle_rviz_control/operator_panel.hpp"
#include <QComboBox>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QMessageBox>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTimer>
#include <QUuid>
#include <QVBoxLayout>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
namespace vehicle_rviz_control {
OperatorPanel::OperatorPanel(QWidget * parent) : rviz_common::Panel(parent),
  client_id_(QStringLiteral("rviz-%1").arg(QUuid::createUuid().toString(QUuid::WithoutBraces)))
{
  auto * outer = new QVBoxLayout(this);
  auto * scroll = new QScrollArea(this); scroll->setWidgetResizable(true); outer->addWidget(scroll);
  auto * content = new QWidget(scroll); scroll->setWidget(content); auto * layout = new QVBoxLayout(content);
  offline_preview_label_ = new QLabel(QStringLiteral("OFFLINE PREVIEW"), content);
  offline_preview_label_->setVisible(false); layout->addWidget(offline_preview_label_);
  auto * status = new QGroupBox(QStringLiteral("Status"), content); auto * sl = new QVBoxLayout(status);
  state_label_ = new QLabel(QStringLiteral("Robot status unavailable"), status); state_label_->setWordWrap(true);
  status_label_ = new QLabel(QStringLiteral("Ready"), status); status_label_->setWordWrap(true);
  sl->addWidget(state_label_); sl->addWidget(status_label_);
  extra_buffer_label_ = new QLabel(status);
  sl->addWidget(extra_buffer_label_);
  auto * buffer_row = new QHBoxLayout();
  extra_buffer_toggle_ = new QPushButton(QStringLiteral("Toggle extra buffer"), status);
  extra_buffer_apply_ = new QPushButton(QStringLiteral("Apply distance"), status);
  extra_buffer_cm_ = new QSpinBox(status);
  extra_buffer_cm_->setRange(0, 20);
  extra_buffer_cm_->setSuffix(QStringLiteral(" cm"));
  extra_buffer_cm_->setToolTip(QStringLiteral("Extra distance above the existing stop clearance"));
  extra_buffer_cm_->setValue(10);
  buffer_row->addWidget(extra_buffer_toggle_);
  buffer_row->addWidget(extra_buffer_cm_);
  buffer_row->addWidget(extra_buffer_apply_);
  sl->addLayout(buffer_row);
  extra_buffer_timer_ = new QTimer(this);
  extra_buffer_timer_->setSingleShot(true);
  extra_buffer_timer_->setInterval(900);
  connect(extra_buffer_timer_, &QTimer::timeout, this, &OperatorPanel::clearExtraBuffer);
  connect(extra_buffer_toggle_, &QPushButton::clicked, this, [this]() {
    submitExtraBuffer(!extra_buffer_enabled_, confirmed_extra_buffer_cm_);
  });
  connect(extra_buffer_apply_, &QPushButton::clicked, this, [this]() {
    submitExtraBuffer(extra_buffer_enabled_, extra_buffer_cm_->value());
  });
  clearExtraBuffer();
  layout->addWidget(status);
  auto * mapping = new QGroupBox(QStringLiteral("Mapping"), content); auto * ml = new QVBoxLayout(mapping);
  auto add = [this](QVBoxLayout * box, const QString & label, const char * type) {
    auto * button = new QPushButton(label); box->addWidget(button);
    connect(button, &QPushButton::clicked, this, [this, type]() { sendCommand(QJsonObject{{"type", type}}); });
  };
  auto * refresh = new QPushButton(QStringLiteral("Auto map"), mapping); ml->addWidget(refresh);
  connect(refresh, &QPushButton::clicked, this, [this]() {
    QJsonObject command{{"type", "start_mapping"}, {"mode", "refresh"}};
    const auto selected = saved_map_combo_->currentData().toString();
    if (!selected.isEmpty()) {
      if (preview_map_name_ != selected || preview_status_ != QStringLiteral("ready")) { setStatus(QStringLiteral("Preview the selected saved map first.")); return; }
      if (!alignment_pose_valid_ || preview_map_id_.isEmpty()) { setStatus(QStringLiteral("Choose an initial pose on the preview first.")); return; }
      command.insert("name", preview_map_name_); command.insert("map_id", preview_map_id_);
      command.insert("x", alignment_x_); command.insert("y", alignment_y_); command.insert("yaw", alignment_yaw_);
    }
    sendCommand(command);
  });
  auto * advance = new QPushButton(QStringLiteral("Advance auto map"), mapping); ml->addWidget(advance);
  connect(advance, &QPushButton::clicked, this, [this]() { sendCommand(QJsonObject{{"type", "start_mapping"}, {"mode", "advance"}}); });
  add(ml, QStringLiteral("Pause"), "pause_exploration"); add(ml, QStringLiteral("Resume"), "resume_mapping");
  add(ml, QStringLiteral("Stop"), "stop_autonomy"); add(ml, QStringLiteral("Save map"), "save_map");
  auto * remove = new QPushButton(QStringLiteral("Remove map"), mapping); ml->addWidget(remove);
  connect(remove, &QPushButton::clicked, this, [this]() {
    if (QMessageBox::question(this, QStringLiteral("Remove working map"), QStringLiteral("Remove the unsaved working map? Saved maps will remain."), QMessageBox::Yes | QMessageBox::No, QMessageBox::No) == QMessageBox::Yes)
      sendCommand(QJsonObject{{"type", "remove_working_map"}});
  }); layout->addWidget(mapping);
  auto * maps = new QGroupBox(QStringLiteral("Map and Home"), content); auto * map_layout = new QVBoxLayout(maps);
  saved_map_combo_ = new QComboBox(maps); saved_map_combo_->addItem(QStringLiteral("Current working map"), QString()); map_layout->addWidget(saved_map_combo_);
  auto * preview = new QPushButton(QStringLiteral("Preview saved map"), maps); map_layout->addWidget(preview);
  map_preview_label_ = new QLabel(QStringLiteral("Preview a saved map and choose its pose in RViz."), maps); map_preview_label_->setWordWrap(true); map_layout->addWidget(map_preview_label_);
  connect(preview, &QPushButton::clicked, this, [this]() { const auto name = saved_map_combo_->currentData().toString().trimmed(); if (name.isEmpty()) { setStatus(QStringLiteral("Select a saved map.")); return; } alignment_pose_valid_ = false; sendCommand(QJsonObject{{"type", "preview_map"}, {"name", name}}); });
  connect(saved_map_combo_, &QComboBox::currentTextChanged, this, [this](const QString &) { alignment_pose_valid_ = false; });
  add(map_layout, QStringLiteral("Set Home"), "set_home"); add(map_layout, QStringLiteral("Return Home"), "operator_return_home"); add(map_layout, QStringLiteral("Cancel Home"), "cancel_return_home"); layout->addWidget(maps);
  auto * diagnostics = new QGroupBox(QStringLiteral("Diagnostics"), content); auto * dl = new QVBoxLayout(diagnostics);
  auto * toggle = new QPushButton(QStringLiteral("Show diagnostics"), diagnostics); toggle->setCheckable(true); dl->addWidget(toggle);
  diagnostics_label_ = new QLabel(QStringLiteral("Telemetry unavailable."), diagnostics); diagnostics_label_->setWordWrap(true); diagnostics_label_->setVisible(false); dl->addWidget(diagnostics_label_);
  connect(toggle, &QPushButton::toggled, this, [this, toggle](bool visible) { diagnostics_label_->setVisible(visible); toggle->setText(visible ? QStringLiteral("Hide diagnostics") : QStringLiteral("Show diagnostics")); });
  layout->addWidget(diagnostics); layout->addStretch(1);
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
  command_client_ = node_->create_client<vehicle_operator_interfaces::srv::OperatorCommand>(
    "/robot/operator/command");

  const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
  QPointer<OperatorPanel> guard(this);
  extra_buffer_subscriber_ = node_->create_subscription<std_msgs::msg::String>(
    "/robot/drive/extra_buffer_state", rclcpp::QoS(1),
    [guard](const std_msgs::msg::String::ConstSharedPtr message) {
      if (guard) {
        Q_EMIT guard->extraBufferMessage(QString::fromStdString(message->data));
      }
    });
  connect(this, &OperatorPanel::extraBufferMessage, this, &OperatorPanel::updateExtraBuffer,
    Qt::QueuedConnection);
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
  connect(this, &OperatorPanel::mapManagerMessage, this, &OperatorPanel::updateMapManager,
    Qt::QueuedConnection);
  connect(this, &OperatorPanel::alignmentPoseMessage, this, &OperatorPanel::updateAlignmentPose,
    Qt::QueuedConnection);
  connect(this, &OperatorPanel::replyMessage, this, &OperatorPanel::updateReply,
    Qt::QueuedConnection);
  connect(this, &OperatorPanel::navGoalCandidateMessage,
    this, &OperatorPanel::updateNavGoalCandidate, Qt::QueuedConnection);

  renew_timer_ = new QTimer(this);
  renew_timer_->setInterval(400);
  connect(renew_timer_, &QTimer::timeout, this, &OperatorPanel::onRenew);
  renew_timer_->start();
}

void OperatorPanel::sendCommand(QJsonObject command)
{
  if (claim_pending_ && command.value(QStringLiteral("type")).toString() ==
    QStringLiteral("stop_autonomy"))
  {
    pending_claim_command_ = QJsonObject();
    setStatus(QStringLiteral("Pending command canceled."));
    return;
  }
  if (!command_client_ || !command_client_->service_is_ready()) { setStatus(QStringLiteral("Command service unavailable.")); return; }
  if (lease_id_.isEmpty()) {
    if (claim_pending_) { setStatus(QStringLiteral("Another command is awaiting a lease.")); return; }
    if (!claim_client_ || !claim_client_->service_is_ready()) { setStatus(QStringLiteral("Operator service unavailable.")); return; }
    claim_pending_ = true; pending_claim_command_ = command;
    auto request = std::make_shared<vehicle_operator_interfaces::srv::ClaimOperator::Request>(); request->client_id = client_id_.toStdString();
    QPointer<OperatorPanel> guard(this);
    claim_client_->async_send_request(request, [guard](rclcpp::Client<vehicle_operator_interfaces::srv::ClaimOperator>::SharedFuture future) {
      const auto response = future.get(); const auto granted = response->granted;
      const auto lease = QString::fromStdString(response->lease_id); const auto reason = QString::fromStdString(response->reason);
      if (!guard) return;
      QMetaObject::invokeMethod(guard.data(), [guard, granted, lease, reason]() {
        if (!guard) return;
        guard->claim_pending_ = false; const auto pending = guard->pending_claim_command_; guard->pending_claim_command_ = QJsonObject();
        if (!granted || lease.isEmpty()) { guard->setStatus(reason.isEmpty() ? QStringLiteral("Operator lease denied.") : reason); return; }
        guard->lease_id_ = lease;
        if (!pending.isEmpty()) {
          guard->sendCommand(pending);
        }
      }, Qt::QueuedConnection);
    }); return;
  }
  const auto request_id = QStringLiteral("rviz-control-%1-%2").arg(client_id_).arg(++request_counter_);
  command.insert(QStringLiteral("requestId"), request_id); pending_request_id_ = request_id;
  auto request = std::make_shared<vehicle_operator_interfaces::srv::OperatorCommand::Request>();
  request->client_id = client_id_.toStdString(); request->lease_id = lease_id_.toStdString(); request->command_json = QJsonDocument(command).toJson(QJsonDocument::Compact).toStdString();
  QPointer<OperatorPanel> guard(this);
  command_client_->async_send_request(request, [guard, request_id](rclcpp::Client<vehicle_operator_interfaces::srv::OperatorCommand>::SharedFuture future) {
    const auto response = future.get(); const auto accepted = response->accepted; const auto reason = QString::fromStdString(response->reason);
    if (!guard) return;
    QMetaObject::invokeMethod(guard.data(), [guard, request_id, accepted, reason]() { if (guard && !accepted && guard->pending_request_id_ == request_id) guard->setStatus(reason.isEmpty() ? QStringLiteral("Command rejected.") : reason); }, Qt::QueuedConnection);
  });
}
void OperatorPanel::onRenew()
{
  if (lease_id_.isEmpty() || renew_pending_ || !renew_client_ || !renew_client_->service_is_ready()) return;
  renew_pending_ = true; auto request = std::make_shared<vehicle_operator_interfaces::srv::RenewOperator::Request>();
  request->client_id = client_id_.toStdString(); request->lease_id = lease_id_.toStdString(); QPointer<OperatorPanel> guard(this);
  renew_client_->async_send_request(request, [guard](rclcpp::Client<vehicle_operator_interfaces::srv::RenewOperator>::SharedFuture future) {
    const auto response = future.get(); const auto renewed = response->renewed; const auto reason = QString::fromStdString(response->reason);
    if (!guard) return;
    QMetaObject::invokeMethod(guard.data(), [guard, renewed, reason]() { if (!guard) return; guard->renew_pending_ = false; if (!renewed) { guard->lease_id_.clear(); guard->setStatus(reason.isEmpty() ? QStringLiteral("Operator lease lost.") : reason); } }, Qt::QueuedConnection);
  });
}
void OperatorPanel::submitExtraBuffer(bool enabled, int cm)
{
  if (confirmed_extra_buffer_cm_ < 0 || !extra_buffer_timer_->isActive()) {
    return;
  }
  sendCommand(QJsonObject{{"type", "set_extra_buffer"}, {"enabled", enabled}, {"cm", cm}});
}
void OperatorPanel::clearExtraBuffer()
{
  confirmed_extra_buffer_cm_ = -1;
  extra_buffer_label_->setText(QStringLiteral("Extra LiDAR buffer: Unavailable"));
  extra_buffer_toggle_->setText(QStringLiteral("Toggle extra buffer"));
  extra_buffer_toggle_->setEnabled(false);
  extra_buffer_apply_->setEnabled(false);
  extra_buffer_cm_->setEnabled(false);
}
void OperatorPanel::updateExtraBuffer(const QString & json)
{
  const auto state = QJsonDocument::fromJson(json.toUtf8()).object();
  const auto enabled = state.value(QStringLiteral("enabled"));
  const int cm = state.value(QStringLiteral("cm")).toInt(-1);
  if (!enabled.isBool() || cm < 0 || cm > 20) {
    clearExtraBuffer();
    return;
  }
  if (confirmed_extra_buffer_cm_ != cm) {
    extra_buffer_cm_->setValue(cm);
  }
  confirmed_extra_buffer_cm_ = cm;
  extra_buffer_enabled_ = enabled.toBool();
  extra_buffer_label_->setText(QStringLiteral("Extra LiDAR buffer: %1 (%2 cm configured)")
    .arg(extra_buffer_enabled_ ? QStringLiteral("On") : QStringLiteral("Off")).arg(cm));
  extra_buffer_toggle_->setText(
    extra_buffer_enabled_ ? QStringLiteral("Turn extra buffer off") : QStringLiteral("Turn extra buffer on"));
  extra_buffer_toggle_->setEnabled(true);
  extra_buffer_apply_->setEnabled(true);
  extra_buffer_cm_->setEnabled(true);
  extra_buffer_timer_->start();
}
void OperatorPanel::updateState(const QString & json)
{
  const auto state = QJsonDocument::fromJson(json.toUtf8()).object().value(QStringLiteral("payload")).toObject();
  if (state.isEmpty()) return;
  const auto owner = state.value(QStringLiteral("operator")).toObject();
  if (owner.value(QStringLiteral("handoff_pending")).toBool() ||
    (owner.value(QStringLiteral("owner_present")).toBool() &&
    owner.value(QStringLiteral("owner_client_id")).toString() != client_id_)) {
    lease_id_.clear();
  }
  const auto drive = state.value(QStringLiteral("drive_status")).toObject();
  const auto hardware = state.value(QStringLiteral("hardware_status")).toObject().value(QStringLiteral("status")).toObject();
  const auto lidar = state.value(QStringLiteral("lidar_status")).toObject();
  const auto source = state.value(QStringLiteral("control_source")).toObject();
  const auto autonomy = state.value(QStringLiteral("autonomy")).toObject();
  const auto battery_value = hardware.value(QStringLiteral("battery_v"));
  const auto battery = battery_value.isDouble() ? QStringLiteral("%1 V").arg(battery_value.toDouble(), 0, 'f', 2) : QStringLiteral("Unavailable");
  const auto motor = lidar.value(QStringLiteral("motor")).toString();
  const auto lidar_text = !lidar.value(QStringLiteral("available")).toBool() ? QStringLiteral("Unavailable") : motor == QStringLiteral("RUN") ? QStringLiteral("Started") : motor == QStringLiteral("STOP") ? QStringLiteral("Stopped") : QStringLiteral("Unavailable");
  const auto stop = drive.value(QStringLiteral("stop_reason")).toString();
  const auto safety = stop.isEmpty() ? QStringLiteral("Unavailable") : stop == QStringLiteral("none") ? QStringLiteral("None") : stop;
  state_label_->setText(QStringLiteral("Battery %1 · LiDAR %2\nControl source %3 · Stop reason %4\nAutonomy %5 · %6\n%7")
    .arg(battery, lidar_text, source.value(QStringLiteral("actual")).toString(QStringLiteral("Unavailable")), safety,
      autonomy.value(QStringLiteral("state")).toString(QStringLiteral("Unavailable")), autonomy.value(QStringLiteral("kind")).toString(), autonomy.value(QStringLiteral("reason")).toString()));
  offline_preview_label_->setVisible(state.value(QStringLiteral("offline_preview")).toBool());
  diagnostics_label_->setText(QString::fromUtf8(QJsonDocument(state).toJson(QJsonDocument::Indented)));
}
void OperatorPanel::updateMapManager(const QString & json)
{
  const auto state = QJsonDocument::fromJson(json.toUtf8()).object().value(QStringLiteral("payload")).toObject(); if (state.isEmpty()) return;
  const auto previous = saved_map_combo_->currentData().toString(); const auto old_name = preview_map_name_; const auto old_id = preview_map_id_; const auto old_status = preview_status_;
  { const QSignalBlocker blocker(saved_map_combo_); saved_map_combo_->clear(); saved_map_combo_->addItem(QStringLiteral("Current working map"), QString());
    for (const auto value : state.value(QStringLiteral("maps")).toArray()) { const auto name = value.toObject().value(QStringLiteral("name")).toString(); if (!name.isEmpty()) saved_map_combo_->addItem(name, name); }
    const auto index = saved_map_combo_->findData(previous); if (index >= 0) saved_map_combo_->setCurrentIndex(index);
  }
  preview_map_name_ = state.value(QStringLiteral("previewMap")).toString(); preview_map_id_ = state.value(QStringLiteral("previewMapId")).toString(); preview_status_ = state.value(QStringLiteral("previewStatus")).toString();
  if (previous != saved_map_combo_->currentData().toString() || old_name != preview_map_name_ || old_id != preview_map_id_ || old_status != preview_status_ || preview_status_ != QStringLiteral("ready") || preview_map_name_ != saved_map_combo_->currentData().toString()) alignment_pose_valid_ = false;
  map_preview_label_->setText(state.value(QStringLiteral("previewMessage")).toString(QStringLiteral("Preview a saved map and choose its pose in RViz.")));
}
void OperatorPanel::updateAlignmentPose(const QString & json)
{
  const auto pose = QJsonDocument::fromJson(json.toUtf8()).object();
  const auto x = pose.value(QStringLiteral("x")).toDouble(); const auto y = pose.value(QStringLiteral("y")).toDouble();
  const auto qx = pose.value(QStringLiteral("qx")).toDouble(); const auto qy = pose.value(QStringLiteral("qy")).toDouble(); const auto qz = pose.value(QStringLiteral("qz")).toDouble(); const auto qw = pose.value(QStringLiteral("qw")).toDouble();
  const auto norm = std::sqrt(qx*qx + qy*qy + qz*qz + qw*qw);
  alignment_pose_valid_ = pose.value(QStringLiteral("frame_id")).toString() == QStringLiteral("map") && preview_status_ == QStringLiteral("ready") && preview_map_name_ == saved_map_combo_->currentData().toString() && !preview_map_id_.isEmpty() && std::isfinite(x) && std::isfinite(y) && std::isfinite(norm) && norm > 1e-9 && std::abs(qx/norm) < 1e-3 && std::abs(qy/norm) < 1e-3;
  if (!alignment_pose_valid_) return;
  alignment_x_ = x; alignment_y_ = y; alignment_yaw_ = std::atan2(2*(qw/norm)*(qz/norm), 1-2*(qz/norm)*(qz/norm));
  alignment_pose_valid_ = std::isfinite(alignment_yaw_);
  if (alignment_pose_valid_) map_preview_label_->setText(QStringLiteral("Alignment pose: %1, %2 · yaw %3").arg(x).arg(y).arg(alignment_yaw_));
}
void OperatorPanel::updateNavGoalCandidate(const QString & json)
{
  const auto pose = QJsonDocument::fromJson(json.toUtf8()).object();
  const auto x = pose.value(QStringLiteral("x")).toDouble(); const auto y = pose.value(QStringLiteral("y")).toDouble(); const auto z = pose.value(QStringLiteral("qz")).toDouble(); const auto w = pose.value(QStringLiteral("qw")).toDouble(); const auto norm = std::hypot(z,w);
  if (pose.value(QStringLiteral("frame_id")).toString() != QStringLiteral("map") || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(norm) || norm < 1e-9) { setStatus(QStringLiteral("Nav2 Goal pose invalid.")); return; }
  const auto yaw = std::atan2(2*(w/norm)*(z/norm), 1-2*(z/norm)*(z/norm));
  sendCommand(QJsonObject{{"type", "operator_navigate_goal"}, {"x", x}, {"y", y}, {"yaw", yaw}});
}
void OperatorPanel::updateReply(const QString & json)
{
  const auto reply = QJsonDocument::fromJson(json.toUtf8()).object().value(QStringLiteral("payload")).toObject();
  if (reply.value(QStringLiteral("client_id")).toString() != client_id_ || reply.value(QStringLiteral("requestId")).toString() != pending_request_id_) return;
  pending_request_id_.clear(); setStatus(reply.value(QStringLiteral("ok")).toBool() ? QStringLiteral("Command completed.") : reply.value(QStringLiteral("result")).toObject().value(QStringLiteral("error")).toString(QStringLiteral("Command failed.")));
}
void OperatorPanel::setStatus(const QString & text) { status_label_->setText(text); }
}
PLUGINLIB_EXPORT_CLASS(vehicle_rviz_control::OperatorPanel, rviz_common::Panel)
