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
#include <QGridLayout>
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
#include <QSlider>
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
  auto * source_row = new QHBoxLayout();
  control_source_combo_ = new QComboBox(drive);
  control_source_combo_->addItem(QStringLiteral("RViz"), QStringLiteral("rviz"));
  control_source_combo_->addItem(QStringLiteral("PS4"), QStringLiteral("ps4"));
  control_source_status_label_ = new QLabel(
    QStringLiteral("Selected: Unavailable · Actual: Unavailable"), drive);
  ps4_status_label_ = new QLabel(QStringLiteral("PS4: Unavailable"), drive);
  manual_clearance_spin_ = makeNumber(drive, 0.40, 0.60);
  manual_clearance_spin_->setDecimals(2);
  manual_clearance_spin_->setSingleStep(0.05);
  manual_clearance_spin_->setSuffix(QStringLiteral(" m"));
  manual_clearance_status_label_ = new QLabel(
    QStringLiteral("Onboard baseline guard active · RViz Manual supplement 0.40 m."), drive);
  manual_clearance_status_label_->setWordWrap(true);
  source_row->addWidget(control_source_combo_);
  source_row->addWidget(control_source_status_label_, 1);
  drive_layout->addLayout(source_row);
  drive_layout->addWidget(ps4_status_label_);
  auto * clearance_form = new QFormLayout();
  clearance_form->addRow(QStringLiteral("RViz Manual minimum clearance"), manual_clearance_spin_);
  drive_layout->addLayout(clearance_form);
  drive_layout->addWidget(manual_clearance_status_label_);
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
  auto * direction_grid = new QGridLayout();
  auto * move_nw = makeButton(QStringLiteral("↖"), drive);
  auto * move_n = makeButton(QStringLiteral("↑"), drive);
  auto * move_ne = makeButton(QStringLiteral("↗"), drive);
  auto * move_w = makeButton(QStringLiteral("←"), drive);
  auto * move_e = makeButton(QStringLiteral("→"), drive);
  auto * move_sw = makeButton(QStringLiteral("↙"), drive);
  auto * move_s = makeButton(QStringLiteral("↓"), drive);
  auto * move_se = makeButton(QStringLiteral("↘"), drive);
  direction_grid->addWidget(move_nw, 0, 0);
  direction_grid->addWidget(move_n, 0, 1);
  direction_grid->addWidget(move_ne, 0, 2);
  direction_grid->addWidget(move_w, 1, 0);
  direction_grid->addWidget(move_e, 1, 2);
  direction_grid->addWidget(move_sw, 2, 0);
  direction_grid->addWidget(move_s, 2, 1);
  direction_grid->addWidget(move_se, 2, 2);
  drive_layout->addLayout(direction_grid);
  auto * rotation_row = new QHBoxLayout();
  rotate_left_button_ = makeButton(QStringLiteral("Rotate left"), drive);
  rotate_right_button_ = makeButton(QStringLiteral("Rotate right"), drive);
  rotation_row->addWidget(rotate_left_button_);
  rotation_row->addWidget(rotate_right_button_);
  drive_layout->addLayout(rotation_row);
  auto * speed_row = new QHBoxLayout();
  speed_label_ = new QLabel(QStringLiteral("Speed 50%"), drive);
  speed_slider_ = new QSlider(Qt::Horizontal, drive);
  speed_slider_->setRange(10, 100);
  speed_slider_->setValue(50);
  speed_row->addWidget(speed_label_);
  speed_row->addWidget(speed_slider_, 1);
  drive_layout->addLayout(speed_row);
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

  diagnostics_toggle_ = makeButton(QStringLiteral("Show diagnostics"), content);
  diagnostics_toggle_->setCheckable(true);
  diagnostics_label_ = new QLabel(QStringLiteral("Telemetry unavailable."), content);
  diagnostics_label_->setWordWrap(true);
  diagnostics_label_->setVisible(false);
  layout->addWidget(diagnostics_toggle_);
  layout->addWidget(diagnostics_label_);

  layout->addStretch(1);

  connect(claim_button_, &QPushButton::clicked, this, &OperatorPanel::onClaim);
  connect(release_button_, &QPushButton::clicked, this, &OperatorPanel::onRelease);
  connect(diagnostics_toggle_, &QPushButton::toggled, this, [this](bool visible) {
    diagnostics_label_->setVisible(visible);
    diagnostics_toggle_->setText(visible
      ? QStringLiteral("Hide diagnostics") : QStringLiteral("Show diagnostics"));
  });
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
  connect(control_source_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, [this](int index) {
      if (index < 0 || current_control_source_ == QStringLiteral("unavailable") ||
        source_switch_status_ == QStringLiteral("pending"))
      {
        return;
      }
      const auto source = control_source_combo_->itemData(index).toString();
      if (source.isEmpty() || source == current_control_source_) {
        return;
      }
      sendCommand(QJsonObject{{"type", "set_control_source"}, {"source", source}});
    });
  connect(manual_clearance_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
    this, [this](double clearance_m) {
      if (read_only_ || current_mode_ != QStringLiteral("robot") ||
        current_drive_mode_ != QStringLiteral("manual") ||
        current_control_source_ != QStringLiteral("rviz") || !current_armed_ ||
        !manual_clearance_ready_)
      {
        return;
      }
      sendCommand(QJsonObject{
        {"type", "set_manual_clearance"}, {"clearance_m", clearance_m}});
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
  const auto bind_hold = [this](QPushButton * button, double forward,
      double strafe, double yaw) {
      button->setProperty("rviz_motion", true);
      button->setProperty("requires_arm", true);
      connect(button, &QPushButton::pressed, this, [this, forward, strafe, yaw]() {
        if (read_only_ || current_control_source_ != QStringLiteral("rviz") ||
          current_drive_mode_ != QStringLiteral("manual") ||
          ((current_mode_ == QStringLiteral("robot") ||
            current_mode_ == QStringLiteral("offline_preview")) && !current_armed_))
        {
          return;
        }
        held_keys_.clear();
        button_motion_active_ = true;
        button_forward_ = forward;
        button_strafe_ = strafe;
        button_yaw_ = yaw;
        sendHeartbeat();
      });
      connect(button, &QPushButton::released, this, [this]() {
        if (button_motion_active_) {
          button_motion_active_ = false;
          button_forward_ = button_strafe_ = button_yaw_ = 0.0;
          sendHeartbeat();
        }
      });
    };
  bind_hold(move_nw, 1.0, 1.0, 0.0);
  bind_hold(move_n, 1.0, 0.0, 0.0);
  bind_hold(move_ne, 1.0, -1.0, 0.0);
  bind_hold(move_w, 0.0, 1.0, 0.0);
  bind_hold(move_e, 0.0, -1.0, 0.0);
  bind_hold(move_sw, -1.0, 1.0, 0.0);
  bind_hold(move_s, -1.0, 0.0, 0.0);
  bind_hold(move_se, -1.0, -1.0, 0.0);
  bind_hold(rotate_left_button_, 0.0, 0.0, 1.0);
  bind_hold(rotate_right_button_, 0.0, 0.0, -1.0);
  connect(speed_slider_, &QSlider::valueChanged, this, [this](int value) {
    speed_label_->setText(QStringLiteral("Speed %1%").arg(value));
    if (button_motion_active_ || !held_keys_.isEmpty()) {
      sendHeartbeat();
    }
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
  control_source_combo_->setEnabled(false);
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
  if (!hasLease() || current_drive_mode_ != QStringLiteral("manual") ||
    current_control_source_ != QStringLiteral("rviz") ||
    source_switch_status_ == QStringLiteral("pending") ||
    ((current_mode_ == QStringLiteral("robot") ||
      current_mode_ == QStringLiteral("offline_preview")) && !current_armed_))
  {
    return;
  }
  const auto forward = button_motion_active_ ? button_forward_ : static_cast<double>(
    held_keys_.contains(Qt::Key_W)) - static_cast<double>(held_keys_.contains(Qt::Key_S));
  const auto strafe = button_motion_active_ ? button_strafe_ : static_cast<double>(
    held_keys_.contains(Qt::Key_A)) - static_cast<double>(held_keys_.contains(Qt::Key_D));
  const auto yaw = button_motion_active_ ? button_yaw_ : static_cast<double>(
    held_keys_.contains(Qt::Key_Q)) - static_cast<double>(held_keys_.contains(Qt::Key_E));
  const auto speed = static_cast<double>(speed_slider_->value()) / 100.0;
  const auto scale = speed * kMaxTranslationMps /
    std::max(1.0, std::hypot(forward, strafe));
  sendCommand(QJsonObject{
    {"type", "teleop_heartbeat"}, {"vx", forward * scale},
    {"vy", strafe * scale}, {"wz", yaw * speed * kMaxYawRadps},
    {"deadman", button_motion_active_ || !held_keys_.isEmpty()}});
}

void OperatorPanel::clearKeys()
{
  if (held_keys_.isEmpty() && !button_motion_active_) {
    return;
  }
  held_keys_.clear();
  button_motion_active_ = false;
  button_forward_ = button_strafe_ = button_yaw_ = 0.0;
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
      button_motion_active_ = false;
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
  if (current_control_source_ != QStringLiteral("rviz") ||
    source_switch_status_ == QStringLiteral("pending") ||
    ((current_mode_ == QStringLiteral("robot") ||
      current_mode_ == QStringLiteral("offline_preview")) && !current_armed_))
  {
    clearKeys();
  } else if (button_motion_active_ || !held_keys_.isEmpty()) {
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
  const auto control_source = state.value(QStringLiteral("control_source")).toObject();
  const auto manual_clearance = state.value(QStringLiteral("manual_clearance")).toObject();
  const auto selected_clearance = manual_clearance.value(QStringLiteral("selected_m"));
  const auto baseline_clearance = manual_clearance.value(QStringLiteral("baseline_m"));
  const auto supplemental_active = manual_clearance.value(
    QStringLiteral("supplemental_active")).toBool();
  manual_clearance_ready_ = manual_clearance.value(QStringLiteral("ready")).toBool();
  const auto clearance_reason = manual_clearance.value(QStringLiteral("reason")).toString(
    QStringLiteral("clearance status unavailable"));
  if (selected_clearance.isDouble()) {
    const QSignalBlocker blocker(manual_clearance_spin_);
    manual_clearance_spin_->setValue(selected_clearance.toDouble());
  }
  const auto selected_clearance_text = selected_clearance.isDouble()
    ? QStringLiteral("%1 m").arg(selected_clearance.toDouble(), 0, 'f', 2)
    : QStringLiteral("Unavailable");
  const auto baseline_clearance_text = baseline_clearance.isDouble()
    ? QStringLiteral("%1 m").arg(baseline_clearance.toDouble(), 0, 'f', 2)
    : QStringLiteral("0.40 m");
  manual_clearance_status_label_->setText(QStringLiteral(
    "Onboard guard baseline %1 · RViz supplement %2 (%3) · scan/TF %4 · %5")
    .arg(baseline_clearance_text, selected_clearance_text,
      supplemental_active ? QStringLiteral("active") : QStringLiteral("baseline only"),
      manual_clearance_ready_ ? QStringLiteral("fresh") : QStringLiteral("unavailable"),
      clearance_reason));
  const auto selected_source = control_source.value(QStringLiteral("selected")).toString(
    QStringLiteral("unavailable"));
  current_control_source_ = control_source.value(QStringLiteral("actual")).toString(
    QStringLiteral("unavailable"));
  source_switch_status_ = control_source.value(QStringLiteral("status")).toString(
    QStringLiteral("unavailable"));
  const auto source_reason = control_source.value(QStringLiteral("reason")).toString();
  if (current_control_source_ != QStringLiteral("rviz") ||
    source_switch_status_ == QStringLiteral("pending"))
  {
    clearKeys();
  }
  const auto selected_label = selected_source == QStringLiteral("rviz")
    ? QStringLiteral("RViz") : selected_source == QStringLiteral("ps4")
    ? QStringLiteral("PS4") : QStringLiteral("Unavailable");
  const auto actual_label = current_control_source_ == QStringLiteral("rviz")
    ? QStringLiteral("RViz") : current_control_source_ == QStringLiteral("ps4")
    ? QStringLiteral("PS4") : QStringLiteral("Unavailable");
  control_source_status_label_->setText(QStringLiteral("Selected: %1 · Actual: %2 · %3%4")
    .arg(selected_label, actual_label, source_switch_status_,
      source_reason.isEmpty() ? QString() : QStringLiteral(" · %1").arg(source_reason)));
  const auto receiver = control_source.value(QStringLiteral("ps4_receiver_available"));
  const auto connected = control_source.value(QStringLiteral("ps4_connected"));
  const auto active = control_source.value(QStringLiteral("ps4_active"));
  current_ps4_status_known_ = receiver.isBool() && connected.isBool() && active.isBool();
  const auto availability_label = receiver.isBool()
    ? (receiver.toBool() ? QStringLiteral("Available") : QStringLiteral("Unavailable"))
    : QStringLiteral("Unavailable");
  const auto connection_label = connected.isBool()
    ? (connected.toBool() ? QStringLiteral("Connected") : QStringLiteral("Disconnected"))
    : QStringLiteral("Unavailable");
  const auto activity_label = active.isBool()
    ? (active.toBool() ? QStringLiteral("Active") : QStringLiteral("Standby"))
    : QStringLiteral("Unavailable");
  ps4_status_label_->setText(QStringLiteral("PS4 receiver %1 · %2 · %3")
    .arg(availability_label, connection_label, activity_label));
  {
    const QSignalBlocker blocker(control_source_combo_);
    const auto index = control_source_combo_->findData(selected_source);
    if (index >= 0) {
      control_source_combo_->setCurrentIndex(index);
    }
  }
  if (current_drive_mode_ != QStringLiteral("manual")) {
    clearKeys();
  }
  const auto navigation = state.value(QStringLiteral("navigation")).toObject();
  const auto mission = state.value(QStringLiteral("mission")).toObject();
  const auto exploration = state.value(QStringLiteral("exploration")).toObject();
  const auto health = state.value(QStringLiteral("health")).toObject();
  const auto drive_status = state.value(QStringLiteral("drive_status")).toObject();
  current_armed_ = drive_status.value(QStringLiteral("armed")).isBool()
    ? drive_status.value(QStringLiteral("armed")).toBool()
    : state.value(QStringLiteral("armed")).toBool();
  if ((current_mode_ == QStringLiteral("robot") ||
    current_mode_ == QStringLiteral("offline_preview")) && !current_armed_)
  {
    clearKeys();
  }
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
  const auto velocity = state.value(QStringLiteral("velocity")).toObject();
  const auto rtt_value = drive_status.value(QStringLiteral("rtt_ms_p95"));
  const auto loss_value = drive_status.value(QStringLiteral("loss"));
  const auto rtt = rtt_value.isDouble()
    ? QStringLiteral("%1 ms").arg(rtt_value.toDouble(), 0, 'f', 1)
    : QStringLiteral("Unavailable");
  const auto loss = loss_value.isDouble()
    ? QStringLiteral("%1%").arg(loss_value.toDouble() * 100.0, 0, 'f', 1)
    : QStringLiteral("Unavailable");
  const auto odometry = velocity.isEmpty()
    ? QStringLiteral("Unavailable")
    : QStringLiteral("vx %1, vy %2, wz %3")
      .arg(velocity.value(QStringLiteral("vx")).toDouble(), 0, 'f', 3)
      .arg(velocity.value(QStringLiteral("vy")).toDouble(), 0, 'f', 3)
      .arg(velocity.value(QStringLiteral("wz")).toDouble(), 0, 'f', 3);
  const auto scan_rate = lidar_status.value(QStringLiteral("scan_hz"));
  const auto scan_frequency = scan_rate.isDouble()
    ? QStringLiteral("%1 Hz").arg(scan_rate.toDouble(), 0, 'f', 1)
    : QStringLiteral("Unavailable");
  const auto command_result = status_label_->text().isEmpty()
    ? QStringLiteral("Unavailable") : status_label_->text();
  const auto hardware_text = hardware_status.isEmpty()
    ? QStringLiteral("Unavailable")
    : QString::fromUtf8(QJsonDocument(hardware_status).toJson(QJsonDocument::Compact));
  diagnostics_label_->setText(QStringLiteral(
    "Wi-Fi link: %1 · RTT p95 %2 · loss %3\nLiDAR scan frequency: %4 · odometry: %5\n"
    "ROS readiness: %6 · firmware stop reason: %7\nLatest command result: %8\n"
    "Hardware telemetry: %9")
    .arg(connection, rtt, loss, scan_frequency, odometry, ros, safety,
      command_result, hardware_text));
  const auto robot = current_mode_ == QStringLiteral("robot");
  manual_clearance_spin_->setVisible(robot);
  manual_clearance_status_label_->setVisible(robot);
  arm_button_->setVisible(robot || offline_preview);
  disarm_button_->setVisible(robot || offline_preview);
  lidar_start_button_->setVisible(robot || offline_preview);
  lidar_stop_button_->setVisible(robot || offline_preview);
  set_home_button_->setVisible(robot);
  return_home_button_->setVisible(robot);
  cancel_home_button_->setVisible(robot);
  setReadOnly(!hasLease());
  refreshMapControls();
  refreshSourceControls();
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
  refreshSourceControls();
}

void OperatorPanel::updateAlignmentPose(const QString & json)
{
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    alignment_pose_valid_ = false;
    refreshMapControls();
    refreshSourceControls();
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
    refreshSourceControls();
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
  refreshSourceControls();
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
    setStatus(QStringLiteral("Select RViz as the confirmed motion source before navigation."));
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
  for (auto * button : findChildren<QPushButton *>()) {
    if (button != claim_button_ && button != release_button_ &&
      button != diagnostics_toggle_)
    {
      button->setEnabled(!read_only);
    }
  }
  refreshMapControls();
  refreshSourceControls();
}

void OperatorPanel::refreshSourceControls()
{
  const auto source_is_rviz = current_control_source_ == QStringLiteral("rviz") &&
    source_switch_status_ != QStringLiteral("pending");
  const auto motion_enabled = !read_only_ && source_is_rviz &&
    current_drive_mode_ == QStringLiteral("manual") &&
    ((current_mode_ != QStringLiteral("robot") &&
      current_mode_ != QStringLiteral("offline_preview")) || current_armed_);
  control_source_combo_->setEnabled(!read_only_ &&
    current_control_source_ != QStringLiteral("unavailable") &&
    source_switch_status_ != QStringLiteral("pending") && current_ps4_status_known_);
  manual_button_->setEnabled(!read_only_ && source_is_rviz);
  auto_button_->setEnabled(!read_only_ && source_is_rviz);
  arm_button_->setEnabled(!read_only_ && source_is_rviz);
  disarm_button_->setEnabled(!read_only_);
  speed_slider_->setEnabled(!read_only_ && source_is_rviz);
  navigate_button_->setEnabled(!read_only_ && source_is_rviz);
  explore_start_button_->setEnabled(!read_only_ && source_is_rviz);
  return_home_button_->setEnabled(!read_only_ && source_is_rviz);
  set_home_button_->setEnabled(!read_only_ && source_is_rviz);
  set_initial_pose_button_->setEnabled(!read_only_ && source_is_rviz);
  switch_map_mode_button_->setEnabled(
    !read_only_ && source_is_rviz && runtime_mode_enabled_ &&
    (runtime_mode_status_ == QStringLiteral("ready") ||
    runtime_mode_status_ == QStringLiteral("fault") ||
    runtime_mode_requires_mapping_restart_));
  save_map_button_->setEnabled(!read_only_ && source_is_rviz &&
    map_manager_mode_ == QStringLiteral("mapping"));
  load_map_button_->setEnabled(!read_only_ && source_is_rviz && map_can_load_);
  extend_map_button_->setEnabled(!read_only_ && source_is_rviz && map_can_extend_);
  preview_map_button_->setEnabled(!read_only_ && source_is_rviz && map_can_preview_);
  for (auto * button : findChildren<QPushButton *>()) {
    if (button->property("rviz_motion").toBool()) {
      button->setEnabled(button->property("requires_arm").toBool()
        ? motion_enabled : !read_only_ && source_is_rviz);
    }
  }
  speed_slider_->setEnabled(motion_enabled);
  manual_clearance_spin_->setEnabled(
    !read_only_ && current_mode_ == QStringLiteral("robot") &&
    current_drive_mode_ == QStringLiteral("manual") && source_is_rviz &&
    current_armed_ && manual_clearance_ready_);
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
