#pragma once
#include <QJsonObject>
#include <QString>
#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <vehicle_operator_interfaces/srv/claim_operator.hpp>
#include <vehicle_operator_interfaces/srv/renew_operator.hpp>
#include <vehicle_operator_interfaces/srv/operator_command.hpp>
class QLabel; class QComboBox; class QPushButton; class QSpinBox; class QTimer;
namespace vehicle_rviz_control {
class OperatorPanel final : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit OperatorPanel(QWidget * parent = nullptr);
  void onInitialize() override;
private Q_SLOTS:
  void updateState(const QString & json);
  void updateExtraBuffer(const QString & json);
  void updateReply(const QString & json);
  void updateMapManager(const QString & json);
  void updateAlignmentPose(const QString & json);
  void updateNavGoalCandidate(const QString & json);
  void onRenew();
Q_SIGNALS:
  void stateMessage(const QString & json);
  void extraBufferMessage(const QString & json);
  void replyMessage(const QString & json);
  void mapManagerMessage(const QString & json);
  void alignmentPoseMessage(const QString & json);
  void navGoalCandidateMessage(const QString & json);
private:
  void sendCommand(QJsonObject command);
  void setStatus(const QString & text);
  void submitExtraBuffer(bool enabled, int cm);
  void clearExtraBuffer();
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<vehicle_operator_interfaces::srv::ClaimOperator>::SharedPtr claim_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::RenewOperator>::SharedPtr renew_client_;
  rclcpp::Client<vehicle_operator_interfaces::srv::OperatorCommand>::SharedPtr command_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_subscriber_, map_manager_subscriber_, reply_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr alignment_pose_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr nav_goal_candidate_subscriber_;
  QString client_id_, lease_id_, pending_request_id_, preview_map_name_, preview_map_id_, preview_status_;
  QJsonObject pending_claim_command_;
  quint64 request_counter_{0};
  bool claim_pending_{false}, renew_pending_{false}, alignment_pose_valid_{false};
  double alignment_x_{0.0}, alignment_y_{0.0}, alignment_yaw_{0.0};
  QLabel * state_label_{}, * status_label_{}, * diagnostics_label_{}, * map_preview_label_{}, * offline_preview_label_{};
  QComboBox * saved_map_combo_{};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr extra_buffer_subscriber_;
  QLabel * extra_buffer_label_{};
  QPushButton * extra_buffer_toggle_{}, * extra_buffer_apply_{};
  QSpinBox * extra_buffer_cm_{};
  QTimer * extra_buffer_timer_{};
  bool extra_buffer_enabled_{false};
  int confirmed_extra_buffer_cm_{-1};
  QTimer * renew_timer_{};
};
}
