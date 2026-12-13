#include "vehicle_rviz_control/operator_panel.hpp"

#include <QApplication>
#include <QDateTime>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QPushButton>

#include <chrono>
#include <stdexcept>
#include <thread>
#include <vector>

namespace vehicle_rviz_control
{
class OperatorPanelHandoffTest
{
public:
  static void run()
  {
    using Claim = vehicle_operator_interfaces::srv::ClaimOperator;
    using Release = vehicle_operator_interfaces::srv::ReleaseOperator;
    using Command = vehicle_operator_interfaces::srv::OperatorCommand;
    auto node = std::make_shared<rclcpp::Node>("rviz_handoff_test");
    OperatorPanel panel;
    panel.node_ = node;
    panel.claim_client_ = node->create_client<Claim>("claim");
    panel.release_client_ = node->create_client<Release>("release");
    panel.command_client_ = node->create_client<Command>("command");
    std::vector<QJsonObject> commands;
    int claims = 0, releases = 0;
    auto claim = node->create_service<Claim>("claim", [&](Claim::Request::SharedPtr,
        Claim::Response::SharedPtr response) {
        ++claims;
        response->granted = true;
        response->lease_id = "test-lease";
      });
    auto release = node->create_service<Release>("release", [&](Release::Request::SharedPtr request,
        Release::Response::SharedPtr response) {
        require(request->lease_id == "test-lease", "wrong release lease");
        ++releases;
        response->accepted = true;
      });
    auto command = node->create_service<Command>("command", [&](Command::Request::SharedPtr request,
        Command::Response::SharedPtr response) {
        require(request->lease_id == "test-lease", "wrong operator lease");
        commands.push_back(QJsonDocument::fromJson(
            QByteArray::fromStdString(request->command_json)).object());
        response->accepted = true;
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto await = [&](auto condition) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
        while (!condition()) {
          require(std::chrono::steady_clock::now() < deadline, "mock command timed out");
          executor.spin_some();
          QApplication::processEvents();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      };
    QJsonValue blocker(QJsonValue::Undefined);
    bool armed = false, automatic = false, execution_ready = false;
    auto state = [&](const char * source, bool owner, qint64 lag = 0) {
        panel.updateState(envelope(QJsonObject{
            {"mode", "robot"},
            {"stamp", static_cast<double>(QDateTime::currentMSecsSinceEpoch() - lag)},
            {"valid", true},
            {"operator", QJsonObject{{"owner_present", owner},
                {"owner_client_id", owner ? panel.client_id_ : QString()}}},
            {"control_source", QJsonObject{{"actual", source}, {"status", "confirmed"}}},
            {"drive_mode", automatic ? "auto" : "manual"},
            {"drive_status", QJsonObject{{"linked", true}, {"armed", armed},
                {"auto_locked", automatic}}},
            {"health", QJsonObject{{"controller", true}, {"lidar", true}, {"odometry", true},
                {"localization", true}, {"nav2_unready", QJsonArray{}},
                {"start_blocker", blocker}, {"execution_ready", execution_ready}}},
          }));
      };
    auto reply = [&](bool ok) {
        panel.updateReply(envelope(QJsonObject{
            {"client_id", panel.client_id_}, {"requestId", commands.back().value("requestId")},
            {"ok", ok}, {"result", QJsonObject{{"error", "test rejection"}}},
          }));
      };
    await([&]() {return panel.claim_client_->service_is_ready() &&
        panel.release_client_->service_is_ready() && panel.command_client_->service_is_ready();});
    state("ps4", false);
    panel.claim_button_->click();
    await([&]() {return panel.hasLease();});
    require(claims == 1 && commands.empty(), "Take sent before lease confirmation");
    state("ps4", true);
    await([&]() {return commands.size() == 1;});
    require(commands.back().value("type") == "set_control_source" &&
      commands.back().value("source") == "rviz", "Take did not select RViz");
    reply(true);
    require(!panel.canStart(), "Start enabled before RViz confirmation");
    state("rviz", true);
    require(!panel.canStart(), "Missing Supervisor decision allowed Start");
    blocker = QStringLiteral("fresh hardware status");
    state("rviz", true);
    require(!panel.canStart() && panel.state_label_->text().contains("fresh hardware status"),
      "Supervisor blocker not enforced or displayed");
    blocker = QStringLiteral("");
    state("rviz", true, 2000);
    require(!panel.canStart(), "Start enabled on stale state");
    state("rviz", true);
    require(panel.canStart(), "Start readiness not restored after fresh RViz confirmation");
    panel.selected_goal_ = QJsonObject{{"type", "navigate_goal"}, {"x", 1.}, {"y", 0.}, {"yaw", 0.}};
    state("rviz", true);
    panel.start_button_->click();
    await([&]() {return commands.size() == 2;});
    require(commands.back().value("type") == "drive_arm", "Start did not Arm");
    reply(true);
    armed = true;
    state("rviz", true);
    await([&]() {return commands.size() == 3;});
    require(commands.back().value("mode") == "auto", "Start did not request Auto");
    reply(true);
    automatic = true;
    state("rviz", true);
    require(!panel.start_.submitted(), "Goal sent before Supervisor execution confirmation");
    execution_ready = true;
    state("rviz", true);
    await([&]() {return commands.size() == 4;});
    require(commands.back().value("type") == "navigate_goal", "Start never submitted the goal");
    reply(true);
    commands.clear();
    panel.stop_button_->click();
    await([&]() {return commands.size() == 1;});
    require(commands.back().value("type") == "drive_disarm", "STOP did not disarm");
    reply(true);
    armed = automatic = execution_ready = false;
    state("rviz", true);
    panel.release_button_->click();
    await([&]() {return commands.size() == 2;});
    require(commands.back().value("source") == "ps4" && !panel.canStart(),
      "Release did not select PS4 or failed to block Start");
    reply(false);
    require(releases == 0 && panel.hasLease(), "rejected PS4 switch released the lease");
    panel.release_button_->click();
    await([&]() {return commands.size() == 3;});
    reply(true);
    require(releases == 0 && panel.hasLease(), "lease released without PS4 confirmation");
    state("ps4", true);
    await([&]() {return !panel.hasLease();});
    require(releases == 1 && !panel.canStart(), "Release did not leave RViz read-only");
    require(commands.size() == 3, "a handoff sent an extra motion command");
  }

private:
  static QString envelope(const QJsonObject & payload)
  {
    return QString::fromUtf8(QJsonDocument(QJsonObject{{"payload", payload}}).toJson());
  }

  static void require(bool ok, const char * error)
  {
    if (!ok) {
      throw std::runtime_error(error);
    }
  }
};
}  // namespace vehicle_rviz_control

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  if (!qEnvironmentVariableIsSet("ROS_DOMAIN_ID")) {
    qputenv("ROS_DOMAIN_ID", "176");
  }
  qunsetenv("ROS_STATIC_PEERS");
  rclcpp::init(argc, argv);
  try {
    vehicle_rviz_control::OperatorPanelHandoffTest::run();
    rclcpp::shutdown();
  } catch (const std::exception & error) {
    fprintf(stderr, "%s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }
  return 0;
}
