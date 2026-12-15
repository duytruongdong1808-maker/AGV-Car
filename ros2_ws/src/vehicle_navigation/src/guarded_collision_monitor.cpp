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
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "nav2_collision_monitor/collision_monitor_node.hpp"
#include "nav2_collision_monitor/scan.hpp"
#include "vehicle_operator_interfaces/msg/collision_sample.hpp"
#include "vehicle_operator_interfaces/msg/goal_epoch.hpp"
#include "vehicle_operator_interfaces/msg/guarded_velocity.hpp"

namespace
{
using Monitor = nav2_collision_monitor::CollisionMonitor;
using Sample = vehicle_operator_interfaces::msg::CollisionSample;
using GoalEpoch = vehicle_operator_interfaces::msg::GoalEpoch;
using Command = vehicle_operator_interfaces::msg::GuardedVelocity;
using Velocity = nav2_collision_monitor::Velocity;
using Result = nav2_util::CallbackReturn;
using LifecycleState = rclcpp_lifecycle::State;
using namespace std::chrono_literals;
constexpr int64_t kCommandTimeoutNs = 150000000;

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The drive bridge timestamps odometry before receipt. Waiting for a transform
// at now() on every command serializes the monitor behind the next STATE packet.
class OdomAlignedScan final : public nav2_collision_monitor::Scan
{
public:
  using Scan::Scan;

  bool getData(
    const rclcpp::Time & now, std::vector<nav2_collision_monitor::Point> & points) override
  {
    if (!data_ || !sourceValid(data_->header.stamp, now)) {
      return false;
    }
    try {
      const auto pose = tf_buffer_->lookupTransform(
        global_frame_id_, base_frame_id_, tf2::TimePointZero);
      const rclcpp::Time stamp(pose.header.stamp, now.get_clock_type());
      const auto age = (now - stamp).nanoseconds();
      // Never use a pose older than the command watchdog. Keep Nav2's
      // scan-time to base-time motion correction through odom.
      if (age < 0 || age >= kCommandTimeoutNs || stamp.nanoseconds() == 0) {
        return false;
      }
      return Scan::getData(stamp, points);
    } catch (const tf2::TransformException &) {
      return false;
    }
  }
};

class GuardedMonitor final : public Monitor
{
  Result on_configure(const LifecycleState & state) override
  {
    if (Monitor::on_configure(state) != Result::SUCCESS) {
      return Result::FAILURE;
    }
    if (get_parameter("base_shift_correction").as_bool()) {
      for (auto & source : sources_) {
        if (std::dynamic_pointer_cast<nav2_collision_monitor::Scan>(source)) {
          auto scan = std::make_shared<OdomAlignedScan>(
            shared_from_this(), source->getSourceName(), tf_buffer_,
            get_parameter("base_frame_id").as_string(), get_parameter("odom_frame_id").as_string(),
            tf2::Duration::zero(), source->getSourceTimeout(), true);
          scan->configure();
          source = scan;
        }
      }
    }
    // The native polygon/source evaluation and mux output stay in process().
    // Eliminate the unlabelled input and runtime disable service on this lane.
    cmd_vel_in_sub_.reset();
    toggle_cm_service_.reset();
    samples_ = create_publisher<Sample>("/robot/navigation/collision_sample", 1);
    verified_commands_ = create_publisher<Command>(
      "/robot/nav2/cmd_vel_navigation_verified", 1);
    goal_epochs_ = create_subscription<GoalEpoch>(
      "/robot/nav2/goal_epoch", rclcpp::QoS(1).transient_local(),
      [this](GoalEpoch::ConstSharedPtr epoch, const rclcpp::MessageInfo & info) {
        const auto & metadata = info.get_rmw_message_info();
        const auto gid = std::vector<uint8_t>(
          metadata.publisher_gid.data,
          metadata.publisher_gid.data + RMW_GID_STORAGE_SIZE);
        unsigned int supervisors = 0;
        bool supervisor_match = false;
        for (const auto & endpoint : get_publishers_info_by_topic("/robot/nav2/goal_epoch")) {
          const auto & endpoint_gid = endpoint.endpoint_gid();
          const bool match = std::memcmp(
            endpoint_gid.data(), metadata.publisher_gid.data, RMW_GID_STORAGE_SIZE) == 0;
          if (endpoint.node_name() == "nav_supervisor") {
            ++supervisors;
            supervisor_match = supervisor_match || match;
          }
        }
        if (supervisors != 1 || !supervisor_match) {
          goal_epoch_seen_ = false;
          goal_active_ = false;
          evaluate(Velocity{});
          return;
        }
        const bool writer_changed = goal_epoch_writer_.empty() || gid != goal_epoch_writer_;
        if (writer_changed) {
          goal_epoch_seen_ = false;
          goal_active_ = false;
          if (epoch->active) {
            evaluate(Velocity{});
            return;
          }
        } else if (goal_epoch_seen_ && epoch->generation < goal_generation_) {
          return;
        } else if (goal_epoch_seen_ && epoch->generation == goal_generation_ &&
          (epoch->goal_id != goal_id_ || epoch->active != goal_active_))
        {
          goal_epoch_seen_ = false;
          goal_active_ = false;
          evaluate(Velocity{});
          return;
        }
        if (epoch->active && epoch->goal_id.empty()) {
          goal_epoch_seen_ = false;
          goal_active_ = false;
          evaluate(Velocity{});
          return;
        }
        goal_epoch_writer_ = gid;
        goal_epoch_seen_ = true;
        goal_id_ = epoch->goal_id;
        goal_generation_ = epoch->generation;
        goal_active_ = epoch->active;
        if (!goal_active_) {
          evaluate(Velocity{});
        }
      });
    commands_ = create_subscription<Command>(
      get_parameter("cmd_vel_in_topic").as_string(), 1,
      [this](Command::ConstSharedPtr cmd, const rclcpp::MessageInfo & info) {
        if (!process_active_) {
          return;
        }
        const auto & metadata = info.get_rmw_message_info();
        unsigned int supervisors = 0;
        bool supervisor_match = false;
        for (const auto & endpoint : get_publishers_info_by_topic(commands_->get_topic_name())) {
          const auto & gid = endpoint.endpoint_gid();
          const bool match = std::memcmp(
            gid.data(), metadata.publisher_gid.data, RMW_GID_STORAGE_SIZE) == 0;
          if (endpoint.node_name() == "nav_supervisor") {
            ++supervisors;
            supervisor_match = supervisor_match || match;
          }
        }
        const auto & v = cmd->velocity;
        const bool nonzero = v.linear.x != 0.0 || v.linear.y != 0.0 || v.linear.z != 0.0 ||
          v.angular.x != 0.0 || v.angular.y != 0.0 || v.angular.z != 0.0;
        if (supervisors != 1 || !supervisor_match || !goal_epoch_seen_ ||
          cmd->goal_id != goal_id_ || cmd->goal_generation != goal_generation_ ||
          (nonzero && !goal_active_))
        {
          evaluate(Velocity{});
          return;
        }
        const auto t = steady_ns();
        expire_command(t);
        const auto & proof = cmd->sample;
        const bool admitted = last_.clear && proof.clear &&
        proof.instance == last_.instance && proof.stop_epoch == last_.stop_epoch &&
        proof.sequence > 0 && proof.sequence <= last_.sequence &&
        proof.steady_ns <= t && t - proof.steady_ns <= 250000000 &&
        std::isfinite(v.linear.x) && std::isfinite(v.linear.y) && std::isfinite(v.angular.z);
        if (admitted && goal_active_) {
          last_command_ns_ = t;
        }
        evaluate(admitted && goal_active_ ? Velocity{v.linear.x, v.linear.y, v.angular.z}
          : Velocity{});
      });
    timer_ = create_wall_timer(50ms, [this]() {
          if (process_active_) {
            if (!expire_command(steady_ns())) {
              if (!last_command_ns_) {
                evaluate(Velocity{});
              }
            }
          }
      });
    return Result::SUCCESS;
  }

  Result on_activate(const LifecycleState & state) override
  {
    last_ = Sample{};
    last_command_ns_ = 0;
    std::ifstream uuid("/proc/sys/kernel/random/uuid");
    if (!(uuid >> last_.instance)) {
      return Result::FAILURE;
    }
    samples_->on_activate();
    verified_commands_->on_activate();
    return Monitor::on_activate(state);
  }

  Result on_deactivate(const LifecycleState & state) override
  {
    evaluate(Velocity{});
    verified_commands_->on_deactivate();
    samples_->on_deactivate();
    return Monitor::on_deactivate(state);
  }

  Result on_cleanup(const LifecycleState & state) override
  {
    timer_.reset();
    commands_.reset();
    goal_epochs_.reset();
    samples_.reset();
    verified_commands_.reset();
    return Monitor::on_cleanup(state);
  }

  void evaluate(Velocity v)
  {
    if (!process_active_) {
      return;
    }
    const auto t = steady_ns();
    if (last_.sequence && t - last_.steady_ns > 250000000) {
      ++last_.stop_epoch;
      v = Velocity{};
    }
    std_msgs::msg::Header header;
    header.stamp = now();
    process(v, header);
    const bool clear = enabled_ && robot_action_prev_.action_type != nav2_collision_monitor::STOP;
    if (last_.clear && !clear) {
      ++last_.stop_epoch;
    }
    last_.clear = clear;
    last_.steady_ns = t;
    ++last_.sequence;
    samples_->publish(last_);
    if (goal_epoch_seen_) {
      Command verified;
      verified.sample = last_;
      verified.goal_id = goal_id_;
      verified.goal_generation = goal_generation_;
      verified.velocity.linear.x = robot_action_prev_.req_vel.x;
      verified.velocity.linear.y = robot_action_prev_.req_vel.y;
      verified.velocity.angular.z = robot_action_prev_.req_vel.tw;
      verified_commands_->publish(verified);
    }
  }

  bool expire_command(int64_t t)
  {
    if (!last_command_ns_ || t - last_command_ns_ < kCommandTimeoutNs) {
      return false;
    }
    last_command_ns_ = 0;
    ++last_.stop_epoch;
    evaluate(Velocity{});
    return true;
  }

  int64_t last_command_ns_{0};
  Sample last_;
  rclcpp_lifecycle::LifecyclePublisher<Sample>::SharedPtr samples_;
  rclcpp_lifecycle::LifecyclePublisher<Command>::SharedPtr verified_commands_;
  rclcpp::Subscription<GoalEpoch>::SharedPtr goal_epochs_;
  rclcpp::Subscription<Command>::SharedPtr commands_;
  std::vector<uint8_t> goal_epoch_writer_;
  std::string goal_id_;
  uint64_t goal_generation_{0};
  bool goal_epoch_seen_{false};
  bool goal_active_{false};
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto monitor = std::make_shared<GuardedMonitor>();
  rclcpp::spin(monitor->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
