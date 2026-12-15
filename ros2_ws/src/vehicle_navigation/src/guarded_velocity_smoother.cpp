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
#include <memory>
#include <string>
#include <vector>

#include "nav2_velocity_smoother/velocity_smoother.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vehicle_operator_interfaces/msg/goal_epoch.hpp"
#include "vehicle_operator_interfaces/msg/guarded_velocity.hpp"

namespace
{
using Twist = geometry_msgs::msg::Twist;
using Result = nav2_util::CallbackReturn;

class GuardedVelocitySmoother final : public nav2_velocity_smoother::VelocitySmoother
{
  Result on_configure(const rclcpp_lifecycle::State & state) override
  {
    if (VelocitySmoother::on_configure(state) != Result::SUCCESS) {
      return Result::FAILURE;
    }
    cmd_sub_.reset();
    goal_epochs_ = create_subscription<vehicle_operator_interfaces::msg::GoalEpoch>(
      "/robot/nav2/goal_epoch", rclcpp::QoS(1).transient_local(),
      [this](vehicle_operator_interfaces::msg::GoalEpoch::ConstSharedPtr epoch,
      const rclcpp::MessageInfo & info) {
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
          return;
        }
        if (goal_epoch_writer_.empty() || gid != goal_epoch_writer_) {
          goal_epoch_seen_ = false;
          goal_active_ = false;
          if (epoch->active) {
            return;
          }
        } else if (goal_epoch_seen_ && epoch->generation < goal_generation_) {
          return;
        } else if (goal_epoch_seen_ && epoch->generation == goal_generation_ &&
          (epoch->goal_id != goal_id_ || epoch->active != goal_active_))
        {
          goal_epoch_seen_ = false;
          goal_active_ = false;
          return;
        }
        const bool new_generation = !goal_epoch_seen_ || epoch->generation != goal_generation_;
        if (epoch->active && epoch->goal_id.empty()) {
          goal_epoch_seen_ = false;
          goal_active_ = false;
          return;
        }
        goal_epoch_writer_ = gid;
        goal_epoch_seen_ = true;
        goal_id_ = epoch->goal_id;
        goal_generation_ = epoch->generation;
        goal_active_ = epoch->active;
        if (new_generation && goal_active_) {
          active_goal_source_ns_ = metadata.source_timestamp;
        }
        if (!goal_active_) {
          auto stop = std::make_shared<Twist>();
          inputCommandCallback(stop);
        }
      });
    commands_ = create_subscription<vehicle_operator_interfaces::msg::GuardedVelocity>(
      "cmd_vel", rclcpp::QoS(1),
      [this](vehicle_operator_interfaces::msg::GuardedVelocity::SharedPtr command,
      const rclcpp::MessageInfo & info) {
        const auto & metadata = info.get_rmw_message_info();
        const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
        if (metadata.source_timestamp <= 0 || metadata.source_timestamp > now ||
        now - metadata.source_timestamp > 1000000000)
        {
          return;
        }
        const auto & velocity = command->velocity;
        if (!std::isfinite(velocity.linear.x) || !std::isfinite(velocity.linear.y) ||
        !std::isfinite(velocity.linear.z) || !std::isfinite(velocity.angular.x) ||
        !std::isfinite(velocity.angular.y) || !std::isfinite(velocity.angular.z))
        {
          return;
        }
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
        if (supervisors == 1 && supervisor_match && goal_epoch_seen_ && goal_active_ &&
        command->goal_id == goal_id_ && command->goal_generation == goal_generation_ &&
        metadata.source_timestamp > active_goal_source_ns_ &&
        metadata.source_timestamp > last_supervisor_ns_)
        {
          last_supervisor_ns_ = metadata.source_timestamp;
          inputCommandCallback(std::make_shared<Twist>(velocity));
        }
      });
    return Result::SUCCESS;
  }

  Result on_cleanup(const rclcpp_lifecycle::State & state) override
  {
    commands_.reset();
    goal_epochs_.reset();
    return VelocitySmoother::on_cleanup(state);
  }

  rclcpp::Subscription<vehicle_operator_interfaces::msg::GuardedVelocity>::SharedPtr commands_;
  rclcpp::Subscription<vehicle_operator_interfaces::msg::GoalEpoch>::SharedPtr goal_epochs_;
  int64_t last_supervisor_ns_{0};
  int64_t active_goal_source_ns_{0};
  uint64_t goal_generation_{0};
  bool goal_epoch_seen_{false};
  bool goal_active_{false};
  std::string goal_id_;
  std::vector<uint8_t> goal_epoch_writer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto smoother = std::make_shared<GuardedVelocitySmoother>();
  rclcpp::spin(smoother->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
