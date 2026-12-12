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

#include "nav2_velocity_smoother/velocity_smoother.hpp"
#include "rclcpp/rclcpp.hpp"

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
    commands_ = create_subscription<Twist>(
      "cmd_vel", rclcpp::QoS(1),
      [this](Twist::SharedPtr command, const rclcpp::MessageInfo & info) {
        const auto & metadata = info.get_rmw_message_info();
        const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
        if (metadata.source_timestamp <= 0 || metadata.source_timestamp > now ||
        now - metadata.source_timestamp > 1000000000)
        {
          return;
        }
        if (!std::isfinite(command->linear.x) || !std::isfinite(command->linear.y) ||
        !std::isfinite(command->linear.z) || !std::isfinite(command->angular.x) ||
        !std::isfinite(command->angular.y) || !std::isfinite(command->angular.z))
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
        if (supervisors == 1 && supervisor_match &&
        metadata.source_timestamp > last_supervisor_ns_)
        {
          last_supervisor_ns_ = metadata.source_timestamp;
          inputCommandCallback(command);
        }
      });
    return Result::SUCCESS;
  }

  Result on_cleanup(const rclcpp_lifecycle::State & state) override
  {
    commands_.reset();
    return VelocitySmoother::on_cleanup(state);
  }

  rclcpp::Subscription<Twist>::SharedPtr commands_;
  int64_t last_supervisor_ns_{0};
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
