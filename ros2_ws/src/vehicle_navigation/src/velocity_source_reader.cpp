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

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vehicle_operator_interfaces/msg/collision_sample.hpp"
#include "vehicle_operator_interfaces/msg/goal_epoch.hpp"
#include "vehicle_operator_interfaces/msg/guarded_velocity.hpp"

namespace
{
using Twist = geometry_msgs::msg::Twist;
using GoalEpoch = vehicle_operator_interfaces::msg::GoalEpoch;
using GuardedVelocity = vehicle_operator_interfaces::msg::GuardedVelocity;

bool copy_string(const std::string & source, char * target, std::size_t capacity)
{
  if (!target || source.size() + 1 > capacity) {
    return false;
  }
  std::memcpy(target, source.c_str(), source.size() + 1);
  return true;
}

struct Reader
{
  explicit Reader(std::size_t domain)
  {
    rclcpp::InitOptions init;
    init.set_domain_id(domain);
    context->init(0, nullptr, init);
    node = std::make_shared<rclcpp::Node>(
      "nav_supervisor_velocity_reader",
      rclcpp::NodeOptions().context(context).enable_rosout(false)
      .start_parameter_services(false).start_parameter_event_publisher(false));
    auto ignore = [](Twist::ConstSharedPtr) {};
    topics[0] = node->create_subscription<Twist>("/cmd_vel_nav", rclcpp::QoS(1), ignore);
    topics[1] = node->create_subscription<Twist>("/cmd_vel_smoothed", rclcpp::QoS(1), ignore);
    auto epoch_ignore = [](GoalEpoch::ConstSharedPtr) {};
    auto command_ignore = [](GuardedVelocity::ConstSharedPtr) {};
    goal_epochs = node->create_subscription<GoalEpoch>(
      "/robot/nav2/goal_epoch", rclcpp::QoS(1).reliable().transient_local(), epoch_ignore);
    goal_commands = node->create_subscription<GuardedVelocity>(
      "/robot/nav2/cmd_vel_navigation_verified", rclcpp::QoS(1), command_ignore);
  }

  // Keep context alive until both subscriptions and their node are destroyed.
  std::shared_ptr<rclcpp::Context> context = std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node;
  std::array<rclcpp::Subscription<Twist>::SharedPtr, 2> topics;
  rclcpp::Subscription<GoalEpoch>::SharedPtr goal_epochs;
  rclcpp::Subscription<GuardedVelocity>::SharedPtr goal_commands;
};
}  // namespace

extern "C" void * vehicle_velocity_open(std::size_t domain) noexcept
{
  try {
    return new Reader(domain);
  } catch (...) {
    return nullptr;
  }
}

extern "C" void vehicle_velocity_close(void * handle) noexcept
{
  delete static_cast<Reader *>(handle);
}

extern "C" std::size_t vehicle_velocity_gid_size() noexcept
{
  return RMW_GID_STORAGE_SIZE;
}

extern "C" int vehicle_velocity_take(
  void * handle, unsigned int lane, double * values, std::int64_t * source_timestamp,
  std::uint8_t * publisher_gid, std::size_t gid_capacity) noexcept
{
  if (!handle || lane > 1 || gid_capacity != RMW_GID_STORAGE_SIZE) {
    return -1;
  }
  try {
    Twist message;
    rclcpp::MessageInfo info;
    if (!static_cast<Reader *>(handle)->topics[lane]->take(message, info)) {
      return 0;
    }
    const auto & metadata = info.get_rmw_message_info();
    const std::array<double, 6> axes{
      message.linear.x, message.linear.y, message.linear.z,
      message.angular.x, message.angular.y, message.angular.z};
    std::copy(axes.begin(), axes.end(), values);
    *source_timestamp = metadata.source_timestamp;
    std::copy_n(metadata.publisher_gid.data, RMW_GID_STORAGE_SIZE, publisher_gid);
    return 1;
  } catch (...) {
    return -1;
  }
}

extern "C" int vehicle_goal_authority_take(
  void * handle, unsigned int lane, double * values, std::int64_t * source_timestamp,
  std::uint8_t * publisher_gid, std::size_t gid_capacity, char * goal_id,
  std::size_t goal_id_capacity, std::uint64_t * generation, std::uint8_t * active,
  char * instance, std::size_t instance_capacity, std::uint64_t * sequence,
  std::uint64_t * stop_epoch, std::int64_t * steady_ns, std::uint8_t * clear) noexcept
{
  if (!handle || (lane != 2 && lane != 3) || !values || !source_timestamp ||
    !publisher_gid || gid_capacity != RMW_GID_STORAGE_SIZE || !goal_id ||
    !goal_id_capacity || !generation || !active || !instance || !instance_capacity ||
    !sequence || !stop_epoch || !steady_ns || !clear)
  {
    return -1;
  }
  try {
    auto & reader = *static_cast<Reader *>(handle);
    rclcpp::MessageInfo info;
    std::array<double, 6> axes{};
    std::string id;
    if (lane == 2) {
      GoalEpoch message;
      if (!reader.goal_epochs->take(message, info)) {
        return 0;
      }
      id = message.goal_id;
      *generation = message.generation;
      *active = message.active ? 1 : 0;
    } else {
      GuardedVelocity message;
      if (!reader.goal_commands->take(message, info)) {
        return 0;
      }
      id = message.goal_id;
      *generation = message.goal_generation;
      *active = 0;
      axes = {
        message.velocity.linear.x, message.velocity.linear.y, message.velocity.linear.z,
        message.velocity.angular.x, message.velocity.angular.y, message.velocity.angular.z};
      const auto & sample = message.sample;
      if (!copy_string(sample.instance, instance, instance_capacity)) {
        return -1;
      }
      *sequence = sample.sequence;
      *stop_epoch = sample.stop_epoch;
      *steady_ns = sample.steady_ns;
      *clear = sample.clear ? 1 : 0;
    }
    if (!copy_string(id, goal_id, goal_id_capacity)) {
      return -1;
    }
    const auto & metadata = info.get_rmw_message_info();
    *source_timestamp = metadata.source_timestamp;
    std::copy_n(metadata.publisher_gid.data, RMW_GID_STORAGE_SIZE, publisher_gid);
    std::copy(axes.begin(), axes.end(), values);
    return 1;
  } catch (...) {
    return -1;
  }
}
