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
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
using Twist = geometry_msgs::msg::Twist;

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
  }

  // Keep context alive until both subscriptions and their node are destroyed.
  std::shared_ptr<rclcpp::Context> context = std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node;
  std::array<rclcpp::Subscription<Twist>::SharedPtr, 2> topics;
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
