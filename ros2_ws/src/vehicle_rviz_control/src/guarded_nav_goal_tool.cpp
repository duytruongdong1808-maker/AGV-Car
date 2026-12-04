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

#include "vehicle_rviz_control/guarded_nav_goal_tool.hpp"

#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>

namespace vehicle_rviz_control
{

GuardedNavGoalTool::GuardedNavGoalTool()
{
  shortcut_key_ = 'g';
}

void GuardedNavGoalTool::onInitialize()
{
  rviz_default_plugins::tools::PoseTool::onInitialize();
  setName(QStringLiteral("Guarded Nav Goal"));
  auto abstraction = context_->getRosNodeAbstraction().lock();
  if (!abstraction) {
    return;
  }
  const auto node = abstraction->get_raw_node();
  candidate_publisher_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/operator/rviz_goal_candidate", rclcpp::QoS(1).reliable());
  clock_ = node->get_clock();
}

void GuardedNavGoalTool::onPoseSet(double x, double y, double theta)
{
  if (!candidate_publisher_ || !clock_ || !std::isfinite(x) ||
    !std::isfinite(y) || !std::isfinite(theta) ||
    context_->getFixedFrame() != QStringLiteral("map"))
  {
    return;
  }
  geometry_msgs::msg::PoseStamped candidate;
  candidate.header.stamp = clock_->now();
  candidate.header.frame_id = "map";
  candidate.pose.position.x = x;
  candidate.pose.position.y = y;
  candidate.pose.orientation.z = std::sin(theta * 0.5);
  candidate.pose.orientation.w = std::cos(theta * 0.5);
  candidate_publisher_->publish(candidate);
}

}  // namespace vehicle_rviz_control

PLUGINLIB_EXPORT_CLASS(vehicle_rviz_control::GuardedNavGoalTool, rviz_common::Tool)
