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

#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>

namespace vehicle_rviz_control
{

class GuardedNavGoalTool final : public rviz_default_plugins::tools::PoseTool
{
  Q_OBJECT

public:
  GuardedNavGoalTool();
  void onInitialize() override;

protected:
  void onPoseSet(double x, double y, double theta) override;

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr candidate_publisher_;
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace vehicle_rviz_control
