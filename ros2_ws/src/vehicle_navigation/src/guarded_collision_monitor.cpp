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
#include <fstream>
#include <memory>
#include <string>

#include "nav2_collision_monitor/collision_monitor_node.hpp"
#include "vehicle_operator_interfaces/msg/collision_sample.hpp"
#include "vehicle_operator_interfaces/msg/guarded_velocity.hpp"

namespace
{
using Monitor = nav2_collision_monitor::CollisionMonitor;
using Sample = vehicle_operator_interfaces::msg::CollisionSample;
using Command = vehicle_operator_interfaces::msg::GuardedVelocity;
using Velocity = nav2_collision_monitor::Velocity;
using Result = nav2_util::CallbackReturn;
using LifecycleState = rclcpp_lifecycle::State;
using namespace std::chrono_literals;

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

class GuardedMonitor final : public Monitor
{
  Result on_configure(const LifecycleState & state) override
  {
    if (Monitor::on_configure(state) != Result::SUCCESS) {
      return Result::FAILURE;
    }
    // The native polygon/source evaluation and mux output stay in process().
    // Eliminate the unlabelled input and runtime disable service on this lane.
    cmd_vel_in_sub_.reset();
    toggle_cm_service_.reset();
    samples_ = create_publisher<Sample>("/robot/navigation/collision_sample", 1);
    commands_ = create_subscription<Command>(
      get_parameter("cmd_vel_in_topic").as_string(), 1,
      [this](Command::ConstSharedPtr cmd) {
        if (!process_active_) {
          return;
        }
        const auto t = steady_ns();
        expire_command(t);
        const auto & proof = cmd->sample;
        const auto & v = cmd->velocity;
        const bool admitted = last_.clear && proof.clear &&
        proof.instance == last_.instance && proof.stop_epoch == last_.stop_epoch &&
        proof.sequence > 0 && proof.sequence <= last_.sequence &&
        proof.steady_ns <= t && t - proof.steady_ns <= 250000000 &&
        std::isfinite(v.linear.x) && std::isfinite(v.linear.y) && std::isfinite(v.angular.z);
        if (admitted) {
          last_command_ns_ = t;
        }
        evaluate(admitted ? Velocity{v.linear.x, v.linear.y, v.angular.z} : Velocity{});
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
    return Monitor::on_activate(state);
  }

  Result on_deactivate(const LifecycleState & state) override
  {
    evaluate(Velocity{});
    samples_->on_deactivate();
    return Monitor::on_deactivate(state);
  }

  Result on_cleanup(const LifecycleState & state) override
  {
    timer_.reset();
    commands_.reset();
    samples_.reset();
    return Monitor::on_cleanup(state);
  }

  void evaluate(Velocity v)
  {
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
  }

  bool expire_command(int64_t t)
  {
    if (!last_command_ns_ || t - last_command_ns_ < 150000000) {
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
  rclcpp::Subscription<Command>::SharedPtr commands_;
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
