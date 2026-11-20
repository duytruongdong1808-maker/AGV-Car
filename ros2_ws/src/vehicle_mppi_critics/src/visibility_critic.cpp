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

#include "vehicle_mppi_critics/visibility_critic.hpp"

#include <cmath>

#include "nav2_mppi_controller/tools/utils.hpp"

namespace mppi::critics
{

void VisibilityCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 10.0F);
  getParam(threshold_to_consider_, "threshold_to_consider", 0.5F);
  float min_deg = 109.0F;
  float max_deg = 160.0F;
  getParam(min_deg, "blind_min_deg", 109.0F);
  getParam(max_deg, "blind_max_deg", 160.0F);
  sector_.min_deg = min_deg;
  sector_.max_deg = max_deg;
  bounds_ = vehicle_mppi_critics::BlindBounds(sector_);
  RCLCPP_INFO(
    logger_, "VisibilityCritic instantiated: weight %f, blind sector %.0f-%.0f deg",
    weight_, sector_.min_deg, sector_.max_deg);
}

void VisibilityCritic::score(CriticData & data)
{
  // Near the goal the robot may need any heading to settle; let the goal
  // critics decide there.
  if (!enabled_ ||
    utils::withinPositionGoalTolerance(threshold_to_consider_, data.state.pose.pose, data.goal))
  {
    return;
  }
  // Row-major (batch, time) tensors: walk the raw buffers, this runs for
  // every sample of every control cycle.
  const size_t batches = data.state.vx.shape(0);
  const size_t steps = data.state.vx.shape(1);
  const float * vx = data.state.vx.data();
  const float * vy = data.state.vy.data();
  for (size_t b = 0; b < batches; ++b) {
    float blind = 0.0F;
    const size_t row = b * steps;
    for (size_t t = 0; t < steps; ++t) {
      blind += vehicle_mppi_critics::blind_distance(vx[row + t], vy[row + t], 1.0F, bounds_);
    }
    blind *= data.model_dt;
    data.costs(b) += power_ == 1 ? weight_ * blind :
      weight_ * std::pow(blind, static_cast<float>(power_));
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mppi::critics::VisibilityCritic, mppi::critics::CriticFunction)
