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

#ifndef VEHICLE_MPPI_CRITICS__VISIBILITY_CRITIC_HPP_
#define VEHICLE_MPPI_CRITICS__VISIBILITY_CRITIC_HPP_

#include "nav2_mppi_controller/critic_function.hpp"
#include "vehicle_mppi_critics/visibility_cost.hpp"

// MPPI resolves critic names as "mppi::critics::<name>", so the plugin lives
// in that namespace.
namespace mppi::critics
{

// Penalises sampled trajectories by the distance they travel towards the
// LiDAR's blind rear sectors, so a holonomic base keeps its sensor facing
// where it is going without giving up short sidesteps.
class VisibilityCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

protected:
  vehicle_mppi_critics::BlindSector sector_{};
  vehicle_mppi_critics::BlindBounds bounds_{sector_};
  unsigned int power_{1};
  float weight_{10.0F};
  float threshold_to_consider_{0.5F};
};

}  // namespace mppi::critics

#endif  // VEHICLE_MPPI_CRITICS__VISIBILITY_CRITIC_HPP_
