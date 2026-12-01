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

#ifndef VEHICLE_MPPI_CRITICS__VISIBILITY_COST_HPP_
#define VEHICLE_MPPI_CRITICS__VISIBILITY_COST_HPP_

#include <cmath>

namespace vehicle_mppi_critics
{

// Rear sectors the LiDAR cannot see (conveyor supports), measured from the
// robot's +x axis, symmetric on both sides. Travel in [min, max] degrees on
// either side is blind; straight back between the supports stays visible.
struct BlindSector
{
  float min_deg{109.0F};
  float max_deg{160.0F};
  float min_speed{0.02F};  // slower motion is not travel
};

// The sector as cosine bounds, so the per-sample test needs no trigonometry:
// |angle| in [min, max] <=> cos(max) <= vx / speed <= cos(min).
struct BlindBounds
{
  explicit BlindBounds(const BlindSector & sector)
  : cos_low(std::cos(sector.max_deg * kDegToRad)),
    cos_high(std::cos(sector.min_deg * kDegToRad)),
    min_speed(sector.min_speed) {}

  static constexpr float kDegToRad = 3.14159265F / 180.0F;
  float cos_low;
  float cos_high;
  float min_speed;
};

// Distance one trajectory step travels into a blind sector [m].
inline float blind_distance(float vx, float vy, float dt, const BlindBounds & bounds)
{
  const float speed = std::sqrt(vx * vx + vy * vy);
  if (speed < bounds.min_speed) {
    return 0.0F;
  }
  const float c = vx / speed;
  return (c >= bounds.cos_low && c <= bounds.cos_high) ? speed * dt : 0.0F;
}

// True when body-frame velocity (vx, vy) points into a blind sector.
inline bool travels_blind(float vx, float vy, const BlindSector & sector)
{
  return blind_distance(vx, vy, 1.0F, BlindBounds(sector)) > 0.0F;
}

}  // namespace vehicle_mppi_critics

#endif  // VEHICLE_MPPI_CRITICS__VISIBILITY_COST_HPP_
