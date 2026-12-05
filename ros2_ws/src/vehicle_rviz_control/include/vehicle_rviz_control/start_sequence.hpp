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

namespace vehicle_rviz_control
{

class StartSequence
{
public:
  enum class Action {none, arm, enable_auto, submit_goal};

  bool begin()
  {
    if (busy()) {
      return false;
    }
    active_ = true;
    return true;
  }

  Action next(bool armed, bool auto_mode, bool auto_lock = true)
  {
    if (!active_ || pending_ != Action::none) {
      return Action::none;
    }
    if (!armed) {
      if (arm_sent_) {
        return Action::none;
      }
      arm_sent_ = true;
      return pending_ = Action::arm;
    }
    if (!auto_mode) {
      if (auto_sent_) {
        return Action::none;
      }
      auto_sent_ = true;
      return pending_ = Action::enable_auto;
    }
    return auto_lock ? pending_ = Action::submit_goal : Action::none;
  }

  void acknowledge()
  {
    if (submitted()) {
      reset();
    } else {
      pending_ = Action::none;
    }
  }

  void reset() { *this = StartSequence{}; }
  bool busy() const { return active_; }
  bool submitted() const { return pending_ == Action::submit_goal; }

private:
  bool active_{false};
  bool arm_sent_{false};
  bool auto_sent_{false};
  Action pending_{Action::none};
};

}  // namespace vehicle_rviz_control
