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

#include "vehicle_rviz_control/start_sequence.hpp"

#include <cstdlib>

using vehicle_rviz_control::StartSequence;
using A = StartSequence::Action;

int main()
{
  StartSequence s;
  const auto require = [](bool ok) { if (!ok) { std::abort(); } };
  require(s.next(true, true) == A::none);  // Staging a goal cannot send it.
  require(s.begin());
  require(!s.begin());                     // Double click cannot start twice.
  require(s.next(false, false) == A::arm);
  require(s.next(true, true) == A::none);  // State alone cannot replace the reply.
  s.acknowledge();
  require(s.next(false, false) == A::none);  // Reply alone cannot replace telemetry.
  require(s.next(true, false) == A::enable_auto);
  s.acknowledge();
  require(s.next(true, false) == A::none);
  require(s.next(true, true, false) == A::none);
  require(s.next(true, true) == A::submit_goal);
  require(s.submitted());
  require(s.next(true, true) == A::none);
  s.acknowledge();
  require(!s.busy());
  require(s.next(true, true) == A::none);

  for (int n = 0; n < 3; ++n) {
    require(s.begin());
    if (n == 0) {
      require(s.next(false, false) == A::arm);
    } else if (n == 1) {
      require(s.next(true, false) == A::enable_auto);
    } else {
      require(s.next(true, true) == A::submit_goal);
    }
    s.reset();  // Stop/lost lease drops the complete outstanding sequence.
    s.acknowledge();  // Even a delayed success cannot restart it.
    require(s.next(true, true) == A::none);
  }
}
