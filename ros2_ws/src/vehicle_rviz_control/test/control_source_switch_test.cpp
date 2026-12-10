// Keep this standalone test active in release builds as well.
#undef NDEBUG
#include <cassert>

#include "vehicle_rviz_control/control_source_switch.hpp"

int main()
{
  using vehicle_rviz_control::can_request_source_switch;
  using vehicle_rviz_control::is_source_switch_confirmed;
  assert(can_request_source_switch(true, true, true, true, false, true));
  assert(!can_request_source_switch(false, true, true, true, false, true));  // Read-only
  assert(!can_request_source_switch(true, false, true, true, false, true));  // No live data
  assert(!can_request_source_switch(true, true, false, true, false, true));  // Armed/moving
  assert(!can_request_source_switch(true, true, true, false, false, true));  // PS4 not neutral
  assert(!can_request_source_switch(true, true, true, true, true, true));   // Pending or busy
  assert(!can_request_source_switch(true, true, true, true, false, false)); // Same/unknown source
  assert(!is_source_switch_confirmed(false, true, true));
  assert(!is_source_switch_confirmed(true, false, true));
  assert(!is_source_switch_confirmed(true, true, false));
  assert(is_source_switch_confirmed(true, true, true));
}
