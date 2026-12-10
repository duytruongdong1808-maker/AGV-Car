#pragma once

namespace vehicle_rviz_control
{

constexpr bool can_request_source_switch(
  bool owner, bool live, bool disarmed_and_stopped, bool ps4_neutral, bool busy,
  bool changing_known_source)
{
  return owner && live && disarmed_and_stopped && ps4_neutral && !busy && changing_known_source;
}

constexpr bool is_source_switch_confirmed(
  bool acknowledged, bool live_firmware_state, bool requested_source_confirmed)
{
  return acknowledged && live_firmware_state && requested_source_confirmed;
}

}  // namespace vehicle_rviz_control
