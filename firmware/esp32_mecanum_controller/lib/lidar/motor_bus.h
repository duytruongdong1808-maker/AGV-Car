#pragma once
#include <cstdint>

namespace lidar {
// MDV2 register 16: little-endian M4 mask, then signed speed * 10.
inline void m4_bus_payload(bool active, uint8_t (&payload)[4]) {
    payload[0] = 8; payload[1] = 0;
    payload[2] = active ? 0xe8 : 0; payload[3] = active ? 0x03 : 0;
}

// Production ordering: never apply positive PWM until the bus accepts START.
template <typename StopPins, typename BusStart, typename StartPins>
bool start_motor(StopPins stop_pins, BusStart bus_start, StartPins start_pins) {
    stop_pins();
    return bus_start() && start_pins();
}
template <typename StopPins, typename BusStop>
bool stop_motor(StopPins stop_pins, BusStop bus_stop) {
    stop_pins();
    return bus_stop();
}
}  // namespace lidar
