#pragma once

#include <cstdint>

#include "lidar_policy.h"

namespace lidar {

enum class ControlSource : uint8_t {
    None,
    Ps4,
    Usb,
    Wifi,
};

inline const char* control_source_name(ControlSource source) {
    switch (source) {
        case ControlSource::Ps4: return "ps4";
        case ControlSource::Usb: return "usb";
        case ControlSource::Wifi: return "wifi";
        default: return "none";
    }
}

inline uint32_t heartbeat_timeout_ms(ControlSource source) {
    return source == ControlSource::Wifi ? kWifiHeartbeatTimeoutMs : kHostHeartbeatTimeoutMs;
}

inline const char* heartbeat_reason(ControlSource source) {
    return source == ControlSource::Wifi ? "wifi_heartbeat_timeout" : "host_heartbeat_timeout";
}

inline bool owns_heartbeat(ControlSource owner, ControlSource source) {
    return owner != ControlSource::None && owner == source;
}

inline bool refresh_heartbeat_if_owned(Policy& policy, ControlSource owner,
                                       ControlSource source, uint32_t now) {
    if (!policy.active() || !owns_heartbeat(owner, source)) return false;
    policy.heartbeat(now);
    return true;
}

inline bool start_permitted(bool active, ControlSource owner,
                            ControlSource requester) {
    return !active || owner == requester;
}

enum class ToggleAction : uint8_t {
    None,
    Start,
    Stop,
};

enum class StopRequest : uint8_t {
    None,
    Usb,
    StreamOff,
    HardwareInterlock,
    Ps4Disconnected,
    Ps4ToggleOff,
};

struct CycleDecision {
    StopRequest stop = StopRequest::None;
    int command_index = -1;
    bool start_from_ps4 = false;
    bool suppress_queued_commands = false;
};

inline CycleDecision arbitrate_cycle(bool active, ControlSource owner,
                                     bool ps4_live, ToggleAction circle_action,
                                     bool usb_stop, bool hardware_stop,
                                     const bench::Command* commands,
                                     unsigned command_count) {
    if (usb_stop)
        return {StopRequest::Usb, -1, false, true};
    if (hardware_stop)
        return {StopRequest::HardwareInterlock, -1, false, true};
    for (unsigned i = 0; i < command_count; ++i) {
        if (commands[i].type == bench::CommandType::StreamOff)
            return {StopRequest::StreamOff, static_cast<int>(i), false, true};
    }
    for (unsigned i = 0; i < command_count; ++i) {
        if (commands[i].type == bench::CommandType::Stop)
            return {StopRequest::Usb, static_cast<int>(i), false, true};
    }
    if (active && owner == ControlSource::Ps4 && !ps4_live)
        return {StopRequest::Ps4Disconnected, -1, false, true};
    if (circle_action == ToggleAction::Stop)
        return {StopRequest::Ps4ToggleOff, -1, false, true};
    if (circle_action == ToggleAction::Start)
        return {StopRequest::None, -1, true, false};
    return {};
}

class CircleToggle {
public:
    ToggleAction update(bool gamepad_live, bool pressed, bool lidar_active,
                        bool auto_locked = false) {
        if (!gamepad_live || auto_locked) {
            armed_ = false;
            return ToggleAction::None;
        }
        if (!pressed) {
            armed_ = true;
            return ToggleAction::None;
        }
        if (!armed_) return ToggleAction::None;

        armed_ = false;
        return lidar_active ? ToggleAction::Stop : ToggleAction::Start;
    }

private:
    bool armed_ = false;
};

}  // namespace lidar
