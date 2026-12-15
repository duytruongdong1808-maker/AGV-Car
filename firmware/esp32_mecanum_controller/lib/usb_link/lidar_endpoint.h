#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "lidar/bench_logic.h"
#include "usb_link/framing.h"

namespace usb_link {

constexpr size_t kLidarRequestPayloadSize = 15;
constexpr size_t kLidarResultPayloadSize = 16;
constexpr size_t kLidarStatusPayloadSize = 26;

enum class LidarAction : uint8_t { Start = 1, Stop = 2 };
enum class LidarResultPhase : uint8_t { Received = 1, Queued = 2, Acknowledged = 3 };
enum class LidarReason : uint16_t {
    None = 0,
    BootStop = 1,
    OwnerBusy = 2,
    InvalidCommand = 3,
    HardwareInterlock = 4,
    HostHeartbeatTimeout = 5,
    StartupTimeout = 6,
    PacketTimeout = 7,
    TargetSpeedNotReached = 8,
    Overspeed = 9,
    DriverStartFailed = 10,
    PwmFault = 11,
    StaleGeneration = 12,
    Disconnected = 13,
};

enum LidarStatusFlag : uint16_t {
    kLidarStatusConnected = 1u << 0,
    kLidarStatusHardwareReady = 1u << 1,
    kLidarStatusStreaming = 1u << 2,
    kLidarStatusPwmReady = 1u << 3,
    kLidarStatusPwmFault = 1u << 4,
    kLidarStatusFeedbackFresh = 1u << 5,
};

struct LidarRequest {
    uint64_t request_id = 0;
    uint32_t expected_generation = 0;
    LidarAction action = LidarAction::Start;
    uint16_t target_millihz = 0;
};

inline uint64_t read_u64(const uint8_t* data) {
    uint64_t value = 0;
    for (unsigned i = 0; i < 8; ++i)
        value |= static_cast<uint64_t>(data[i]) << (8 * i);
    return value;
}

inline void write_u64(uint8_t* data, uint64_t value) {
    for (unsigned i = 0; i < 8; ++i)
        data[i] = static_cast<uint8_t>(value >> (8 * i));
}

inline bool decode_lidar_request(const uint8_t* payload, size_t length,
                                LidarRequest& request) {
    request = {};
    if (!payload || length != kLidarRequestPayloadSize) return false;
    request.request_id = read_u64(payload);
    request.expected_generation = read_u32(payload + 8);
    request.action = static_cast<LidarAction>(payload[12]);
    request.target_millihz = read_u16(payload + 13);
    if (!request.request_id) return false;
    if (request.action == LidarAction::Start)
        return request.target_millihz >= 5000 && request.target_millihz <= 6000;
    if (request.action == LidarAction::Stop)
        return request.target_millihz == 0;
    return false;
}

inline bench::Command lidar_command(const LidarRequest& request) {
    if (request.action == LidarAction::Start &&
        request.target_millihz >= 5000 && request.target_millihz <= 6000)
        return {bench::CommandType::Start,
                static_cast<float>(request.target_millihz) / 1000.0f};
    if (request.action == LidarAction::Stop && request.target_millihz == 0)
        return {bench::CommandType::Stop, 0.0f};
    return {};
}

// Request IDs are a per-epoch monotonic counter. This bounded replay guard
// rejects retries and delayed requests without retaining an unbounded set.
class LidarRequestSequence {
public:
    void begin_epoch(uint32_t epoch) {
        epoch_ = epoch;
        last_request_id_ = 0;
    }

    bool accept(uint32_t epoch, uint64_t request_id) {
        if (!epoch_ || epoch != epoch_ || !request_id || request_id <= last_request_id_)
            return false;
        last_request_id_ = request_id;
        return true;
    }

private:
    uint32_t epoch_ = 0;
    uint64_t last_request_id_ = 0;
};

constexpr uint32_t kLidarStatusMaxAgeUs = 250000;

inline LidarReason lidar_request_admission(const LidarRequest& request,
                                          bool have_status,
                                          uint32_t current_generation,
                                          uint32_t status_sample_us,
                                          uint32_t now_us,
                                          uint32_t maximum_age_us =
                                              kLidarStatusMaxAgeUs) {
    if (request.action == LidarAction::Stop) return LidarReason::None;
    if (request.action != LidarAction::Start) return LidarReason::InvalidCommand;
    if (!have_status || static_cast<uint32_t>(now_us - status_sample_us) > maximum_age_us)
        return LidarReason::Disconnected;
    if (request.expected_generation != current_generation)
        return LidarReason::StaleGeneration;
    return LidarReason::None;
}

inline bool lidar_request_session_current(uint32_t request_epoch,
                                          uint32_t request_session,
                                          bool connected,
                                          uint32_t current_epoch,
                                          uint32_t current_session) {
    return connected && request_epoch && request_session &&
           request_epoch == current_epoch && request_session == current_session;
}

struct LidarStatusPayload {
    uint64_t request_id = 0;
    uint32_t generation = 0;
    uint8_t owner = 0;
    uint8_t motor_state = 0;
    uint16_t flags = 0;
    uint16_t target_millihz = 0;
    uint16_t speed_millihz = 0;
    uint32_t sample_us = 0;
    LidarReason reason = LidarReason::None;
};

inline size_t serialize_lidar_result(uint64_t request_id, uint32_t generation,
                                     LidarResultPhase phase, bool accepted,
                                     LidarReason reason,
                                     uint8_t output[kLidarResultPayloadSize]) {
    if (!output) return 0;
    write_u64(output, request_id);
    write_u32(output + 8, generation);
    output[12] = static_cast<uint8_t>(phase);
    output[13] = accepted ? 0 : 1;
    write_u16(output + 14, static_cast<uint16_t>(reason));
    return kLidarResultPayloadSize;
}

inline size_t serialize_lidar_status(const LidarStatusPayload& status,
                                     uint8_t output[kLidarStatusPayloadSize]) {
    if (!output) return 0;
    write_u64(output, status.request_id);
    write_u32(output + 8, status.generation);
    output[12] = status.owner;
    output[13] = status.motor_state;
    write_u16(output + 14, status.flags);
    write_u16(output + 16, status.target_millihz);
    write_u16(output + 18, status.speed_millihz);
    write_u32(output + 20, status.sample_us);
    write_u16(output + 24, static_cast<uint16_t>(status.reason));
    return kLidarStatusPayloadSize;
}

inline LidarReason lidar_reason(const char* reason) {
    if (!reason || std::strcmp(reason, "none") == 0) return LidarReason::None;
    if (std::strcmp(reason, "boot_stop") == 0) return LidarReason::BootStop;
    if (std::strcmp(reason, "owner_busy") == 0) return LidarReason::OwnerBusy;
    if (std::strcmp(reason, "invalid_command") == 0) return LidarReason::InvalidCommand;
    if (std::strcmp(reason, "hardware_interlock") == 0) return LidarReason::HardwareInterlock;
    if (std::strcmp(reason, "host_heartbeat_timeout") == 0) return LidarReason::HostHeartbeatTimeout;
    if (std::strcmp(reason, "startup_timeout") == 0) return LidarReason::StartupTimeout;
    if (std::strcmp(reason, "packet_timeout") == 0) return LidarReason::PacketTimeout;
    if (std::strcmp(reason, "target_speed_not_reached") == 0) return LidarReason::TargetSpeedNotReached;
    if (std::strcmp(reason, "overspeed") == 0) return LidarReason::Overspeed;
    if (std::strcmp(reason, "driver_start_failed") == 0) return LidarReason::DriverStartFailed;
    if (std::strcmp(reason, "pwm_fault") == 0 ||
        std::strcmp(reason, "pwm_feedback_fault") == 0) return LidarReason::PwmFault;
    if (std::strcmp(reason, "stale_generation") == 0) return LidarReason::StaleGeneration;
    if (std::strcmp(reason, "disconnected") == 0) return LidarReason::Disconnected;
    if (std::strcmp(reason, "motor_power_unverified") == 0 ||
        std::strcmp(reason, "control_watchdog_failure") == 0 ||
        std::strcmp(reason, "ps4_disconnected") == 0)
        return LidarReason::HardwareInterlock;
    if (std::strcmp(reason, "invalid_motor_request") == 0)
        return LidarReason::InvalidCommand;
    if (std::strcmp(reason, "host_stop") == 0 ||
        std::strcmp(reason, "stream_off") == 0 ||
        std::strcmp(reason, "ps4_toggle_off") == 0)
        return LidarReason::None;
    return LidarReason::None;
}

}  // namespace usb_link
