#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

#include "app/telemetry.h"
#include "lidar/ros_scan.h"
#include "usb_link/framing.h"

namespace usb_link {

constexpr size_t kHardwarePayloadSize = 47;
constexpr size_t kSerializedScanSize = 1463;
constexpr size_t kScanFragmentHeaderSize = 20;
constexpr size_t kScanFragmentDataSize = kMaxPayload - kScanFragmentHeaderSize;
constexpr size_t kMaxSerializedScanFragments =
    (kSerializedScanSize + kScanFragmentDataSize - 1) / kScanFragmentDataSize;

enum HardwareFlag : uint16_t {
    kSnapshotStale = 1u << 0,
    kControlDeadlineOk = 1u << 1,
    kDriveCalibrationReady = 1u << 2,
    kOdometryCalibrationReady = 1u << 3,
    kMotorDriverReady = 1u << 4,
    kMotorDriverIoOk = 1u << 5,
    kPs4ReceiverReady = 1u << 6,
    kPs4Connected = 1u << 7,
    kImuReady = 1u << 8,
    kHeartbeatAlive = 1u << 9,
    kControlWatchdogReady = 1u << 10,
    kPs4Active = 1u << 11,
    kOdometryValid = 1u << 12,
    kDriveArmed = 1u << 13,
    kMotionEnabled = 1u << 14,
    kAutoLocked = 1u << 15,
};

inline int16_t duty_permille(float duty) {
    if (!std::isfinite(duty)) return 0;
    const float bounded = std::max(-1.0f, std::min(1.0f, duty));
    return static_cast<int16_t>(std::lround(bounded * 1000.0f));
}

inline void write_float(uint8_t* output, float value) {
    if (!std::isfinite(value)) value = 0.0f;
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    write_u32(output, bits);
}

inline size_t serialize_hardware(const TelemetrySnapshot& snapshot,
                                uint8_t output[kHardwarePayloadSize]) {
    if (!output) return 0;
    output[0] = 2;
    output[1] = static_cast<uint8_t>(snapshot.state);
    uint16_t flags = 0;
    if (snapshot.stale) flags |= kSnapshotStale;
    if (snapshot.control_deadline_ok) flags |= kControlDeadlineOk;
    if (snapshot.drive_calibration_ready) flags |= kDriveCalibrationReady;
    if (snapshot.odometry_calibration_ready) flags |= kOdometryCalibrationReady;
    if (snapshot.motor_driver_ready) flags |= kMotorDriverReady;
    if (snapshot.motor_driver_io_ok) flags |= kMotorDriverIoOk;
    if (snapshot.ps4_receiver_ready) flags |= kPs4ReceiverReady;
    if (snapshot.ps4_connected) flags |= kPs4Connected;
    if (snapshot.imu_ready) flags |= kImuReady;
    if (snapshot.heartbeat_alive) flags |= kHeartbeatAlive;
    if (snapshot.control_watchdog_ready) flags |= kControlWatchdogReady;
    if (snapshot.ps4_active) flags |= kPs4Active;
    if (snapshot.odometry.valid) flags |= kOdometryValid;
    if (snapshot.remote.armed) flags |= kDriveArmed;
    if (snapshot.remote.motion_enabled) flags |= kMotionEnabled;
    if (snapshot.remote.auto_locked) flags |= kAutoLocked;
    write_u16(output + 2, flags);
    write_u32(output + 4, snapshot.captured_at_us);
    write_u16(output + 8, snapshot.remote.age_ms);
    const float battery_mv = std::isfinite(snapshot.battery_v)
        ? std::max(0.0f, std::min(65535.0f, snapshot.battery_v * 1000.0f)) : 0.0f;
    write_u16(output + 10, static_cast<uint16_t>(std::lround(battery_mv)));
    output[12] = static_cast<uint8_t>(snapshot.fault);
    output[13] = snapshot.stale ? 2 :
        snapshot.remote.selected_source == ControlSource::Ps4 ? 1 : 0;
    for (size_t i = 0; i < 4; ++i)
        write_u16(output + 14 + 2 * i,
                  static_cast<uint16_t>(duty_permille(snapshot.motor_duty[i])));
    const TwistCmd& command = snapshot.teleop.twist;
    write_float(output + 22, command.vx);
    write_float(output + 26, command.vy);
    write_float(output + 30, command.wz);
    const TwistCmd& odometry = snapshot.odometry.body_velocity;
    write_float(output + 34, odometry.vx);
    write_float(output + 38, odometry.vy);
    write_float(output + 42, odometry.wz);
    output[46] = static_cast<uint8_t>(snapshot.stop_reason);
    return kHardwarePayloadSize;
}

inline size_t serialize_scan(const RosScan::Frame& frame, uint8_t* output,
                             size_t capacity) {
    if (!output || capacity < kSerializedScanSize) return 0;
    output[0] = 1;
    write_u32(output + 1, frame.scan_time_us);
    size_t offset = 5;
    for (uint16_t value : {frame.valid_points, frame.invalid_points,
                           frame.missing_points, frame.packet_count,
                           frame.missing_packets, frame.duplicate_packets,
                           frame.out_of_order_packets}) {
        write_u16(output + offset, value);
        offset += 2;
    }
    write_u32(output + offset, frame.checksum_errors);
    offset += 4;
    for (uint16_t range : frame.ranges_mm) {
        write_u16(output + offset, range);
        offset += 2;
    }
    for (uint16_t quality : frame.quality) {
        write_u16(output + offset, quality);
        offset += 2;
    }
    return offset;
}

class ScanFragmenter {
public:
    template <typename ScanFrame>
    bool begin(const ScanFrame& frame) {
        const size_t size = serialize_scan(frame.scan, serialized_, sizeof(serialized_));
        if (size != sizeof(serialized_)) {
            active_ = false;
            return false;
        }
        lidar_boot_id_ = frame.boot_id;
        scan_seq_ = frame.scan.seq;
        start_us_ = frame.scan.start_us;
        end_us_ = frame.scan.end_us;
        count_ = static_cast<uint16_t>(
            (size + kScanFragmentDataSize - 1) / kScanFragmentDataSize);
        index_ = 0;
        active_ = true;
        return true;
    }

    bool active() const { return active_; }
    uint16_t next_index() const { return index_; }
    void reset() { active_ = false; index_ = count_ = 0; }

    size_t next(uint8_t output[kMaxPayload]) {
        if (!active_ || !output || index_ >= count_) return 0;
        const size_t offset = static_cast<size_t>(index_) * kScanFragmentDataSize;
        const size_t remaining = sizeof(serialized_) - offset;
        const size_t chunk = std::min(remaining, kScanFragmentDataSize);
        write_u32(output, lidar_boot_id_);
        write_u32(output + 4, scan_seq_);
        write_u32(output + 8, start_us_);
        write_u32(output + 12, end_us_);
        write_u16(output + 16, index_);
        write_u16(output + 18, count_);
        std::memcpy(output + kScanFragmentHeaderSize, serialized_ + offset, chunk);
        ++index_;
        if (index_ == count_) active_ = false;
        return kScanFragmentHeaderSize + chunk;
    }

private:
    uint8_t serialized_[kSerializedScanSize]{};
    uint32_t lidar_boot_id_ = 0;
    uint32_t scan_seq_ = 0;
    uint32_t start_us_ = 0;
    uint32_t end_us_ = 0;
    uint16_t count_ = 0;
    uint16_t index_ = 0;
    bool active_ = false;
};

}  // namespace usb_link
