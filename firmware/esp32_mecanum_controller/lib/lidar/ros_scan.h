#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

// Converts the LDS02RR driver's packet sequence into independent, canonical
// 0..359 degree revolutions. A zero range is always unknown/invalid.
class RosScan {
 public:
  static constexpr size_t kSlots = 360;
  static constexpr uint8_t kPacketCount = 90;

  struct Frame {
    uint32_t seq = 0;
    uint32_t start_us = 0;
    uint32_t end_us = 0;
    uint32_t scan_time_us = 0;
    uint32_t checksum_errors = 0;
    uint16_t valid_points = 0;
    uint16_t invalid_points = 0;
    uint16_t missing_points = 0;
    uint16_t packet_count = 0;
    uint16_t missing_packets = 0;
    uint16_t duplicate_packets = 0;
    uint16_t out_of_order_packets = 0;
    uint16_t ranges_mm[kSlots] = {};
    uint16_t quality[kSlots] = {};
  };

  void reset() {
    active_ = false;
    accepting_packet_ = false;
    frame_valid_ = true;
    ready_ = false;
    last_index_ = 0;
    next_seq_ = 1;
    dropped_scans_ = 0;
    completed_scans_ = 0;
    total_checksum_errors_ = 0;
    checksum_at_boundary_ = 0;
    clearWorking();
    pending_ = Frame{};
  }

  // Called once for each checksum-valid LDS packet, before its four points.
  // Packet indices are the XV11-family 0..89 sequence.
  void packet(uint8_t index, uint32_t at_us) {
    accepting_packet_ = false;
    if (index >= kPacketCount) {
      if (active_) {
        frame_valid_ = false;
        ++working_.out_of_order_packets;
      }
      return;
    }

    if (!active_) {
      if (index == 0) {
        beginFrame(index, at_us, true);
      }
      return;  // Do not publish a startup fragment before a known angle zero.
    }

    if (index == 0) {
      if (index == last_index_) {
        ++working_.duplicate_packets;
        frame_valid_ = false;
        return;
      }
      if (last_index_ < 85) {
        ++working_.out_of_order_packets;
        frame_valid_ = false;
        return;  // An early zero is not a revolution boundary.
      }
      closeFrame(at_us);
      beginFrame(index, at_us, true);
      return;
    }

    if (index == last_index_) {
      ++working_.duplicate_packets;
      frame_valid_ = false;
      return;
    }

    if (index > last_index_) {
      if (index > static_cast<uint8_t>(last_index_ + 1)) {
        working_.missing_packets +=
            static_cast<uint16_t>(index - last_index_ - 1);
      }
      last_index_ = index;
      ++working_.packet_count;
      working_.end_us = at_us;
      accepting_packet_ = true;
      return;
    }

    // A backwards index near 89 -> 1 means the angle-zero packet was lost.
    // Close the old revolution, then quarantine the fragment until the next
    // explicit index zero. This prevents points 359..357 crossing the boundary.
    if (last_index_ >= 85 && index <= 4) {
      closeFrame(at_us);
      beginFrame(index, at_us, false);
      working_.missing_packets = index;  // Missing indices 0 through index-1.
      return;
    }

    ++working_.out_of_order_packets;
    frame_valid_ = false;
    last_index_ = index;
  }

  void point(float angle_deg, float distance_mm, float quality) {
    if (!active_ || !accepting_packet_) {
      return;
    }
    if (!std::isfinite(angle_deg) || angle_deg < 0.0f || angle_deg > 359.0f) {
      ++working_.invalid_points;
      frame_valid_ = false;
      return;
    }
    const unsigned index = static_cast<unsigned>(angle_deg + 0.5f);
    if (index >= kSlots) {
      ++working_.invalid_points;
      frame_valid_ = false;
      return;
    }
    if (!std::isfinite(distance_mm) || distance_mm <= 0.0f ||
        distance_mm > 16383.0f) {
      ++working_.invalid_points;
      return;
    }
    if (working_.ranges_mm[index] == 0) {
      ++working_.valid_points;
    }
    working_.ranges_mm[index] = static_cast<uint16_t>(distance_mm + 0.5f);
    working_.quality[index] = std::isfinite(quality) && quality > 0.0f &&
                                      quality <= 65535.0f
                                  ? static_cast<uint16_t>(quality + 0.5f)
                                  : 0;
  }

  void checksumError() { ++total_checksum_errors_; }

  bool ready() const { return ready_; }
  const Frame& frame() const { return pending_; }
  void consume() { ready_ = false; }
  uint32_t droppedScans() const { return dropped_scans_; }
  uint32_t completedScans() const { return completed_scans_; }
  uint32_t checksumErrors() const { return total_checksum_errors_; }

 private:
  void clearWorking() { working_ = Frame{}; }

  void beginFrame(uint8_t index, uint32_t at_us, bool has_angle_zero) {
    clearWorking();
    active_ = true;
    accepting_packet_ = true;
    frame_valid_ = true;
    last_index_ = index;
    working_.seq = next_seq_++;
    working_.start_us = at_us;
    working_.end_us = at_us;
    working_.packet_count = 1;
    has_angle_zero_ = has_angle_zero;
  }

  void closeFrame(uint32_t boundary_us) {
    if (!active_) {
      return;
    }
    if (last_index_ < kPacketCount - 1) {
      working_.missing_packets +=
          static_cast<uint16_t>(kPacketCount - 1 - last_index_);
    }
    working_.missing_points = static_cast<uint16_t>(
        working_.missing_packets > kSlots / 4
            ? kSlots
            : working_.missing_packets * 4);
    working_.scan_time_us = boundary_us - working_.start_us;
    working_.checksum_errors = total_checksum_errors_ - checksum_at_boundary_;
    checksum_at_boundary_ = total_checksum_errors_;

    if (has_angle_zero_ && frame_valid_ && working_.scan_time_us > 0) {
      if (ready_) {
        ++dropped_scans_;  // The USB consumer was too slow for the one-frame slot.
      }
      pending_ = working_;
      ready_ = true;
      ++completed_scans_;
    } else {
      ++dropped_scans_;
    }
    active_ = false;
    accepting_packet_ = false;
  }

  bool active_ = false;
  bool accepting_packet_ = false;
  bool frame_valid_ = true;
  bool has_angle_zero_ = false;
  bool ready_ = false;
  uint8_t last_index_ = 0;
  uint32_t next_seq_ = 1;
  uint32_t dropped_scans_ = 0;
  uint32_t completed_scans_ = 0;
  uint32_t total_checksum_errors_ = 0;
  uint32_t checksum_at_boundary_ = 0;
  Frame working_;
  Frame pending_;
};
