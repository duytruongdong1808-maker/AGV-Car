#pragma once

#include <cstddef>
#include <cstdint>

#include "usb_link/framing.h"

namespace usb_link {

// Latest-value slots keep telemetry bounded. A partially written frame is
// held by the sole writer; after it completes, control and fresh state win
// over older hardware and scan data.
class TxScheduler {
public:
    static constexpr size_t kControlDepth = 2;

    bool queue_control(const Record& record) {
        if ((!record.authenticated &&
             (record.channel != Channel::BootCaps || record.epoch || record.seq ||
              !valid_discovery_payload(record.payload, record.length))) ||
            control_count_ == kControlDepth) return false;
        control_[control_tail_] = record;
        control_tail_ = (control_tail_ + 1) % kControlDepth;
        ++control_count_;
        return true;
    }

    bool replace_latest(const Record& record) {
        const uint8_t channel = static_cast<uint8_t>(record.channel);
        if (!record.authenticated || !valid_channel(channel) ||
            channel == static_cast<uint8_t>(Channel::BootCaps))
            return false;
        const size_t index = channel;
        latest_[index] = record;
        pending_[index] = true;
        return true;
    }

    bool take_next(Record& record) {
        if (control_count_) {
            record = control_[control_head_];
            control_head_ = (control_head_ + 1) % kControlDepth;
            --control_count_;
            return true;
        }
        static constexpr Channel kPriority[] = {
            Channel::Drive, Channel::LidarHeartbeat, Channel::Hardware, Channel::LidarResult,
            Channel::LidarStatus, Channel::Scan, Channel::LidarRequest,
        };
        for (Channel channel : kPriority) {
            const size_t index = static_cast<uint8_t>(channel);
            if (!pending_[index]) continue;
            record = latest_[index];
            pending_[index] = false;
            return true;
        }
        return false;
    }

    bool pending(Channel channel) const {
        const size_t index = static_cast<uint8_t>(channel);
        return index < kSlots && pending_[index];
    }

    void discard(Channel channel) {
        const size_t index = static_cast<uint8_t>(channel);
        if (index < kSlots) pending_[index] = false;
    }

    size_t pending_count() const {
        size_t count = control_count_;
        for (bool pending : pending_) count += pending ? 1 : 0;
        return count;
    }

    void clear() {
        control_head_ = control_tail_ = control_count_ = 0;
        for (bool& pending : pending_) pending = false;
    }

private:
    Record control_[kControlDepth]{};
    size_t control_head_ = 0;
    size_t control_tail_ = 0;
    size_t control_count_ = 0;
    static constexpr size_t kSlots = static_cast<size_t>(Channel::LidarHeartbeat) + 1;
    Record latest_[kSlots]{};
    bool pending_[kSlots]{};
};

}  // namespace usb_link
