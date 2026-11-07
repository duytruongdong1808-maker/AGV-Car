#pragma once

#include <atomic>
#include <cstdint>

struct CpuCoreUsage {
    bool valid = false;
    uint8_t busy_percent = 0;
};

struct MemoryPoolUsage {
    bool available = false;
    uint32_t static_bytes = 0;
    uint32_t heap_total_bytes = 0;
    uint32_t heap_free_bytes = 0;
    uint32_t min_free_bytes = 0;
    uint32_t largest_free_block_bytes = 0;
    uint32_t used_bytes = 0;
    uint32_t capacity_bytes = 0;
    uint8_t used_percent = 0;
};

struct TaskStackMargin {
    bool available = false;
    uint32_t minimum_free_bytes = 0;
};

struct ServiceGapSample {
    bool available = false;
    uint32_t maximum_us = 0;
};

struct ResourceTelemetry {
    CpuCoreUsage cpu[2]{};
    uint32_t cpu_window_ms = 0;
    MemoryPoolUsage internal_memory{};
    MemoryPoolUsage psram_memory{};
    TaskStackMargin task_stacks[3]{};
    ServiceGapSample usb_service_gap{};
    ServiceGapSample wifi_service_gap{};
    uint32_t output_queue_full_drops = 0;
    uint32_t output_oversized_line_drops = 0;
};

namespace resource_metrics {

inline constexpr const char* kTaskNames[3] = {
    "orc_control", "orc_usb_io", "orc_wifi_http",
};

// One task observes its own loop; the resource task may read the published
// maximum concurrently. The first observation establishes a timestamp only.
class ServiceGapMaximum {
public:
    void observe(uint32_t now_us) {
        if (have_previous_) {
            const uint32_t gap = now_us - previous_us_;
            if (gap > maximum_us_.load(std::memory_order_relaxed))
                maximum_us_.store(gap, std::memory_order_relaxed);
            available_.store(1, std::memory_order_release);
        }
        previous_us_ = now_us;
        have_previous_ = true;
    }

    ServiceGapSample snapshot() const {
        return {available_.load(std::memory_order_acquire) != 0,
                maximum_us_.load(std::memory_order_relaxed)};
    }

private:
    static_assert(std::atomic<uint32_t>::is_always_lock_free);
    uint32_t previous_us_ = 0;
    bool have_previous_ = false;
    std::atomic<uint32_t> maximum_us_{0};
    std::atomic<uint32_t> available_{0};
};

inline uint32_t saturating_drop_sum(uint32_t a, uint32_t b,
                                    uint32_t c, uint32_t d) {
    const uint64_t sum = static_cast<uint64_t>(a) + b + c + d;
    return sum > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(sum);
}

inline uint32_t continuous_idle_span_us(uint64_t previous_us,
                                        uint64_t current_us,
                                        uint32_t max_gap_us) {
    if (previous_us == 0 || current_us <= previous_us) return 0;
    const uint64_t gap_us = current_us - previous_us;
    return gap_us <= max_gap_us ? static_cast<uint32_t>(gap_us) : 0;
}

inline bool calculate_cpu_busy_percent(uint64_t idle_us,
                                       uint64_t total_us,
                                       uint8_t& busy_percent) {
    if (total_us == 0) return false;

    // A concurrent read can observe the idle counter slightly ahead of the
    // wall-clock sample. Treat that short sampling race as fully idle.
    if (idle_us > total_us) idle_us = total_us;
    const uint64_t busy_us = total_us - idle_us;
    busy_percent = static_cast<uint8_t>(
        (busy_us * 100u + total_us / 2u) / total_us);
    return true;
}

inline bool calculate_memory_pool(uint32_t static_bytes,
                                  uint32_t heap_total_bytes,
                                  uint32_t heap_free_bytes,
                                  uint32_t min_free_bytes,
                                  uint32_t largest_free_block_bytes,
                                  MemoryPoolUsage& result) {
    result = {};
    if (heap_total_bytes == 0 || heap_free_bytes > heap_total_bytes ||
        min_free_bytes > heap_total_bytes ||
        largest_free_block_bytes > heap_free_bytes) {
        return false;
    }

    const uint64_t capacity =
        static_cast<uint64_t>(static_bytes) + heap_total_bytes;
    const uint64_t used =
        static_cast<uint64_t>(static_bytes) +
        (heap_total_bytes - heap_free_bytes);
    if (capacity == 0 || capacity > UINT32_MAX || used > UINT32_MAX) {
        return false;
    }

    result.available = true;
    result.static_bytes = static_bytes;
    result.heap_total_bytes = heap_total_bytes;
    result.heap_free_bytes = heap_free_bytes;
    result.min_free_bytes = min_free_bytes;
    result.largest_free_block_bytes = largest_free_block_bytes;
    result.used_bytes = static_cast<uint32_t>(used);
    result.capacity_bytes = static_cast<uint32_t>(capacity);
    result.used_percent = static_cast<uint8_t>(
        (used * 100u + capacity / 2u) / capacity);
    return true;
}

}  // namespace resource_metrics
