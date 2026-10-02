#pragma once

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

struct ResourceTelemetry {
    CpuCoreUsage cpu[2]{};
    uint32_t cpu_window_ms = 0;
    MemoryPoolUsage internal_memory{};
    MemoryPoolUsage psram_memory{};
};

namespace resource_metrics {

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
