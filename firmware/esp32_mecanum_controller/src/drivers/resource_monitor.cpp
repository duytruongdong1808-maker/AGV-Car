#ifdef ARDUINO

#include "drivers/resource_monitor.h"

#include <atomic>
#include <cstdint>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <esp_err.h>
#include <esp_freertos_hooks.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>

extern "C" {
extern uint8_t _data_start;
extern uint8_t _bss_end;
}

namespace {

constexpr uint32_t kSamplePeriodMs = 1000;
constexpr uint32_t kStackSamplePeriodMs = 5000;
// Consecutive idle calls are normally only a few microseconds apart. Longer
// gaps can include time spent in another task, so exclude them from idle time.
constexpr uint32_t kMaxContinuousIdleGapUs = 25;
static_assert(portNUM_PROCESSORS == 2,
              "Resource telemetry expects the ESP32-S3's two CPU cores.");
static_assert(std::atomic<uint32_t>::is_always_lock_free,
              "CPU hook counters must be lock-free.");

std::atomic<uint32_t> g_idle_time_us[2]{};
uint64_t g_last_idle_call_us[2] = {0, 0};

template <size_t Core>
bool idle_hook() {
    const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
    const uint32_t span_us = resource_metrics::continuous_idle_span_us(
        g_last_idle_call_us[Core], now_us, kMaxContinuousIdleGapUs);
    g_last_idle_call_us[Core] = now_us;
    if (span_us != 0) {
        g_idle_time_us[Core].fetch_add(span_us, std::memory_order_relaxed);
    }
    // Repeated callbacks let us measure elapsed idle time within a tick.
    return false;
}

constexpr esp_freertos_idle_cb_t kIdleHooks[2] = {
    idle_hook<0>,
    idle_hook<1>,
};

uint32_t linker_static_data_bytes() {
    const uintptr_t begin = reinterpret_cast<uintptr_t>(&_data_start);
    const uintptr_t end = reinterpret_cast<uintptr_t>(&_bss_end);
    if (end < begin || end - begin > UINT32_MAX) return 0;
    return static_cast<uint32_t>(end - begin);
}

void sample_pool(uint32_t capabilities,
                 uint32_t static_bytes,
                 MemoryPoolUsage& result) {
    const size_t total = heap_caps_get_total_size(capabilities);
    if (total == 0 || total > UINT32_MAX) {
        result = {};
        return;
    }

    multi_heap_info_t info{};
    heap_caps_get_info(&info, capabilities);
    const size_t free = info.total_free_bytes;
    const size_t minimum_free = info.minimum_free_bytes;
    const size_t largest = info.largest_free_block;
    if (free > UINT32_MAX || minimum_free > UINT32_MAX ||
        largest > UINT32_MAX) {
        result = {};
        return;
    }

    resource_metrics::calculate_memory_pool(
        static_bytes, static_cast<uint32_t>(total), static_cast<uint32_t>(free),
        static_cast<uint32_t>(minimum_free), static_cast<uint32_t>(largest),
        result);
}

}  // namespace

void ResourceMonitor::begin(uint32_t now_ms) {
    if (begun_) return;
    begun_ = true;

    for (UBaseType_t core = 0; core < portNUM_PROCESSORS; ++core) {
        const esp_err_t idle_result =
            esp_register_freertos_idle_hook_for_cpu(kIdleHooks[core], core);
        core_hooks_ready_[core] = idle_result == ESP_OK;
        previous_idle_us_[core] =
            g_idle_time_us[core].load(std::memory_order_relaxed);
    }

    last_sample_ms_ = now_ms;
    last_stack_sample_ms_ = now_ms;
    last_sample_us_ = static_cast<uint64_t>(esp_timer_get_time());
    sample_memory();
    sample_task_stacks();
}

void ResourceMonitor::update(uint32_t now_ms) {
    if (!begun_) begin(now_ms);
    if (now_ms - last_sample_ms_ < kSamplePeriodMs) return;

    const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
    const uint64_t window_us = now_us - last_sample_us_;
    telemetry_.cpu_window_ms =
        static_cast<uint32_t>(window_us / 1000u);
    for (size_t core = 0; core < 2; ++core) {
        telemetry_.cpu[core] = {};
        if (!core_hooks_ready_[core]) continue;

        const uint32_t idle =
            g_idle_time_us[core].load(std::memory_order_relaxed);
        const uint32_t idle_delta = idle - previous_idle_us_[core];
        uint8_t busy_percent = 0;
        if (resource_metrics::calculate_cpu_busy_percent(
                idle_delta, window_us, busy_percent)) {
            telemetry_.cpu[core] = {true, busy_percent};
        }
        previous_idle_us_[core] = idle;
    }

    last_sample_ms_ = now_ms;
    last_sample_us_ = now_us;
    sample_memory();
    if (now_ms - last_stack_sample_ms_ >= kStackSamplePeriodMs) {
        last_stack_sample_ms_ = now_ms;
        sample_task_stacks();
    }
}

void ResourceMonitor::sample_task_stacks() {
    for (size_t index = 0; index < 3; ++index) {
        telemetry_.task_stacks[index] = {};
#if INCLUDE_xTaskGetHandle == 1 && INCLUDE_uxTaskGetStackHighWaterMark == 1
        const TaskHandle_t task = xTaskGetHandle(resource_metrics::kTaskNames[index]);
        if (task == nullptr) continue;  // NULL would measure the caller instead.
        // ESP-IDF's uxTaskGetStackHighWaterMark returns bytes, unlike vanilla
        // FreeRTOS. No multiplication by sizeof(StackType_t) is appropriate.
        telemetry_.task_stacks[index] = {
            true, static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task))};
#endif
    }
}

void ResourceMonitor::sample_memory() {
    constexpr uint32_t kInternalByteAddressable =
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    constexpr uint32_t kExternalByteAddressable =
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;

    sample_pool(kInternalByteAddressable, linker_static_data_bytes(),
                telemetry_.internal_memory);

    // This firmware has no linker-placed static PSRAM data. Any PSRAM use is
    // therefore represented by the capability-aware heap counters below.
    sample_pool(kExternalByteAddressable, 0, telemetry_.psram_memory);
}

#endif  // ARDUINO
