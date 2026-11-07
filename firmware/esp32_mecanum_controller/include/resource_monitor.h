#pragma once

#ifdef ARDUINO

#include <cstdint>

#include "diagnostic/resource_metrics.h"

class ResourceMonitor {
public:
    void begin(uint32_t now_ms);
    void update(uint32_t now_ms);
    void set_runtime_metrics(ServiceGapSample usb, ServiceGapSample wifi,
                             uint32_t queue_full_drops, uint32_t oversized_drops) {
        telemetry_.usb_service_gap = usb;
        telemetry_.wifi_service_gap = wifi;
        telemetry_.output_queue_full_drops = queue_full_drops;
        telemetry_.output_oversized_line_drops = oversized_drops;
    }

    const ResourceTelemetry& telemetry() const { return telemetry_; }

private:
    void sample_memory();
    void sample_task_stacks();

    ResourceTelemetry telemetry_{};
    uint32_t last_sample_ms_ = 0;
    uint32_t last_stack_sample_ms_ = 0;
    uint64_t last_sample_us_ = 0;
    uint32_t previous_idle_us_[2] = {0, 0};
    bool core_hooks_ready_[2] = {false, false};
    bool begun_ = false;
};

#endif  // ARDUINO
