#pragma once

#ifdef ARDUINO

#include <cstdint>

#include "diagnostic/resource_metrics.h"

class ResourceMonitor {
public:
    void begin(uint32_t now_ms);
    void update(uint32_t now_ms);

    const ResourceTelemetry& telemetry() const { return telemetry_; }

private:
    void sample_memory();

    ResourceTelemetry telemetry_{};
    uint32_t last_sample_ms_ = 0;
    uint64_t last_sample_us_ = 0;
    uint32_t previous_idle_us_[2] = {0, 0};
    bool core_hooks_ready_[2] = {false, false};
    bool begun_ = false;
};

#endif  // ARDUINO
