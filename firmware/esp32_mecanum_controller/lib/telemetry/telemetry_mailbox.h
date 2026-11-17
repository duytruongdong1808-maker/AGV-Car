#pragma once

#include <mutex>
#include <type_traits>

#include "app/telemetry.h"

// A short lock protects copies only. Control and resource producers own
// different fields, so either update preserves the other producer's data.
template <typename Lock>
class TelemetryMailbox final : public ITelemetrySource {
public:
    void publish_control(const TelemetrySnapshot& snapshot) {
        std::lock_guard<Lock> guard(lock_);
        const ResourceTelemetry resources = snapshot_.resources;
        snapshot_ = snapshot;
        snapshot_.resources = resources;
        initialized_ = true;
    }

    void publish_resources(const ResourceTelemetry& resources) {
        std::lock_guard<Lock> guard(lock_);
        snapshot_.resources = resources;
    }

    TelemetrySnapshot read_snapshot(uint32_t now_us) const override {
        TelemetrySnapshot copy;
        bool initialized;
        {
            std::lock_guard<Lock> guard(lock_);
            copy = snapshot_;
            initialized = initialized_;
        }
        return initialized ? telemetry_snapshot_for_read(copy, now_us) : copy;
    }

private:
    static_assert(std::is_trivially_copyable<TelemetrySnapshot>::value);
    mutable Lock lock_;
    TelemetrySnapshot snapshot_{};
    bool initialized_ = false;
};
