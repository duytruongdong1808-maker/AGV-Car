#pragma once

#include <cstring>
#include <mutex>
#include <type_traits>

#include "app/telemetry.h"

// A short lock protects copies only. Control and resource producers own
// different fields, so either update preserves the other producer's data.
template <typename Lock>
class TelemetryMailbox final : public ITelemetryMailbox {
public:
    void publish_control(const TelemetrySnapshot& snapshot) {
        std::lock_guard<Lock> guard(lock_);
        const ResourceTelemetry resources = snapshot_.resources;
        const bool wifi_telemetry_connected = snapshot_.wifi_telemetry_connected;
        char wifi_telemetry_ip[sizeof(snapshot_.wifi_telemetry_ip)];
        std::memcpy(wifi_telemetry_ip, snapshot_.wifi_telemetry_ip,
                    sizeof(wifi_telemetry_ip));
        snapshot_ = snapshot;
        snapshot_.resources = resources;
        snapshot_.wifi_telemetry_connected = wifi_telemetry_connected;
        std::memcpy(snapshot_.wifi_telemetry_ip, wifi_telemetry_ip,
                    sizeof(wifi_telemetry_ip));
        initialized_ = true;
    }

    void publish_resources(const ResourceTelemetry& resources) {
        std::lock_guard<Lock> guard(lock_);
        snapshot_.resources = resources;
    }

    void publish_wifi_status(bool connected, const char* ip_address) override {
        std::lock_guard<Lock> guard(lock_);
        snapshot_.wifi_telemetry_connected = connected;
        std::size_t index = 0;
        if (connected && ip_address != nullptr) {
            while (index + 1 < sizeof(snapshot_.wifi_telemetry_ip) &&
                   ip_address[index] != '\0') {
                snapshot_.wifi_telemetry_ip[index] = ip_address[index];
                ++index;
            }
        }
        snapshot_.wifi_telemetry_ip[index] = '\0';
        for (++index; index < sizeof(snapshot_.wifi_telemetry_ip); ++index)
            snapshot_.wifi_telemetry_ip[index] = '\0';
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
