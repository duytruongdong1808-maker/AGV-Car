#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <WebServer.h>

#include "telemetry.h"

// Read-only Wi-Fi telemetry service. It never receives or forwards motion
// commands, so PS4 remains the only teleoperation source.
class WifiTelemetryServer {
public:
    void begin(Print& log);
    void update(const TelemetrySnapshot& snapshot);

private:
    static constexpr uint16_t kHttpPort = 80;
    static constexpr uint32_t kReconnectPeriodMs = 5000;
    static constexpr uint32_t kLinkReportPeriodMs = 10000;

    void start_connection(uint32_t now_ms);
    void announce_connection();
    void handle_healthz();
    void handle_status();
    void handle_not_found();

    Print* log_ = nullptr;
    WebServer server_{kHttpPort};
    TelemetrySnapshot snapshot_{};
    uint32_t next_connection_attempt_ms_ = 0;
    uint32_t next_link_report_ms_ = 0;
    bool configured_ = false;
    bool connected_ = false;
    bool server_started_ = false;
    bool mdns_started_ = false;
};

#endif  // ARDUINO
