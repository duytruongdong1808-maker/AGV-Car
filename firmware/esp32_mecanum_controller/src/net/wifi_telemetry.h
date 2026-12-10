#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <WebServer.h>

#include "app/telemetry.h"

// Exposes read-only telemetry over Wi-Fi; it accepts no drive commands.
class WifiTelemetryServer {
public:
    explicit WifiTelemetryServer(ITelemetryMailbox& telemetry)
        : telemetry_(telemetry) {}

    void begin(Print& log);
    void service();  // Called only by the communications task.

private:
    static constexpr uint16_t kHttpPort = 80;
    static constexpr uint32_t kReconnectPeriodMs = 5000;
    static constexpr uint32_t kLinkReportPeriodMs = 10000;

    void start_connection(uint32_t now_ms);
    void announce_connection();
    void start_http_server();
    void handle_healthz();
    void handle_status();
    void handle_not_found();

    Print* log_ = nullptr;
    WebServer server_{kHttpPort};
    ITelemetryMailbox& telemetry_;
    bool http_started_ = false;
    uint32_t next_connection_attempt_ms_ = 0;
    uint32_t next_link_report_ms_ = 0;
    bool configured_ = false;
    bool connected_ = false;
    bool mdns_started_ = false;
    bool network_status_initialized_ = false;
    bool last_network_connected_ = false;
    IPAddress last_ip_{};
};

#endif  // ARDUINO
