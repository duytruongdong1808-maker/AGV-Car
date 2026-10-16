#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <WebServer.h>

#include "telemetry.h"
#include "teleop/gesture_events.h"

// Exposes read-only telemetry plus the mode-gated, low-speed gesture lease.
class WifiTelemetryServer {
public:
    WifiTelemetryServer(IGestureCommandSink& commands, const ITelemetrySource& telemetry)
        : commands_(commands), telemetry_(telemetry) {}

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
    void handle_gesture_mode();
    void handle_gesture_arm();
    void handle_gesture_command();
    void handle_gesture_stop();
    void handle_not_found();
    void send_gesture_error(int status, const char* message);
    bool authorize_gesture_request();
    bool queue_gesture_event(uint8_t kind, uint8_t finger_count = 0);

    Print* log_ = nullptr;
    WebServer server_{kHttpPort};
    IGestureCommandSink& commands_;
    const ITelemetrySource& telemetry_;
    bool http_started_ = false;
    uint32_t next_connection_attempt_ms_ = 0;
    uint32_t next_link_report_ms_ = 0;
    bool configured_ = false;
    bool gesture_available_ = false;
    bool connected_ = false;
    bool mdns_started_ = false;
};

#endif  // ARDUINO
