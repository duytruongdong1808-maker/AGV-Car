#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <WebServer.h>
#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "telemetry.h"
#include "teleop/gesture_lease.h"
#include "control_loop/runtime_policy.h"

// Exposes read-only telemetry plus the mode-gated, low-speed gesture lease.
class WifiTelemetryServer {
public:
    explicit WifiTelemetryServer(GestureLease& gesture_lease)
        : gesture_lease_(gesture_lease) {}

    void begin(Print& log);
    void update(const TelemetrySnapshot& snapshot);
    void process_pending_gesture_commands();

private:
    static constexpr uint16_t kHttpPort = 80;
    static constexpr uint32_t kReconnectPeriodMs = 5000;
    static constexpr uint32_t kLinkReportPeriodMs = 10000;

    void start_connection(uint32_t now_ms);
    void announce_connection();
    void ensure_http_task(uint32_t now_ms);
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
    TelemetrySnapshot snapshot_copy();
    static void client_task_entry(void* context);
    void client_task();

    struct GestureEvent {
        uint32_t received_at_us = 0;
        uint8_t kind = 0;
        uint8_t finger_count = 0;
    };

    static constexpr uint8_t kGestureArmEvent = 1;
    static constexpr uint8_t kGestureCommandEvent = 2;
    static constexpr uint8_t kGestureStopEvent = 3;
    static constexpr uint8_t kGesturePs4ModeEvent = 4;
    static constexpr uint8_t kGestureCameraModeEvent = 5;

    Print* log_ = nullptr;
    GestureLease& gesture_lease_;
    WebServer server_{kHttpPort};
    TelemetrySnapshot snapshot_{};
    QueueHandle_t gesture_events_ = nullptr;
    TaskHandle_t client_task_handle_ = nullptr;
    TaskStartRetry http_task_retry_{1000};
    portMUX_TYPE snapshot_mutex_ = portMUX_INITIALIZER_UNLOCKED;
    std::atomic<bool> emergency_stop_requested_{false};
    std::atomic<bool> force_ps4_mode_requested_{false};
    uint32_t next_connection_attempt_ms_ = 0;
    uint32_t next_link_report_ms_ = 0;
    bool configured_ = false;
    bool gesture_queue_ready_ = false;
    std::atomic<bool> gesture_configured_{false};
    bool connected_ = false;
    bool mdns_started_ = false;
};

#endif  // ARDUINO
