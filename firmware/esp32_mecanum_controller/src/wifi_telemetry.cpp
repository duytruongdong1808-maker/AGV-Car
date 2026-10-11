#ifdef ARDUINO

#include "wifi_telemetry.h"

#include <ESPmDNS.h>
#include <WiFi.h>

#include <cmath>
#include <cstring>

#include "wifi_secrets.h"
#include "security/bearer_token.h"

#ifndef ORC_GESTURE_API_TOKEN
#define ORC_GESTURE_API_TOKEN ""
#endif

namespace {

constexpr char kHostname[] = "orc-k2";

bool has_credentials() {
    return std::strcmp(ORC_WIFI_SSID, "") != 0 &&
           std::strcmp(ORC_WIFI_SSID, "YOUR_2_4_GHZ_WIFI_NAME") != 0;
}

bool deadline_reached(uint32_t now_ms, uint32_t deadline_ms) {
    return static_cast<int32_t>(now_ms - deadline_ms) >= 0;
}

const char* stop_reason_name(StopReason reason) {
    switch (reason) {
        case StopReason::kNone: return "none/driving";
        case StopReason::kNeverCommanded: return "no-ps4-command";
        case StopReason::kCommandTimeout: return "ps4-command-timeout";
        case StopReason::kAgentDisconnected: return "command-source-disconnected";
        case StopReason::kHardwareNotMeasured: return "calibration-required";
        case StopReason::kDiagnosticMode: return "diagnostic-mode";
        case StopReason::kMotorIoFailure: return "motor-driver-io-failure";
    }
    return "unknown";
}

void append_json_string(String& output, const char* value) {
    output += '"';
    output += value;
    output += '"';
}

void append_json_float(String& output, float value, uint8_t precision) {
    if (std::isfinite(value)) {
        output += String(value, static_cast<unsigned int>(precision));
    } else {
        output += F("null");
    }
}

void append_json_int64(String& output, int64_t value) {
    char text[24] = {};
    snprintf(text, sizeof(text), "%lld", static_cast<long long>(value));
    output += text;
}

void append_json_uint32(String& output, uint32_t value) {
    char text[16] = {};
    snprintf(text, sizeof(text), "%lu", static_cast<unsigned long>(value));
    output += text;
}

void append_memory_pool_json(String& output, const MemoryPoolUsage& memory) {
    if (!memory.available) {
        output += F("null");
        return;
    }

    output += F("{\"static_bytes\":");
    append_json_uint32(output, memory.static_bytes);
    output += F(",\"heap_total_bytes\":");
    append_json_uint32(output, memory.heap_total_bytes);
    output += F(",\"heap_free_bytes\":");
    append_json_uint32(output, memory.heap_free_bytes);
    output += F(",\"min_free_bytes\":");
    append_json_uint32(output, memory.min_free_bytes);
    output += F(",\"largest_free_block_bytes\":");
    append_json_uint32(output, memory.largest_free_block_bytes);
    output += F(",\"used_bytes\":");
    append_json_uint32(output, memory.used_bytes);
    output += F(",\"capacity_bytes\":");
    append_json_uint32(output, memory.capacity_bytes);
    output += F(",\"used_pct\":");
    append_json_uint32(output, memory.used_percent);
    output += '}';
}

void append_resources_json(String& output, const ResourceTelemetry& resources) {
    output += F("{\"cpu\":{\"window_ms\":");
    append_json_uint32(output, resources.cpu_window_ms);
    for (int core = 0; core < 2; ++core) {
        output += core == 0 ? F(",\"core0_pct\":") : F(",\"core1_pct\":");
        if (resources.cpu[core].valid) {
            append_json_uint32(output, resources.cpu[core].busy_percent);
        } else {
            output += F("null");
        }
    }

    output += F("},\"memory\":{\"internal\":");
    append_memory_pool_json(output, resources.internal_memory);
    output += F(",\"psram\":");
    append_memory_pool_json(output, resources.psram_memory);
    output += F("}}");
}

}  // namespace

void WifiTelemetryServer::begin(Print& log) {
    log_ = &log;
    next_link_report_ms_ = millis() + kLinkReportPeriodMs;
    configured_ = has_credentials();
    gesture_events_ = xQueueCreate(8, sizeof(GestureEvent));
    gesture_queue_ready_ = gesture_events_ != nullptr;
    gesture_configured_.store(false, std::memory_order_release);
    if (!configured_) {
        log_->println("Wi-Fi service disabled: set wifi_secrets.h before upload.");
        return;
    }
    if (!bearer_token::configured(ORC_GESTURE_API_TOKEN)) {
        log_->println(
            "Wi-Fi gesture control disabled: configure a 32+ character API token.");
    }

    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(kHostname);

    server_.on("/healthz", HTTP_GET, [this] { handle_healthz(); });
    server_.on("/status", HTTP_GET, [this] { handle_status(); });
    server_.on("/gesture/mode", HTTP_POST, [this] { handle_gesture_mode(); });
    server_.on("/gesture/arm", HTTP_POST, [this] { handle_gesture_arm(); });
    server_.on("/gesture/cmd", HTTP_POST, [this] { handle_gesture_command(); });
    server_.on("/gesture/stop", HTTP_POST, [this] { handle_gesture_stop(); });
    server_.onNotFound([this] { handle_not_found(); });
    const char* header_keys[] = {"Authorization"};
    server_.collectHeaders(header_keys, 1);

    if (!gesture_queue_ready_) {
        log_->println(
            "Gesture control disabled: unable to allocate the command queue.");
    }

    start_connection(millis());
}

void WifiTelemetryServer::update(const TelemetrySnapshot& snapshot) {
    portENTER_CRITICAL(&snapshot_mutex_);
    snapshot_ = snapshot;
    portEXIT_CRITICAL(&snapshot_mutex_);
    const uint32_t now_ms = millis();
    if (deadline_reached(now_ms, next_link_report_ms_)) {
        next_link_report_ms_ = now_ms + kLinkReportPeriodMs;
        if (!configured_) {
            log_->println("WiFi telemetry: disabled");
        } else if (WiFi.status() == WL_CONNECTED) {
            log_->print("WiFi telemetry IP: ");
            log_->println(WiFi.localIP());
        } else {
            log_->print("WiFi telemetry: waiting for network, status=");
            log_->println(static_cast<int>(WiFi.status()));
        }
    }
    if (!configured_) return;

    if (WiFi.status() == WL_CONNECTED) {
        if (!connected_) announce_connection();
        ensure_http_task(now_ms);
        return;
    }

    if (connected_) {
        connected_ = false;
        if (log_ != nullptr) log_->println("WiFi telemetry disconnected; PS4 control is unchanged.");
    }
    if (deadline_reached(now_ms, next_connection_attempt_ms_)) {
        start_connection(now_ms);
    }
}

void WifiTelemetryServer::start_connection(uint32_t now_ms) {
    WiFi.disconnect(false, false);
    const char* password = ORC_WIFI_PASSWORD[0] == '\0'
                               ? nullptr
                               : ORC_WIFI_PASSWORD;
    WiFi.begin(ORC_WIFI_SSID, password);
    next_connection_attempt_ms_ = now_ms + kReconnectPeriodMs;
    if (log_ != nullptr) log_->println("WiFi telemetry: connecting to configured network...");
}

void WifiTelemetryServer::announce_connection() {
    connected_ = true;
    if (!mdns_started_) mdns_started_ = MDNS.begin(kHostname);

    if (log_ == nullptr) return;
    log_->print("WiFi telemetry IP: ");
    log_->println(WiFi.localIP());
    if (mdns_started_) {
        log_->println("WiFi telemetry: http://orc-k2.local/status");
    } else {
        log_->println("WiFi telemetry: use the IP address above with /status");
    }
}

void WifiTelemetryServer::handle_healthz() {
    server_.sendHeader("Cache-Control", "no-store");
    server_.send(200, "application/json", "{\"ok\":true}");
}

void WifiTelemetryServer::handle_status() {
    const TelemetrySnapshot snapshot_ = snapshot_copy();
    const OdometryTelemetry& odom = snapshot_.odometry;
    String body;
    body.reserve(1900);
    body += F("{\"state\":");
    append_json_string(body, runtime_state_name(snapshot_.state));
    body += F(",\"fault\":");
    append_json_string(body, runtime_fault_name(snapshot_.fault));
    body += F(",\"stop_reason\":");
    append_json_string(body, stop_reason_name(snapshot_.stop_reason));
    body += F(",\"calibration\":{\"drive_ready\":");
    body += (snapshot_.drive_calibration_ready ? F("true") : F("false"));
    body += F(",\"odometry_ready\":");
    body += (snapshot_.odometry_calibration_ready ? F("true") : F("false"));
    body += F("},\"hardware\":{\"motor_driver\":");
    body += (snapshot_.motor_driver_ready ? F("true") : F("false"));
    body += F(",\"ps4_receiver_ready\":");
    body += (snapshot_.ps4_receiver_ready ? F("true") : F("false"));
    body += F(",\"motor_driver_io_ok\":");
    body += (snapshot_.motor_driver_io_ok ? F("true") : F("false"));
    body += F(",\"ps4_connected\":");
    body += (snapshot_.ps4_connected ? F("true") : F("false"));
    body += F(",\"ps4_packet_bytes\":");
    body += String(snapshot_.ps4_packet_bytes);
    body += F(",\"ps4_status_byte\":");
    body += String(snapshot_.ps4_status_byte);
    body += F(",\"imu\":");
    body += (snapshot_.imu_ready ? F("true") : F("false"));
    body += F(",\"heartbeat\":");
    body += (snapshot_.heartbeat_alive ? F("true") : F("false"));
    body += F(",\"loop_task_watchdog\":");
    body += (snapshot_.loop_watchdog_ready ? F("true") : F("false"));
    body += F("},\"battery_v\":");
    append_json_float(body, snapshot_.battery_v, 2);
    body += F(",\"command\":{\"direction\":");
    append_json_string(body, Ps4Mapper::direction_name(snapshot_.teleop.direction));
    body += F(",\"speed_mps\":");
    append_json_float(body, snapshot_.teleop.translation_speed_mps, 4);
    body += F(",\"vx\":");
    append_json_float(body, snapshot_.teleop.twist.vx, 4);
    body += F(",\"vy\":");
    append_json_float(body, snapshot_.teleop.twist.vy, 4);
    body += F(",\"wz\":");
    append_json_float(body, snapshot_.teleop.twist.wz, 4);
    body += F("},\"motor_duty\":[");
    for (int i = 0; i < 4; ++i) {
        if (i != 0) body += ',';
        append_json_float(body, snapshot_.motor_duty[i], 4);
    }
    body += F("],\"encoders\":{\"e1_raw\":");
    body += String(odom.raw_e1_ticks);
    body += F(",\"e1_delta\":");
    append_json_int64(body, odom.raw_delta_e1_ticks);
    body += F(",\"e2_raw\":");
    body += String(odom.raw_e2_ticks);
    body += F(",\"e2_delta\":");
    append_json_int64(body, odom.raw_delta_e2_ticks);
    body += F("},\"imu\":{\"gyro_z_raw_radps\":");
    append_json_float(body, odom.gyro_z_sensor_radps, 6);
    body += F(",\"gyro_z_radps\":");
    append_json_float(body, odom.gyro_z_radps, 6);
    body += F(",\"sample_valid\":");
    body += (odom.gyro_sample_valid ? F("true") : F("false"));
    body += F("},\"odometry\":{\"status\":");
    append_json_string(body, odometry_status_name(odom.status));
    body += F(",\"valid\":");
    body += (odom.valid ? F("true") : F("false"));
    body += F(",\"vx\":");
    append_json_float(body, odom.body_velocity.vx, 4);
    body += F(",\"vy\":");
    append_json_float(body, odom.body_velocity.vy, 4);
    body += F(",\"wz\":");
    append_json_float(body, odom.body_velocity.wz, 4);
    body += F(",\"x\":");
    append_json_float(body, odom.pose.x, 4);
    body += F(",\"y\":");
    append_json_float(body, odom.pose.y, 4);
    body += F(",\"yaw\":");
    append_json_float(body, odom.pose.theta, 4);
    body += F("},\"gesture\":{\"available\":");
    body += (gesture_configured_.load(std::memory_order_acquire)
                 ? F("true")
                 : F("false"));
    body += F(",\"mode\":");
    append_json_string(body, snapshot_.gesture_camera_mode ? "camera" : "ps4");
    body += F(",\"armed\":");
    body += (snapshot_.gesture_armed ? F("true") : F("false"));
    body += F(",\"finger_count\":");
    body += String(snapshot_.gesture_finger_count);
    body += F(",\"vx\":");
    append_json_float(body, snapshot_.gesture_vx, 4);
    body += F(",\"speed_limit_mps\":");
    append_json_float(body, GestureLease::kMaxLinearMps, 4);
    body += F(",\"lease_ms\":500}");

    body += F(",\"active_control\":{\"source\":");
    if (snapshot_.ps4_connected) {
        append_json_string(body, "ps4");
        body += F(",\"vx\":");
        append_json_float(body, snapshot_.teleop.twist.vx, 4);
    } else if (snapshot_.gesture_armed) {
        append_json_string(body, "gesture");
        body += F(",\"vx\":");
        append_json_float(body, snapshot_.gesture_vx, 4);
    } else {
        append_json_string(body, "none");
        body += F(",\"vx\":0");
    }
    body += F("},\"resources\":");
    append_resources_json(body, snapshot_.resources);
    body += '}';

    server_.sendHeader("Cache-Control", "no-store");
    server_.send(200, "application/json", body);
}

void WifiTelemetryServer::client_task_entry(void* context) {
    static_cast<WifiTelemetryServer*>(context)->client_task();
}

void WifiTelemetryServer::client_task() {
    while (true) {
        server_.handleClient();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void WifiTelemetryServer::ensure_http_task(uint32_t now_ms) {
    if (client_task_handle_ != nullptr || !http_task_retry_.due(now_ms)) return;

    server_.begin();
    TaskHandle_t task_handle = nullptr;
    const BaseType_t created = xTaskCreatePinnedToCore(
        &WifiTelemetryServer::client_task_entry,
        "orc_wifi_http",
        8192,
        this,
        1,
        &task_handle,
        0);
    if (created == pdPASS && task_handle != nullptr) {
        client_task_handle_ = task_handle;
        http_task_retry_.succeeded();
        const bool gesture_available = configured_ && gesture_queue_ready_ &&
                                       bearer_token::configured(
                                           ORC_GESTURE_API_TOKEN);
        gesture_configured_.store(gesture_available, std::memory_order_release);
        if (!gesture_queue_ready_ && log_ != nullptr) {
            log_->println("Wi-Fi gesture control unavailable: event queue allocation failed.");
        }
        return;
    }

    server_.stop();
    client_task_handle_ = nullptr;
    gesture_configured_.store(false, std::memory_order_release);
    http_task_retry_.failed(now_ms);
    if (log_ != nullptr) {
        log_->println("Wi-Fi HTTP task failed to start; retrying in 1 second.");
    }
}

TelemetrySnapshot WifiTelemetryServer::snapshot_copy() {
    TelemetrySnapshot snapshot;
    portENTER_CRITICAL(&snapshot_mutex_);
    snapshot = snapshot_;
    portEXIT_CRITICAL(&snapshot_mutex_);
    return snapshot;
}

bool WifiTelemetryServer::queue_gesture_event(uint8_t kind,
                                              uint8_t finger_count) {
    if (kind == kGesturePs4ModeEvent) {
        force_ps4_mode_requested_.store(true, std::memory_order_release);
    }
    GestureEvent event;
    event.received_at_us = micros();
    event.kind = kind;
    event.finger_count = finger_count;
    if (gesture_events_ != nullptr &&
        xQueueSend(gesture_events_, &event, 0) == pdTRUE) {
        return true;
    }
    emergency_stop_requested_.store(true, std::memory_order_release);
    return false;
}

void WifiTelemetryServer::process_pending_gesture_commands() {
    GestureEvent event;
    if (force_ps4_mode_requested_.exchange(false, std::memory_order_acq_rel)) {
        gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
        while (gesture_events_ != nullptr &&
               xQueueReceive(gesture_events_, &event, 0) == pdTRUE) {
        }
        return;
    }
    if (emergency_stop_requested_.exchange(false, std::memory_order_acq_rel)) {
        gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
        while (gesture_events_ != nullptr &&
               xQueueReceive(gesture_events_, &event, 0) == pdTRUE) {
        }
        return;
    }
    if (gesture_events_ == nullptr) return;

    while (xQueueReceive(gesture_events_, &event, 0) == pdTRUE) {
        if (force_ps4_mode_requested_.exchange(false,
                                               std::memory_order_acq_rel)) {
            gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
            while (xQueueReceive(gesture_events_, &event, 0) == pdTRUE) {
            }
            return;
        }
        if (emergency_stop_requested_.exchange(false, std::memory_order_acq_rel)) {
            gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
            while (xQueueReceive(gesture_events_, &event, 0) == pdTRUE) {
            }
            return;
        }
        const uint32_t now_us = micros();
        if (event.kind == kGesturePs4ModeEvent) {
            gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
            continue;
        }
        if (now_us - event.received_at_us >= GestureLease::kTimeoutUs) {
            gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
            continue;
        }

        const TelemetrySnapshot snapshot = snapshot_copy();
        if (event.kind == kGestureStopEvent) {
            gesture_lease_.stop();
            continue;
        }
        if (!snapshot.drive_calibration_ready ||
            !snapshot.motor_driver_ready || !snapshot.motor_driver_io_ok ||
            !snapshot.heartbeat_alive || !snapshot.loop_watchdog_ready ||
            snapshot.ps4_connected ||
            snapshot.state == RuntimeState::kDiagnostic) {
            gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
            continue;
        }
        if (event.kind == kGestureCameraModeEvent) {
            if (!gesture_lease_.select_mode(
                    GestureLease::ControlMode::kCamera,
                    snapshot.ps4_connected)) {
                gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
            }
        } else if (event.kind == kGestureArmEvent) {
            const GestureLease::ArmResult result = gesture_lease_.arm(
                event.received_at_us, snapshot.drive_calibration_ready,
                snapshot.motor_driver_ready && snapshot.motor_driver_io_ok,
                snapshot.heartbeat_alive, snapshot.ps4_connected);
            if (result != GestureLease::ArmResult::kArmed) {
                gesture_lease_.select_mode(GestureLease::ControlMode::kPs4, false);
            }
        } else if (event.kind == kGestureCommandEvent) {
            if (gesture_lease_.mode() != GestureLease::ControlMode::kCamera ||
                !gesture_lease_.armed() ||
                !gesture_lease_.set_finger_count(
                    event.finger_count, event.received_at_us,
                    snapshot.ps4_connected)) {
                gesture_lease_.stop();
            }
        }
    }
}

void WifiTelemetryServer::send_gesture_error(int status, const char* message) {
    server_.sendHeader("Cache-Control", "no-store");
    String body = F("{\"error\":\"");
    body += message;
    body += F("\"}");
    server_.send(status, "application/json", body);
}

bool WifiTelemetryServer::authorize_gesture_request() {
    if (!bearer_token::configured(ORC_GESTURE_API_TOKEN)) {
        send_gesture_error(503, "gesture API token is not configured");
        return false;
    }
    if (!bearer_token::matches(server_.header("Authorization").c_str(),
                               ORC_GESTURE_API_TOKEN)) {
        send_gesture_error(401, "valid bearer token required");
        return false;
    }
    return true;
}

void WifiTelemetryServer::handle_gesture_mode() {
    if (!authorize_gesture_request()) return;
    const String body = server_.arg("plain");
    if (body == "ps4") {
        if (!queue_gesture_event(kGesturePs4ModeEvent)) {
            send_gesture_error(503, "gesture queue full; PS4 mode forced");
            return;
        }
        server_.sendHeader("Cache-Control", "no-store");
        server_.send(202, "application/json", "{\"accepted\":true,\"mode\":\"ps4\"}");
        return;
    }
    if (body != "camera") {
        queue_gesture_event(kGesturePs4ModeEvent);
        send_gesture_error(400, "mode body must be ps4 or camera");
        return;
    }
    if (!gesture_configured_.load(std::memory_order_acquire)) {
        send_gesture_error(503, "gesture control is not available on this network");
        return;
    }

    const TelemetrySnapshot snapshot = snapshot_copy();
    if (!snapshot.drive_calibration_ready ||
        snapshot.state == RuntimeState::kDiagnostic) {
        send_gesture_error(423, "drive calibration is locked");
        return;
    }
    if (!snapshot.motor_driver_ready || !snapshot.motor_driver_io_ok) {
        send_gesture_error(503, "motor driver is unavailable");
        return;
    }
    if (!snapshot.heartbeat_alive) {
        send_gesture_error(503, "firmware heartbeat is unavailable");
        return;
    }
    if (!snapshot.loop_watchdog_ready) {
        send_gesture_error(503, "loop task watchdog is unavailable");
        return;
    }
    if (snapshot.ps4_connected) {
        send_gesture_error(409, "PS4 control has priority");
        return;
    }
    if (!queue_gesture_event(kGestureCameraModeEvent)) {
        send_gesture_error(503, "gesture queue full; stop requested");
        return;
    }
    server_.sendHeader("Cache-Control", "no-store");
    server_.send(202, "application/json", "{\"accepted\":true,\"mode\":\"camera\"}");
}

void WifiTelemetryServer::handle_gesture_arm() {
    if (!authorize_gesture_request()) return;
    if (!gesture_configured_.load(std::memory_order_acquire)) {
        send_gesture_error(503, "gesture control is not available on this network");
        return;
    }
    if (server_.arg("plain").length() != 0) {
        queue_gesture_event(kGestureStopEvent);
        send_gesture_error(400, "arm request body must be empty");
        return;
    }

    const TelemetrySnapshot snapshot = snapshot_copy();
    if (!snapshot.gesture_camera_mode) {
        send_gesture_error(409, "select Camera mode before arming");
        return;
    }
    if (!snapshot.drive_calibration_ready ||
        snapshot.state == RuntimeState::kDiagnostic) {
        send_gesture_error(423, "drive calibration is locked");
        return;
    }
    if (!snapshot.motor_driver_ready || !snapshot.motor_driver_io_ok) {
        send_gesture_error(503, "motor driver is unavailable");
        return;
    }
    if (!snapshot.heartbeat_alive) {
        send_gesture_error(503, "firmware heartbeat is unavailable");
        return;
    }
    if (!snapshot.loop_watchdog_ready) {
        send_gesture_error(503, "loop task watchdog is unavailable");
        return;
    }
    if (snapshot.ps4_connected) {
        send_gesture_error(409, "PS4 control has priority");
        return;
    }
    if (!queue_gesture_event(kGestureArmEvent)) {
        send_gesture_error(503, "gesture queue full; stop requested");
        return;
    }
    server_.sendHeader("Cache-Control", "no-store");
    server_.send(202, "application/json", "{\"accepted\":true,\"arming\":true}");
}

void WifiTelemetryServer::handle_gesture_command() {
    if (!authorize_gesture_request()) return;
    if (!gesture_configured_.load(std::memory_order_acquire)) {
        send_gesture_error(503, "gesture control is not available on this network");
        return;
    }
    const TelemetrySnapshot snapshot = snapshot_copy();
    if (!snapshot.gesture_camera_mode || !snapshot.gesture_armed) {
        send_gesture_error(409, "Camera mode is not armed");
        return;
    }
    if (!snapshot.drive_calibration_ready ||
        snapshot.state == RuntimeState::kDiagnostic) {
        queue_gesture_event(kGestureStopEvent);
        send_gesture_error(423, "drive is not enabled for gesture control");
        return;
    }
    if (!snapshot.motor_driver_ready || !snapshot.motor_driver_io_ok ||
        !snapshot.heartbeat_alive || !snapshot.loop_watchdog_ready) {
        queue_gesture_event(kGestureStopEvent);
        send_gesture_error(503, "motor driver, heartbeat, or watchdog unavailable");
        return;
    }
    if (snapshot.ps4_connected) {
        queue_gesture_event(kGesturePs4ModeEvent);
        send_gesture_error(409, "PS4 control has priority");
        return;
    }
    if (!snapshot.gesture_armed) {
        send_gesture_error(409, "gesture control is not armed");
        return;
    }

    const String body = server_.arg("plain");
    if (body.length() != 1 || body[0] < '0' || body[0] > '9') {
        queue_gesture_event(kGestureStopEvent);
        send_gesture_error(400, "command body must be one finger-count digit");
        return;
    }

    const int finger_count = body[0] - '0';
    if (!queue_gesture_event(kGestureCommandEvent,
                             static_cast<uint8_t>(finger_count))) {
        send_gesture_error(503, "gesture queue full; stop requested");
        return;
    }
    server_.sendHeader("Cache-Control", "no-store");
    server_.send(202, "application/json", "{\"accepted\":true}");
}

void WifiTelemetryServer::handle_gesture_stop() {
    // An unauthenticated stop is safe and lets the dashboard always drop its
    // lease immediately.
    if (!queue_gesture_event(kGestureStopEvent)) {
        send_gesture_error(503, "gesture queue full; stop requested");
        return;
    }
    server_.sendHeader("Cache-Control", "no-store");
    server_.send(202, "application/json", "{\"accepted\":true,\"stopping\":true}");
}

void WifiTelemetryServer::handle_not_found() {
    const bool known = server_.uri() == "/status" ||
                       server_.uri() == "/healthz" ||
                       server_.uri() == "/gesture/mode" ||
                       server_.uri() == "/gesture/arm" ||
                       server_.uri() == "/gesture/cmd" ||
                       server_.uri() == "/gesture/stop";
    server_.sendHeader("Allow", "GET, POST");
    server_.send(known ? 405 : 404, "application/json",
                 "{\"error\":\"method or route not allowed\"}");
}

#endif  // ARDUINO
