#ifdef ARDUINO

#include "wifi_telemetry.h"

#include <ESPmDNS.h>
#include <WiFi.h>

#include <cmath>
#include <cstring>

#include "wifi_secrets.h"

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
        case StopReason::kAgentDisconnected: return "ps4-disconnected";
        case StopReason::kHardwareNotMeasured: return "calibration-required";
        case StopReason::kDiagnosticMode: return "diagnostic-mode";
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

}  // namespace

void WifiTelemetryServer::begin(Print& log) {
    log_ = &log;
    next_link_report_ms_ = millis() + kLinkReportPeriodMs;
    configured_ = has_credentials();
    if (!configured_) {
        log_->println("WiFi telemetry disabled: set wifi_secrets.h before upload.");
        return;
    }

    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(kHostname);

    server_.on("/healthz", HTTP_GET, [this] { handle_healthz(); });
    server_.on("/status", HTTP_GET, [this] { handle_status(); });
    server_.onNotFound([this] { handle_not_found(); });

    start_connection(millis());
}

void WifiTelemetryServer::update(const TelemetrySnapshot& snapshot) {
    snapshot_ = snapshot;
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
        if (server_started_) server_.handleClient();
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
    if (!server_started_) {
        server_.begin();
        server_started_ = true;
    }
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
    const OdometryTelemetry& odom = snapshot_.odometry;
    String body;
    body.reserve(1300);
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
    body += F("}}");

    server_.sendHeader("Cache-Control", "no-store");
    server_.send(200, "application/json", body);
}

void WifiTelemetryServer::handle_not_found() {
    const int status = server_.uri() == "/status" || server_.uri() == "/healthz"
                           ? 405
                           : 404;
    server_.sendHeader("Allow", "GET");
    server_.send(status, "application/json", "{\"error\":\"read-only telemetry\"}");
}

#endif  // ARDUINO
