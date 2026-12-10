#ifdef ARDUINO

#include "net/wifi_telemetry.h"

#include <ESPmDNS.h>
#include <WiFi.h>

#include <cmath>
#include <cstring>

#if defined(__has_include)
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#define ORC_WIFI_SSID ""
#define ORC_WIFI_PASSWORD ""
#endif
#else
#include "wifi_secrets.h"
#endif
#include "firmware_build.h"
#include "diagnostic/json_writer.h"
#include "diagnostic/resource_json.h"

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
        case StopReason::kControlDeadlineMissed: return "control-deadline-missed";
        case StopReason::kInvalidCommand: return "invalid-motor-command";
        case StopReason::kWheelStall: return "rear-wheel-stall-release-command-to-reset";
        case StopReason::kEncoderFeedbackLost: return "rear-encoder-feedback-lost";
        case StopReason::kInvalidWheelControlConfig: return "invalid-rear-wheel-pid-config";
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

void append_resources_json(String& output, const ResourceTelemetry& resources) {
    char encoded[2048]{};
    diagnostic::BoundedJsonWriter writer(encoded, sizeof(encoded));
    resource_metrics::append_resource_json(writer, resources);
    output += writer.size() ? encoded : "null";
}

}  // namespace

void WifiTelemetryServer::begin(Print& log) {
    log_ = &log;
    next_link_report_ms_ = millis() + kLinkReportPeriodMs;
    configured_ = has_credentials();
    if (!configured_) {
        log_->println("Wi-Fi service disabled: set wifi_secrets.h before upload.");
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

void WifiTelemetryServer::service() {
    const uint32_t now_ms = millis();
    const bool network_connected = configured_ && WiFi.status() == WL_CONNECTED;
    const IPAddress current_ip = network_connected ? WiFi.localIP() : IPAddress();
    if (!network_status_initialized_ ||
        network_connected != last_network_connected_ ||
        (network_connected && current_ip != last_ip_)) {
        const String ip_text = network_connected ? current_ip.toString() : String();
        telemetry_.publish_wifi_status(network_connected, ip_text.c_str());
        network_status_initialized_ = true;
        last_network_connected_ = network_connected;
        last_ip_ = current_ip;
    }
    if (deadline_reached(now_ms, next_link_report_ms_)) {
        next_link_report_ms_ = now_ms + kLinkReportPeriodMs;
        if (!configured_) {
            log_->println("WiFi telemetry: disabled");
        } else if (network_connected) {
            log_->println("WiFi telemetry: connected");
        } else {
            log_->print("WiFi telemetry: waiting for network, status=");
            log_->println(static_cast<int>(WiFi.status()));
        }
    }
    if (!configured_) return;

    if (network_connected) {
        if (!connected_) announce_connection();
        start_http_server();
        server_.handleClient();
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
    log_->println("WiFi telemetry connected.");
    if (mdns_started_) {
        log_->println("WiFi telemetry: http://orc-k2.local/status");
    } else {
        log_->println("WiFi telemetry: use the IP in ORC K2 STATUS with /status");
    }
}

void WifiTelemetryServer::handle_healthz() {
    server_.sendHeader("Cache-Control", "no-store");
    server_.send(200, "application/json", "{\"ok\":true}");
}

void WifiTelemetryServer::handle_status() {
    const TelemetrySnapshot snapshot_ = telemetry_.read_snapshot(micros());
    const OdometryTelemetry& odom = snapshot_.odometry;
    String body;
    body.reserve(2300);
    body += F("{\"protocol\":");
    append_json_string(body, firmware_build::kProtocol);
    body += F(",\"firmware\":");
    append_json_string(body, firmware_build::kFirmware);
    body += F(",\"firmware_control_revision\":");
    body += String(firmware_build::kControlRevision);
    body += F(",\"source_revision\":");
    append_json_string(body, firmware_build::kSourceRevision);
    body += F(",\"source_dirty\":");
    body += firmware_build::kSourceDirty ? F("true") : F("false");
    body += F(",\"source_dirty_known\":");
    body += firmware_build::kSourceDirtyKnown ? F("true") : F("false");
    body += F(",\"build_environment\":");
    append_json_string(body, firmware_build::kBuildEnvironment);
    body += F(",\"source_fingerprint\":");
    append_json_string(body, firmware_build::kSourceFingerprint);
    body += F(",\"state\":");
    append_json_string(body, runtime_state_name(snapshot_.state));
    body += F(",\"fault\":");
    append_json_string(body, runtime_fault_name(snapshot_.fault));
    body += F(",\"stop_reason\":");
    append_json_string(body, stop_reason_name(snapshot_.stop_reason));
    body += F(",\"control\":{\"cycle_us\":");
    append_json_uint32(body, snapshot_.control_cycle_us);
    body += F(",\"max_cycle_us\":");
    append_json_uint32(body, snapshot_.control_max_cycle_us);
    body += F(",\"deadline_misses\":");
    append_json_uint32(body, snapshot_.control_deadline_misses);
    body += F(",\"snapshot_stale\":");
    body += snapshot_.stale ? F("true") : F("false");
    body += '}';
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
    // Existing dashboard schema; C++ names use control_watchdog throughout.
    body += F(",\"loop_task_watchdog\":");
    body += (snapshot_.control_watchdog_ready ? F("true") : F("false"));
    body += F("},\"ps4_drive\":");
    if (snapshot_.stale) {
        body += F("null");
    } else {
        const auto& ps4 = snapshot_.ps4_drive;
        body += F("{\"selected_source\":");
        append_json_string(body, snapshot_.remote.selected_source == ControlSource::Ps4
                                     ? "ps4" : "rviz");
        body += F(",\"input_active\":");
        body += snapshot_.ps4_active ? F("true") : F("false");
        body += F(",\"auto_locked\":");
        body += snapshot_.remote.auto_locked ? F("true") : F("false");
        body += F(",\"scan_fresh\":");
        body += ps4.scan_fresh ? F("true") : F("false");
        body += F(",\"outputs_safe\":");
        body += ps4.outputs_safe ? F("true") : F("false");
        body += F(",\"forced_stop\":");
        body += ps4.forced_stop ? F("true") : F("false");
        body += F(",\"waiting_neutral_after_stop\":");
        body += ps4.waiting_neutral_after_stop ? F("true") : F("false");
        body += F(",\"waiting_neutral_after_disconnect\":");
        body += ps4.waiting_neutral_after_disconnect ? F("true") : F("false");
        body += F(",\"eligible_at_selection\":");
        body += ps4.eligible_at_selection ? F("true") : F("false");
        body += F(",\"proximity_blocked\":");
        body += ps4.proximity_blocked ? F("true}") : F("false}");
    }
    body += F(",\"battery_v\":");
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
    body += '}';

    body += F(",\"active_control\":{\"source\":");
    if (snapshot_.ps4_connected) {
        append_json_string(body, "ps4");
        body += F(",\"vx\":");
        append_json_float(body, snapshot_.teleop.twist.vx, 4);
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

void WifiTelemetryServer::start_http_server() {
    if (http_started_) return;
    server_.begin();
    http_started_ = true;
}

void WifiTelemetryServer::handle_not_found() {
    const bool known = server_.uri() == "/status" || server_.uri() == "/healthz";
    server_.sendHeader("Allow", "GET");
    server_.send(known ? 405 : 404, "application/json",
                 "{\"error\":\"method or route not allowed\"}");
}

#endif  // ARDUINO
