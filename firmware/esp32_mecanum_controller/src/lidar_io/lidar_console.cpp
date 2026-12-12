#ifdef ARDUINO
#include "lidar_io/lidar_runtime.h"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <esp_system.h>
#include "firmware_build.h"
#include "diagnostic/json_writer.h"
#include "diagnostic/resource_json.h"

namespace {
constexpr const char* kProtocol = "lds02rr-usb.v1";
const char* command_name(bench::CommandType type) {
    switch (type) {
        case bench::CommandType::Hello: return "hello";
        case bench::CommandType::Status: return "status";
        case bench::CommandType::Start: return "start";
        case bench::CommandType::Stop: return "stop";
        case bench::CommandType::SetTarget: return "target";
        case bench::CommandType::StreamRos: return "stream_ros";
        case bench::CommandType::StreamOff: return "stream_off";
        case bench::CommandType::Help: return "help";
        default: return "invalid";
    }
}
using JsonWriter = diagnostic::BoundedJsonWriter;
}

bool LidarConsole::send_usb(size_t length) {
    if (length == 0 || !Serial || Serial.availableForWrite() < static_cast<int>(length + 256)) {
        ++tx_dropped_;
        return false;
    }
    return Serial.write(reinterpret_cast<const uint8_t*>(output_), length) == length;
}
void LidarConsole::send_tcp(size_t length) {
    if (!tcp_.connected()) return;
    if (!tcp_.send_line(output_, length)) tcp_.count_drop();
}
size_t LidarConsole::format_reply(const LidarReply& reply) {
    const auto& s = reply.status;
    const bool hello = reply.type == bench::CommandType::Hello;
    const bool status = reply.type == bench::CommandType::Status;
    JsonWriter out(output_, sizeof(output_));
    out.append("{\"type\":\"%s\",\"protocol\":\"%s\",\"firmware\":\"%s\","
               "\"firmware_control_revision\":%d,\"source_revision\":\"%s\","
               "\"source_dirty\":%s,\"source_dirty_known\":%s,"
               "\"build_environment\":\"%s\",\"source_fingerprint\":\"%s\","
               "\"target_board\":\"ORC_K2\",\"lidar_model\":\"LDS02RR\","
               "\"boot_id\":%lu,\"motor\":\"%s\",\"command\":\"%s\",\"ok\":%s,"
               "\"rx_gpio\":%d,\"rx_gpio_level\":%s,"
               "\"pwm_gpio\":%d,\"dir_gpio\":%d,\"motor_port\":\"%s\",\"motor_driver\":\"TB6612FNG\","
               "\"uart_baud\":%lu,\"scan_slots\":360,\"range_unit\":\"mm\","
               "\"angle_mapping\":\"driver_callback_degrees\",\"invalid_range_mm\":0,"
               "\"motor_power_validated\":%s,\"motor_bench_override\":%s,"
               "\"control_source\":\"%s\","
               "\"max_duty\":%.6f,\"motor_control\":\"%s\",\"stop_reason\":\"%s\"",
               hello ? "hello" : status ? "status" : "ack", kProtocol,
               firmware_build::kFirmware, firmware_build::kControlRevision,
               firmware_build::kSourceRevision,
               firmware_build::kSourceDirty ? "true" : "false",
               firmware_build::kSourceDirtyKnown ? "true" : "false",
               firmware_build::kBuildEnvironment, firmware_build::kSourceFingerprint,
               static_cast<unsigned long>(s.boot_id), s.active ? "RUN" : "STOP",
               command_name(reply.type), reply.ok ? "true" : "false",
                orc_profile::kLidarRxPin, s.rx_gpio_level ? "true" : "false",
                orc_profile::kLidarPwmPin, orc_profile::kLidarDirPin,
                orc_profile::kLidarMotorPort,
               static_cast<unsigned long>(orc_profile::kLidarBaud),
               lidar::power_validated(orc_profile::kMeasuredLidarMaxDuty) ? "true" : "false",
               lidar::bench_override(orc_profile::kMeasuredLidarMaxDuty,
                                     orc_profile::kLidarMotorBenchOverride) ? "true" : "false",
               s.control_source,
               lidar::effective_max_duty(orc_profile::kMeasuredLidarMaxDuty,
                                         orc_profile::kLidarMotorBenchOverride),
               orc_profile::kLidarFixedFullDuty ? "fixed_full" : "pid",
               s.reason);
    out.append(",\"speed_duty_ceiling\":%.3f,\"startup_duty\":%.3f,\"startup_ramp_ms\":%lu",
               orc_profile::kLidarSpeedDutyCeiling, orc_profile::kLidarStartupDuty,
               static_cast<unsigned long>(orc_profile::kLidarStartupRampMs));
    out.append(",\"wifi_client\":%s,\"wifi_dropped\":%lu",
               tcp_.connected() ? "true" : "false",
               static_cast<unsigned long>(tcp_.dropped()));
    if (hello) {
        uint8_t mac[6]{};
        esp_read_mac(mac, ESP_MAC_WIFI_STA);
        out.append(",\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\"",
                   mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
    out.append(",\"motor_bus_required\":false,"
               "\"pwm_ready\":%s,\"pwm_fault\":%s,\"duty_raw\":%lu,"
               "\"target_hz\":%.3f,\"scan_hz\":%.3f,\"rpm\":%.1f,\"rx_bytes\":%lu,"
               "\"valid_packets\":%lu,\"measurement_packets\":%lu,"
               "\"zero_speed_packets\":%lu,"
               "\"valid_packet_bytes\":%lu,\"checksum_errors\":%lu,"
               "\"packet_invalid_data_readings\":%lu,\"packet_strength_warnings\":%lu,"
               "\"packet_zero_distances\":%lu,\"packet_usable_readings\":%lu,"
               "\"index_transitions\":%lu,"
               "\"index_invalid\":%lu,\"index_duplicates\":%lu,\"index_backwards\":%lu,"
               "\"scans\":%lu,\"ros_dropped\":%lu,\"pwm_hz\":%.1f,"
               "\"last_run_duty_raw\":%lu,\"last_run_pwm_hz\":%.1f",
               s.pwm_ready ? "true" : "false", s.pwm_fault ? "true" : "false",
               static_cast<unsigned long>(s.duty_raw), s.target, s.hz, s.hz * 60,
                static_cast<unsigned long>(s.rx_bytes),
                static_cast<unsigned long>(s.valid_packets),
               static_cast<unsigned long>(s.measurement_packets),
               static_cast<unsigned long>(s.zero_speed_packets),
               static_cast<unsigned long>(s.valid_packets * 22),
               static_cast<unsigned long>(s.checksum_errors),
               static_cast<unsigned long>(s.packet_invalid_data_readings),
               static_cast<unsigned long>(s.packet_strength_warnings),
               static_cast<unsigned long>(s.packet_zero_distances),
               static_cast<unsigned long>(s.packet_usable_readings),
               static_cast<unsigned long>(s.index_transitions),
               static_cast<unsigned long>(s.index_invalid),
               static_cast<unsigned long>(s.index_duplicates),
               static_cast<unsigned long>(s.index_backwards),
               static_cast<unsigned long>(s.scans),
               static_cast<unsigned long>(s.dropped + tx_dropped_), s.pwm_hz,
               static_cast<unsigned long>(s.last_run_duty_raw), s.last_run_pwm_hz);
    if (hello || status) {
        const TelemetrySnapshot system = telemetry_.read_snapshot(micros());
        out.append(",\"control_snapshot_stale\":%s,\"control_cycle_us\":%lu,"
                   "\"control_max_cycle_us\":%lu,\"control_deadline_misses\":%lu,\"resources\":",
                   system.stale ? "true" : "false",
                   static_cast<unsigned long>(system.control_cycle_us),
                   static_cast<unsigned long>(system.control_max_cycle_us),
                   static_cast<unsigned long>(system.control_deadline_misses));
        resource_metrics::append_resource_json(out, system.resources);
    }
    out.append("}\n");
    return out.size();
}
size_t LidarConsole::format_frame(const LidarFrame& frame, bool include_odometry) {
    const auto& f = frame.scan;
    JsonWriter out(output_, sizeof(output_));
    out.append("{\"type\":\"scan\",\"protocol\":\"%s\",\"firmware\":\"orc-lds02rr-8\","
               "\"target_board\":\"ORC_K2\",\"lidar_model\":\"LDS02RR\","
               "\"boot_id\":%lu,\"seq\":%lu,\"start_us\":%lu,\"end_us\":%lu,"
               "\"scan_time_us\":%lu,\"scan_hz\":%.3f,\"n\":360,\"range_unit\":\"mm\","
               "\"angle_mapping\":\"driver_callback_degrees\",\"invalid_range_mm\":0,"
               "\"packet_count\":%u,\"missing_packets\":%u,\"duplicate_packets\":%u,"
               "\"out_of_order_packets\":%u,\"checksum_errors\":%lu,\"valid_points\":%u,"
               "\"invalid_points\":%u,\"missing_points\":%u,\"coverage\":%.6f,"
               "\"dropped_scans\":%lu,\"ranges_mm\":[",
               kProtocol, static_cast<unsigned long>(frame.boot_id), static_cast<unsigned long>(f.seq),
               static_cast<unsigned long>(f.start_us), static_cast<unsigned long>(f.end_us),
               static_cast<unsigned long>(f.scan_time_us), f.scan_time_us ? 1e6 / f.scan_time_us : 0,
               f.packet_count, f.missing_packets, f.duplicate_packets, f.out_of_order_packets,
               static_cast<unsigned long>(f.checksum_errors), f.valid_points, f.invalid_points,
               f.missing_points, f.valid_points / 360.0,
               static_cast<unsigned long>(frame.dropped + tx_dropped_));
    for (size_t i = 0; i < 360; ++i) out.append(i ? ",%u" : "%u", f.ranges_mm[i]);
    out.append("],\"quality\":[");
    for (size_t i = 0; i < 360; ++i) out.append(i ? ",%u" : "%u", f.quality[i]);
    out.append("]");
    if (include_odometry) {
        const uint32_t now_us = micros();
        const auto snapshot = telemetry_.read_snapshot(now_us);
        const auto& odom = snapshot.odometry;
        if (std::isfinite(odom.pose.x) && std::isfinite(odom.pose.y) &&
            std::isfinite(odom.pose.theta) && std::isfinite(odom.body_velocity.vx) &&
            std::isfinite(odom.body_velocity.vy) && std::isfinite(odom.body_velocity.wz)) {
            out.append(",\"usb_odometry\":{\"sample_age_us\":%lu,"
                       "\"control\":{\"snapshot_stale\":%s},"
                       "\"calibration\":{\"odometry_ready\":%s},"
                       "\"odometry\":{\"status\":\"%s\",\"valid\":%s,"
                       "\"x\":%.6f,\"y\":%.6f,\"yaw\":%.6f,"
                       "\"vx\":%.6f,\"vy\":%.6f,\"wz\":%.6f}}",
                       static_cast<unsigned long>(now_us - snapshot.captured_at_us),
                       snapshot.stale ? "true" : "false",
                       snapshot.odometry_calibration_ready ? "true" : "false",
                       odometry_status_name(odom.status), odom.valid ? "true" : "false",
                       odom.pose.x, odom.pose.y, odom.pose.theta, odom.body_velocity.vx,
                       odom.body_velocity.vy, odom.body_velocity.wz);
        }
    }
    out.append("}\n");
    return out.size();
}
void LidarConsole::handle_line(LineInput& input, lidar::ControlSource source) {
    input.text[input.used] = '\0';
    bench::Command command;
    LidarReply rejected{};
    rejected.source = source;
    if (!input.overflow && bench::parseCommand(input.text, command) &&
        command.type != bench::CommandType::Probe &&
        command.type != bench::CommandType::StreamOn &&
        command.type != bench::CommandType::StreamRadar) {
        if (command.type == bench::CommandType::Help) {
            rejected.type = bench::CommandType::Help;
            rejected.ok = true;
            channels_.status(rejected.status);
            channels_.reply(static_cast<const LidarReply&>(rejected));
        } else if (!channels_.command(command, source)) {
            rejected.type = command.type;
            channels_.status(rejected.status);
            channels_.reply(static_cast<const LidarReply&>(rejected));
        }
    } else {
        channels_.status(rejected.status);
        channels_.reply(static_cast<const LidarReply&>(rejected));
    }
}
void LidarConsole::accept(LineInput& input, char c, lidar::ControlSource source) {
    if (c == '\r' || c == '\n') {
        if (input.used || input.overflow) handle_line(input, source);
        input.used = 0;
        input.overflow = false;
    } else if (c >= 32 && c <= 126) {
        if (input.used + 1 < sizeof(input.text)) input.text[input.used++] = c;
        else input.overflow = true;
    }
}
void LidarConsole::poll_rx() {
    for (unsigned i = 0; i < 128 && Serial.available(); ++i)
        accept(usb_input_, static_cast<char>(Serial.read()), lidar::ControlSource::Usb);
    tcp_.poll();
    // The motor keeps its owner and streaming stays on; only the client is gone.
    if (tcp_.take_disconnected()) tcp_input_ = LineInput{};
    for (unsigned i = 0; i < 128; ++i) {
        const int c = tcp_.read();
        if (c < 0) break;
        accept(tcp_input_, static_cast<char>(c), lidar::ControlSource::Wifi);
    }
}

void LidarConsole::poll_tx() {
    for (unsigned i = 0; i < 4 && channels_.peek_reply(reply_); ++i) {
        const bool to_usb = reply_.source != lidar::ControlSource::Wifi;
        const bool to_tcp = reply_.source != lidar::ControlSource::Usb;
        // A reply for the Wi-Fi host waits for its line slot, but only briefly:
        // it heads the shared queue, so a stalled link would otherwise block
        // every USB reply behind it.
        if (reply_.source == lidar::ControlSource::Wifi && tcp_.connected() && tcp_.busy()) {
            const uint32_t now = millis();
            if (!reply_waiting_) {
                reply_waiting_ = true;
                reply_wait_started_ = now;
            }
            if (now - reply_wait_started_ < kWifiReplyWaitMs) break;
            reply_waiting_ = false;
            channels_.reply(reply_);
            tcp_.count_drop();
            continue;
        }
        reply_waiting_ = false;
        channels_.reply(reply_);
        if (reply_.type == bench::CommandType::Help) {
            human_output_.println(
                "hello | status | ping | start | stop | target 5..6 | stream ros | stream off");
            continue;
        }
        const size_t length = format_reply(reply_);
        if (to_usb) send_usb(length);
        if (to_tcp) send_tcp(length);
    }
    if (channels_.frame(frame_)) {
        LidarStatus status;
        if (!channels_.status(status) || !status.active || !status.streaming) return;
        if (status.stream_target == lidar::ControlSource::Usb) {
            send_usb(format_frame(frame_, true));
        } else if (status.stream_target == lidar::ControlSource::Wifi && tcp_.connected()) {
            // Never queue more than one frame: drop this one while the link
            // is still sending the previous line. With no client, frames are
            // discarded until a reconnecting host asks for them again.
            if (!tcp_.busy()) send_tcp(format_frame(frame_));
            else tcp_.count_drop();
        }
    }
}
#endif
