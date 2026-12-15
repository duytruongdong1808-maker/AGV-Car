#pragma once
#ifdef ARDUINO

#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <LDS_LDS02RR.h>
#include "drivers/local_motor_pwm.h"
#include "drivers/orc_hardware.h"
#include "app/telemetry.h"
#include "lidar/packet_diagnostics.h"
#include "lidar/control_owner.h"
#if !defined(ORC_USB_ONLY)
#include "net/lidar_tcp_link.h"
#endif
#include "lidar/ros_scan.h"
#include "lidar/proximity_guard.h"

struct LidarStatus {
    uint64_t request_id = 0;
    uint32_t boot_id = 0, generation = 1, sample_us = 0, last_measurement_us = 0;
    uint32_t rx_bytes = 0;
    uint32_t valid_packets = 0, measurement_packets = 0, checksum_errors = 0;
    uint32_t zero_speed_packets = 0;
    uint32_t packet_invalid_data_readings = 0, packet_strength_warnings = 0;
    uint32_t packet_zero_distances = 0, packet_usable_readings = 0;
    uint32_t index_transitions = 0;
    uint32_t index_invalid = 0, index_duplicates = 0, index_backwards = 0;
    uint32_t scans = 0, dropped = 0, duty_raw = 0;
    uint32_t last_run_duty_raw = 0;
    float hz = 0, target = 5, pwm_hz = 0;
    float last_run_pwm_hz = 0;
    bool active = false, hardware_ready = false, pwm_ready = false;
    bool pwm_fault = false, streaming = false;
    bool feedback_fresh = false;
    bool rx_gpio_level = false;
    const char* control_source = "none";
    const char* reason = "boot_stop";
    // Link that enabled streaming; scan frames go only there.
    lidar::ControlSource stream_target = lidar::ControlSource::None;
};
struct LidarReply {
    bench::CommandType type = bench::CommandType::Invalid;
    bool ok = false;
    uint64_t request_id = 0;
    uint32_t transport_epoch = 0;
    uint32_t drive_session = 0;
    uint32_t generation = 0;
    const char* reason = "none";
    LidarStatus status{};
    // Which link sent the command; None/Ps4 replies go to every link.
    lidar::ControlSource source = lidar::ControlSource::None;
};
struct SourcedCommand {
    bench::Command command{};
    lidar::ControlSource source = lidar::ControlSource::Usb;
    uint64_t request_id = 0;
    uint32_t expected_generation = 0;
    uint32_t transport_epoch = 0;
    uint32_t drive_session = 0;
};
struct LidarStopRequest {
    bool requested = false;
    lidar::ControlSource source = lidar::ControlSource::Usb;
    uint64_t request_id = 0;
    uint32_t expected_generation = 0;
    uint32_t transport_epoch = 0;
    uint32_t drive_session = 0;
};
struct LidarFrame {
    RosScan::Frame scan{};
    uint32_t boot_id = 0, dropped = 0;
};

// Only the control task owns UART/PWM/decoder. The USB task owns Serial TX.
// Single-slot scan/status queues hold the latest whole value without heap use.
class LidarChannels {
public:
    void begin();
    bool command(const bench::Command& command, lidar::ControlSource source,
                 uint64_t request_id = 0, uint32_t expected_generation = 0,
                 uint32_t transport_epoch = 0, uint32_t drive_session = 0);
    bool receive(SourcedCommand& command) { return xQueueReceive(commands_, &command, 0) == pdTRUE; }
    LidarStopRequest take_stop_request();
    bool take_stop() { return take_stop_request().requested; }
    lidar::ControlSource stop_source() const {
        return static_cast<lidar::ControlSource>(stop_source_.load());
    }
    void clear_commands() { xQueueReset(commands_); }
    void reply(const LidarReply& reply) { xQueueSend(replies_, &reply, 0); }
    bool reply(LidarReply& reply) { return xQueueReceive(replies_, &reply, 0) == pdTRUE; }
    bool peek_reply(LidarReply& reply) { return xQueuePeek(replies_, &reply, 0) == pdTRUE; }
    void status(const LidarStatus& status) { xQueueOverwrite(status_, &status); }
    bool status(LidarStatus& status) { return xQueuePeek(status_, &status, 0) == pdTRUE; }
    bool frame_pending() const { return uxQueueMessagesWaiting(frames_) != 0; }
    void frame(const LidarFrame& frame) { xQueueOverwrite(frames_, &frame); }
    bool frame(LidarFrame& frame) { return xQueueReceive(frames_, &frame, 0) == pdTRUE; }
    void clear_frames() { xQueueReset(frames_); }
private:
    QueueHandle_t commands_ = nullptr, replies_ = nullptr, status_ = nullptr, frames_ = nullptr;
    StaticQueue_t command_info_{}, reply_info_{}, status_info_{}, frame_info_{};
    uint8_t command_bytes_[16 * sizeof(SourcedCommand)]{};
    uint8_t reply_bytes_[16 * sizeof(LidarReply)]{};
    uint8_t status_bytes_[sizeof(LidarStatus)]{};
    uint8_t frame_bytes_[sizeof(LidarFrame)]{};
    std::atomic<bool> stop_{false};
    std::atomic<uint8_t> stop_source_{static_cast<uint8_t>(lidar::ControlSource::Usb)};
    portMUX_TYPE stop_mux_ = portMUX_INITIALIZER_UNLOCKED;
    uint64_t stop_request_id_ = 0;
    uint32_t stop_expected_generation_ = 0;
    uint32_t stop_transport_epoch_ = 0, stop_drive_session_ = 0;
};

class LidarRuntime {
public:
    LidarRuntime(OrcHardware& hardware, LidarChannels& channels)
        : hardware_(hardware), pwm_(hardware.local_pwm()), channels_(channels), policy_(lidar::effective_max_duty(
              orc_profile::kMeasuredLidarMaxDuty, orc_profile::kLidarMotorBenchOverride)) {}
    void begin(bool diagnostic);
    void step(bool hardware_healthy, const OrcHardwareSample& sample, bool auto_locked,
              bool usb_heartbeat_fresh = false, bool usb_link_connected = false,
              uint32_t usb_link_epoch = 0, uint32_t usb_drive_session = 0);
    void emergency_stop(const char* reason);
    // Nearby obstacle points from the newest revolution, base frame.
    const proximity::Scan& proximity() const { return proximity_; }
private:
    static LidarRuntime* instance_;
    static int read_byte();
    static size_t write_bytes(const uint8_t*, size_t) { return 0; }  // RX-only
    static void motor(float value, LDS::lds_pin_t pin);
    static void packet(uint8_t* data, uint16_t length, bool);
    static void point(float angle, float distance, float quality, bool);
    static void error(LDS::result_t code, String);
    bool start(lidar::ControlSource source);
    void execute(const bench::Command& command, lidar::ControlSource source,
                 bool allow_start = true, uint64_t request_id = 0,
                 uint32_t expected_generation = 0,
                 uint32_t transport_epoch = 0, uint32_t drive_session = 0);
    void publish_status();
    bool setup_counter();
    void update_counter();
    OrcHardware& hardware_;
    LocalMotorPwm& pwm_;
    LidarChannels& channels_;
    lidar::Policy policy_;
    HardwareSerial uart_{1};
    LDS_LDS02RR decoder_;
    RosScan scan_;
    proximity::Scan proximity_{};
    uint32_t proximity_seq_ = 0;
    LidarFrame pending_{};
    LidarStatus status_{};
    lidar::PacketDiagnostics packet_diagnostics_{};
    lidar::PacketCallbackGate packet_gate_{};
    lidar::ControlSource control_source_ = lidar::ControlSource::None;
    uint32_t control_epoch_ = 0, control_drive_session_ = 0;
    lidar::CircleToggle circle_toggle_;
    uint16_t read_budget_ = 0;
    uint32_t stop_epoch_ = 0, next_sequence_ = 1, started_ = 0, counter_at_ = 0;
    uint32_t pwm_mode_since_ = 0;
    uint32_t partial_feedback_pending_ms_ = 0;
    LidarStatus published_status_{};
    float accepted_scan_hz_ = 0.0f;
    bool healthy_ = false, diagnostic_ = false, counter_ready_ = false;
    bool pwm_frequency_valid_ = false;
    bool status_published_ = false;
    lidar::PwmOutputMode pwm_output_mode_ = lidar::PwmOutputMode::Off;
};

#if !defined(ORC_USB_ONLY)
// Legacy serial diagnostic console used by s3_serial. The USB-only target
// routes typed records through UsbLinkService and never shares CDC text I/O.
class LidarConsole {
public:
    LidarConsole(LidarChannels& channels, Print& human_output,
                 const ITelemetrySource& telemetry, LidarTcpLink& tcp)
        : channels_(channels), human_output_(human_output), telemetry_(telemetry), tcp_(tcp) {}
    // Keep receive work responsive even while a prior complete output line is
    // being resumed; only poll_tx writes protocol JSON.
    void poll_rx();
    void poll_tx();
private:
    struct LineInput {
        char text[64]{};
        size_t used = 0;
        bool overflow = false;
    };
    void accept(LineInput& input, char c, lidar::ControlSource source);
    void handle_line(LineInput& input, lidar::ControlSource source);
    size_t format_reply(const LidarReply& reply);
    size_t format_frame(const LidarFrame& frame);
    bool send_usb(size_t length);
    void send_tcp(size_t length);
    LidarChannels& channels_;
    Print& human_output_;
    const ITelemetrySource& telemetry_;
    LidarTcpLink& tcp_;
    LineInput usb_input_{}, tcp_input_{};
    char output_[8192]{};
    uint32_t tx_dropped_ = 0;
    static constexpr uint32_t kWifiReplyWaitMs = 500;
    bool reply_waiting_ = false;
    uint32_t reply_wait_started_ = 0;
    LidarReply reply_{};
    LidarFrame frame_{};
};
#endif
#endif
