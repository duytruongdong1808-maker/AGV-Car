#ifdef ARDUINO

#include <Arduino.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "control_loop/control_loop.h"
#include "app/firmware_runtime.h"
#include "hardware_map.h"
#include "odometry/odometry.h"
#include "drivers/orc_hardware.h"
#include "app/telemetry.h"
#include "drivers/resource_monitor.h"
#include "teleop/ps4_mapper.h"
#if defined(ORC_USB_ONLY)
#if __has_include("drive_link_secrets.h")
#include "drive_link_secrets.h"
#endif
#ifndef ORC_DRIVE_LINK_SECRET
#define ORC_DRIVE_LINK_SECRET ""
#endif
#include "usb/usb_link_service.h"
#include "usb_link/lidar_endpoint.h"
#else
#include "net/wifi_telemetry.h"
#include "net/drive_link_service.h"
#include "console/bounded_line_output.h"
#endif
#include "app/task_channels.h"
#include "lidar_io/lidar_runtime.h"
#include "firmware_build.h"

namespace {

#if !defined(CONFIG_ESP_TASK_WDT) || !CONFIG_ESP_TASK_WDT
#error "The ESP32 task watchdog must be enabled for this firmware."
#endif
#if !defined(CONFIG_ESP_TASK_WDT_PANIC) || !CONFIG_ESP_TASK_WDT_PANIC
#error "The ESP32 task watchdog must panic on timeout for this firmware."
#endif
static_assert(CONFIG_ESP_TASK_WDT_TIMEOUT_S == 5,
              "Control task watchdog timeout must remain 5 seconds.");

// All application task configuration and startup live here.
constexpr BaseType_t kControlCore = 1;
constexpr UBaseType_t kControlPriority = 3;
constexpr uint32_t kControlStackBytes = 8192;
constexpr BaseType_t kUsbCore = 0;
#if !defined(ORC_USB_ONLY)
constexpr BaseType_t kWifiCore = 0;
#endif
// HWCDC allocates its USB interrupt in setup(). Runtime Serial writes must
// share that core so FIFO flushes cannot interrupt a cross-core ISR copy.
static_assert(ARDUINO_RUNNING_CORE == kUsbCore,
              "Arduino setup/USB initialization and the USB writer must share a core.");
constexpr UBaseType_t kUsbPriority = 2;
#if !defined(ORC_USB_ONLY)
constexpr UBaseType_t kWifiPriority = 1;
#endif
constexpr uint32_t kUsbStackBytes = 8192;
#if !defined(ORC_USB_ONLY)
constexpr uint32_t kWifiStackBytes = 8192;
constexpr UBaseType_t kOutputQueueDepth = 24;
constexpr uint32_t kTelemetryHeadroomBytes = 8192;
constexpr size_t kMaxQueuedLinesPerUsbPass = 4;
constexpr size_t kLidarFrameReserveBytes = 8192 + 256;
constexpr size_t kQueuedLogReserveBytes =
    kMaxQueuedLinesPerUsbPass * (queued_output::kMaxLineBytes + 1);
constexpr size_t kMinLogDrainHeadroomBytes =
    kLidarFrameReserveBytes + kQueuedLogReserveBytes;
#endif
constexpr uint32_t kControlPeriodMs = 1000u / orc_profile::kControlLoopFrequencyHz;
static_assert(1000u % orc_profile::kControlLoopFrequencyHz == 0);
static_assert(pdMS_TO_TICKS(kControlPeriodMs) > 0);
static_assert(pdMS_TO_TICKS(kControlPeriodMs) * portTICK_PERIOD_MS == kControlPeriodMs);

TaskHandle_t g_control_task = nullptr;
TaskHandle_t g_usb_task = nullptr;
#if !defined(ORC_USB_ONLY)
TaskHandle_t g_wifi_task = nullptr;
#endif
TaskStartRetry g_control_retry{1000};
TaskStartRetry g_usb_retry{1000};
#if !defined(ORC_USB_ONLY)
TaskStartRetry g_wifi_retry{1000};
#endif
std::atomic<bool> g_control_initialized{false};
#if !defined(ORC_USB_ONLY)
StaticQueue_t g_output_queue_storage;
uint8_t g_output_queue_bytes[kOutputQueueDepth * sizeof(queued_output::CompleteLine)];
#endif

OrcHardware g_hardware(Wire);
LidarChannels g_lidar_channels;
LidarRuntime g_lidar(g_hardware, g_lidar_channels);
MecanumKinematics g_kinematics(orc_profile::kMeasuredWheelBaseXM,
                                orc_profile::kMeasuredWheelBaseYM,
                                orc_profile::kMeasuredEffectiveWheelRadiusM);
Ps4Mapper g_mapper(Ps4MapperConfig{
    static_cast<float>(orc_profile::kTeleopDeadzonePercent),
    orc_profile::kTeleopMaxLinearMps,
    orc_profile::kTeleopMaxYawRadps,
    orc_profile::kTeleopTurnDirection,
});
const OdometryCalibration g_odometry_calibration{
    orc_profile::kMeasuredWheelBaseXM,
    orc_profile::kMeasuredWheelBaseYM,
    orc_profile::kMeasuredEffectiveWheelRadiusM,
    orc_profile::kMeasuredEncoderTicksPerWheelRev,
    orc_profile::kMeasuredE1EncoderPolarity,
    orc_profile::kMeasuredE2EncoderPolarity,
    orc_profile::kMeasuredGyroZPolarity,
    orc_profile::kMeasuredGyroZBiasRadps,
    orc_profile::kMeasuredGyroZBiasValid,
    orc_profile::kEncoderSafetyMaxWheelVelocityMps,
    orc_profile::kGyroSafetyMaxZRadps,
    orc_profile::kStandstillGyroCorrection,
};
Odometry g_odometry(g_odometry_calibration);
ControlLoop g_control_loop(g_hardware.motors(), g_kinematics,
                           orc_profile::kWheelDutyReferenceMps,
                           orc_profile::hardware_map_is_valid());
MemoryCalibrationStore g_calibration_store;
#if !defined(ORC_USB_ONLY)
TelemetryReporter g_telemetry(Serial);
queued_output::FreeRtosLineQueue g_output_queue;
queued_output::QueuePrint g_control_output(g_output_queue);
queued_output::QueuePrint g_wifi_output(g_output_queue);
queued_output::QueuePrint g_supervisor_output(g_output_queue);
queued_output::QueuePrint g_lidar_help_output(g_output_queue);
queued_output::QueuedSerialStream g_control_stream(Serial, g_control_output);
queued_output::PrintByteWriter g_serial_line_writer(Serial);
queued_output::BoundedLineDrainer g_output_drainer;
#endif
TelemetryMailbox<TaskCriticalSection> g_telemetry_mailbox;
RemoteChannel g_remote_channel;
#if !defined(ORC_USB_ONLY)
LidarTcpLink g_lidar_tcp;
LidarConsole g_lidar_console(g_lidar_channels, g_lidar_help_output,
                            g_telemetry_mailbox, g_lidar_tcp);
WifiTelemetryServer g_wifi_telemetry(g_telemetry_mailbox);
#endif
ResourceMonitor g_resource_monitor;
resource_metrics::ServiceGapMaximum g_usb_service_gap;
#if !defined(ORC_USB_ONLY)
resource_metrics::ServiceGapMaximum g_wifi_service_gap;
#endif

#if defined(ORC_USB_ONLY)
class DiscardStream final : public Stream {
public:
    size_t write(uint8_t) override { return 1; }
    size_t write(const uint8_t*, size_t size) override { return size; }
    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    void flush() override {}
};

class UsbCdcStream {
public:
    bool connected() const { return HWCDC::isConnected(); }
    size_t read(uint8_t* output, size_t capacity) {
        size_t count = 0;
        while (count < capacity && Serial.available() > 0) {
            const int value = Serial.read();
            if (value < 0) break;
            output[count++] = static_cast<uint8_t>(value);
        }
        return count;
    }
    size_t write(const uint8_t* data, size_t size) {
        const int available = Serial.availableForWrite();
        if (available <= 0) return 0;
        const size_t count = std::min({size, size_t(available), size_t(64)});
        return Serial.write(data, count);
    }
};

uint32_t usb_random_id() { return esp_random(); }
void usb_random_nonce(uint8_t* output, size_t size) { esp_fill_random(output, size); }
constexpr char kDriveSecret[] = ORC_DRIVE_LINK_SECRET;
UsbCdcStream g_usb_cdc;
DiscardStream g_discard_stream;
usb_link::UsbLinkService<UsbCdcStream, TaskCriticalSection> g_usb_link(
    g_usb_cdc, g_telemetry_mailbox, g_remote_channel, kDriveSecret,
    esp_random(), usb_random_id, usb_random_nonce, firmware_build::kFirmware,
    usb_link::kCapabilityDriveV4 | usb_link::kCapabilityStateInDrive |
        usb_link::kCapabilityScan | usb_link::kCapabilityHardware |
        usb_link::kCapabilityLidarControl,
    (orc_profile::hardware_map_is_valid() ? usb_link::kStatusHardwareProfileValid : 0u));
usb_link::LidarRequestSequence g_lidar_request_sequence;
uint32_t g_lidar_request_epoch = 0;
uint32_t g_usb_scan_epoch = 0;
uint32_t g_usb_lidar_status_due_ms = 0;
uint32_t g_usb_last_drive_session = 0;
bool g_usb_was_connected = false;
bool g_usb_pending_scan_valid = false;
bool g_usb_lidar_stop_pending = false;
LidarFrame g_usb_pending_scan{};
usb_link::ScanFragmenter g_usb_scan_fragmenter;
#endif

#if defined(ORC_DIAGNOSTIC_ONLY)
constexpr bool kDiagnosticMode = true;
#else
constexpr bool kDiagnosticMode = false;
#endif

#if defined(ORC_USB_ONLY)
constexpr uint32_t kLidarHeartbeatFreshMs = 50;
constexpr uint32_t kUsbLidarStatusPeriodMs = 50;

void reset_usb_scan_state();

void queue_lidar_result(uint64_t request_id, uint32_t generation,
                        usb_link::LidarResultPhase phase, bool accepted,
                        usb_link::LidarReason reason) {
    if (!request_id) return;
    uint8_t payload[usb_link::kLidarResultPayloadSize]{};
    const size_t size = usb_link::serialize_lidar_result(
        request_id, generation, phase, accepted, reason, payload);
    g_usb_link.enqueue_latest(usb_link::Channel::LidarResult, payload, size);
}

void usb_lidar_record(void*, const usb_link::Record& record, uint32_t) {
    if (record.channel != usb_link::Channel::LidarRequest) return;

    usb_link::LidarRequest request{};
    if (!usb_link::decode_lidar_request(record.payload, record.length, request)) {
        const uint64_t request_id = record.length >= 8
            ? usb_link::read_u64(record.payload) : 0;
        LidarStatus status{};
        const uint32_t generation = g_lidar_channels.status(status)
            ? status.generation : 0;
        queue_lidar_result(request_id, generation,
                           usb_link::LidarResultPhase::Received, false,
                           usb_link::LidarReason::InvalidCommand);
        return;
    }

    const uint32_t epoch = g_usb_link.epoch();
    if (g_lidar_request_epoch != epoch) {
        g_lidar_request_sequence.begin_epoch(epoch);
        g_lidar_request_epoch = epoch;
    }
    LidarStatus status{};
    const bool have_status = g_lidar_channels.status(status);
    const uint32_t generation = have_status ? status.generation : 0;
    const uint32_t drive_session = g_usb_link.drive_session();
    if (!g_lidar_request_sequence.accept(epoch, request.request_id)) {
        queue_lidar_result(request.request_id, generation,
                           usb_link::LidarResultPhase::Received, false,
                           usb_link::LidarReason::InvalidCommand);
        return;
    }

    usb_link::LidarReason admission = usb_link::lidar_request_admission(
        request, have_status, generation, have_status ? status.sample_us : 0,
        micros());
    if (request.action == usb_link::LidarAction::Start && !drive_session)
        admission = usb_link::LidarReason::Disconnected;
    if (request.action == usb_link::LidarAction::Start &&
        admission == usb_link::LidarReason::None) {
        const auto snapshot = g_telemetry_mailbox.read_snapshot(micros());
        const auto& v = snapshot.odometry.body_velocity;
        if (snapshot.stale || snapshot.remote.armed || snapshot.remote.motion_enabled ||
            snapshot.ps4_active || !snapshot.odometry.valid ||
            !(std::fabs(v.vx) <= 0.01f && std::fabs(v.vy) <= 0.01f &&
              std::fabs(v.wz) <= 0.01f) ||
            std::any_of(std::begin(snapshot.motor_duty), std::end(snapshot.motor_duty),
                        [](float duty) { return duty != 0.0f; })) {
            admission = usb_link::LidarReason::OwnerBusy;
        }
    }
    if (request.action == usb_link::LidarAction::Start &&
        g_usb_lidar_stop_pending)
        admission = usb_link::LidarReason::OwnerBusy;
    if (admission != usb_link::LidarReason::None) {
        queue_lidar_result(request.request_id, generation,
                           usb_link::LidarResultPhase::Received, false, admission);
        return;
    }

    const bench::Command command = usb_link::lidar_command(request);
    if (request.action == usb_link::LidarAction::Stop) {
        g_usb_lidar_stop_pending = true;
        reset_usb_scan_state();
        g_lidar_channels.clear_frames();
    }
    if (command.type == bench::CommandType::Invalid ||
        !g_lidar_channels.command(command, lidar::ControlSource::Usb,
                                  request.request_id, request.expected_generation,
                                  record.epoch, drive_session)) {
        queue_lidar_result(request.request_id, generation,
                           usb_link::LidarResultPhase::Received, false,
                           usb_link::LidarReason::OwnerBusy);
        return;
    }
    queue_lidar_result(request.request_id, generation,
                       usb_link::LidarResultPhase::Queued, true,
                       usb_link::LidarReason::None);
}

uint16_t lidar_millihz(float hz) {
    if (!std::isfinite(hz) || hz <= 0.0f) return 0;
    const float bounded = std::min(hz * 1000.0f, 65535.0f);
    return static_cast<uint16_t>(std::lround(bounded));
}

usb_link::LidarStatusPayload usb_lidar_status(const LidarStatus& source) {
    usb_link::LidarStatusPayload status{};
    status.request_id = source.request_id;
    status.generation = source.generation;
    if (std::strcmp(source.control_source, "ps4") == 0) status.owner = 1;
    else if (std::strcmp(source.control_source, "usb") == 0) status.owner = 2;
    else if (std::strcmp(source.control_source, "wifi") == 0) status.owner = 3;
    // This status is emitted only on a live USB session. UART feedback
    // becomes observable once the motor is running.
    status.flags |= usb_link::kLidarStatusConnected;
    if (source.feedback_fresh) status.flags |= usb_link::kLidarStatusFeedbackFresh;
    if (source.hardware_ready) status.flags |= usb_link::kLidarStatusHardwareReady;
    if (source.streaming) status.flags |= usb_link::kLidarStatusStreaming;
    if (source.pwm_ready) status.flags |= usb_link::kLidarStatusPwmReady;
    if (source.pwm_fault) status.flags |= usb_link::kLidarStatusPwmFault;
    status.motor_state = !source.active
        ? (usb_link::lidar_reason(source.reason) == usb_link::LidarReason::None ||
           usb_link::lidar_reason(source.reason) == usb_link::LidarReason::BootStop ? 0 : 3)
        : (source.feedback_fresh ? 2 : 1);
    status.target_millihz = lidar_millihz(source.target);
    status.speed_millihz = lidar_millihz(source.hz);
    status.sample_us = source.sample_us;
    status.reason = usb_link::lidar_reason(source.reason);
    return status;
}

void reset_usb_scan_state() {
    g_usb_scan_fragmenter.reset();
    g_usb_pending_scan_valid = false;
    g_usb_link.discard_latest(usb_link::Channel::Scan);
}

void service_usb_lidar(uint32_t now_ms) {
    const bool connected = g_usb_link.connected();

    LidarReply reply{};
    while (g_lidar_channels.reply(reply)) {
        if (reply.type == bench::CommandType::Stop && reply.ok &&
            reply.source == lidar::ControlSource::Usb &&
            reply.transport_epoch == g_usb_link.epoch() &&
            reply.drive_session == g_usb_link.drive_session())
            g_usb_lidar_stop_pending = false;
        if (!connected || reply.source != lidar::ControlSource::Usb ||
            !reply.request_id || reply.transport_epoch != g_usb_link.epoch() ||
            reply.drive_session != g_usb_link.drive_session())
            continue;
        queue_lidar_result(reply.request_id, reply.generation,
                           usb_link::LidarResultPhase::Acknowledged, reply.ok,
                           usb_link::lidar_reason(reply.reason));
    }

    if (static_cast<int32_t>(now_ms - g_usb_lidar_status_due_ms) >= 0) {
        const uint32_t lateness = now_ms - g_usb_lidar_status_due_ms;
        g_usb_lidar_status_due_ms +=
            (lateness / kUsbLidarStatusPeriodMs + 1) * kUsbLidarStatusPeriodMs;
        LidarStatus source{};
        if (connected && g_lidar_channels.status(source)) {
            const usb_link::LidarStatusPayload status = usb_lidar_status(source);
            uint8_t payload[usb_link::kLidarStatusPayloadSize]{};
            const size_t size = usb_link::serialize_lidar_status(status, payload);
            g_usb_link.enqueue_latest(usb_link::Channel::LidarStatus, payload, size);
        }
    }

    LidarStatus source{};
    const bool have_status = g_lidar_channels.status(source);
    if (g_usb_lidar_stop_pending && have_status && !source.active && !source.streaming)
        g_usb_lidar_stop_pending = false;
    const bool streaming = connected && !g_usb_lidar_stop_pending && have_status &&
        source.active && source.streaming &&
        source.stream_target == lidar::ControlSource::Usb;
    if (!streaming) {
        reset_usb_scan_state();
        g_lidar_channels.clear_frames();
        return;
    }

    LidarFrame incoming{};
    if (g_lidar_channels.frame(incoming)) {
        // Finish any already-started USB record, then skip the rest of the old
        // scan and begin the newest whole revolution at fragment zero.
        reset_usb_scan_state();
        g_usb_pending_scan = incoming;
        g_usb_pending_scan_valid = true;
    }
    if (!g_usb_scan_fragmenter.active() && g_usb_pending_scan_valid &&
        g_usb_link.can_schedule(usb_link::Channel::Scan)) {
        if (!g_usb_scan_fragmenter.begin(g_usb_pending_scan))
            g_usb_pending_scan_valid = false;
        else
            g_usb_pending_scan_valid = false;
    }
    if (g_usb_scan_fragmenter.active() &&
        g_usb_link.can_schedule(usb_link::Channel::Scan)) {
        uint8_t payload[usb_link::kMaxPayload]{};
        const size_t size = g_usb_scan_fragmenter.next(payload);
        if (size && !g_usb_link.enqueue_latest(usb_link::Channel::Scan, payload, size))
            reset_usb_scan_state();
    }
}

void stop_usb_owned_lidar() {
    LidarStatus status{};
    if (g_lidar_channels.status(status) &&
        (status.control_source == nullptr ||
         std::strcmp(status.control_source, "usb") == 0 ||
         status.stream_target == lidar::ControlSource::Usb)) {
        g_usb_lidar_stop_pending = true;
        g_lidar_channels.command(bench::Command{bench::CommandType::Stop, 0},
                                 lidar::ControlSource::Usb, 0, 0,
                                 g_usb_link.epoch(), g_usb_link.drive_session());
    }
    reset_usb_scan_state();
}
#endif

const char* reset_reason_name(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_UNKNOWN: return "unknown";
        case ESP_RST_POWERON: return "power-on";
        case ESP_RST_EXT: return "external";
        case ESP_RST_SW: return "software";
        case ESP_RST_PANIC: return "panic";
        case ESP_RST_INT_WDT: return "interrupt-watchdog";
        case ESP_RST_TASK_WDT: return "task-watchdog";
        case ESP_RST_WDT: return "watchdog";
        case ESP_RST_DEEPSLEEP: return "deep-sleep";
        case ESP_RST_BROWNOUT: return "brownout";
        case ESP_RST_SDIO: return "sdio";
    }
    return "unrecognized";
}

bool register_current_task_with_watchdog() {
    const esp_err_t status = esp_task_wdt_status(nullptr);
    if (status == ESP_OK) return true;
    if (status != ESP_ERR_NOT_FOUND) return false;
    return esp_task_wdt_add(nullptr) == ESP_OK;
}

struct StatusLedColor {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
};

StatusLedColor status_led_color(const TelemetrySnapshot& snapshot) {
    if (snapshot.state == RuntimeState::kDiagnostic) return {0, 0, 16};
    if (snapshot.fault == RuntimeFault::kMotorDriver ||
        snapshot.fault == RuntimeFault::kHeartbeatExpired ||
        snapshot.fault == RuntimeFault::kControlWatchdogUnavailable ||
        snapshot.fault == RuntimeFault::kControlDeadlineMissed) {
        return {16, 0, 0};
    }
    if (snapshot.state == RuntimeState::kCalibrationLocked ||
        snapshot.state == RuntimeState::kFaultDisconnected ||
        snapshot.fault == RuntimeFault::kImuUnavailable ||
        snapshot.fault == RuntimeFault::kOdometryDegraded) {
        return {16, 8, 0};
    }
    if (snapshot.state == RuntimeState::kDriving) return {0, 12, 12};
    return {0, 16, 0};
}

void update_status_led(const TelemetrySnapshot& snapshot) {
    static bool initialized = false;
    static StatusLedColor previous{};
    const StatusLedColor color = status_led_color(snapshot);
    if (initialized && color.red == previous.red &&
        color.green == previous.green && color.blue == previous.blue) {
        return;
    }
    neopixelWrite(PIN_NEOPIXEL, color.red, color.green, color.blue);
    previous = color;
    initialized = true;
}

FirmwareRuntime g_runtime(
    g_hardware, g_control_loop, g_odometry, g_mapper,
    g_telemetry_mailbox,
#if defined(ORC_USB_ONLY)
    g_calibration_store, g_discard_stream, orc_profile::hardware_map_is_valid(),
#else
    g_calibration_store, g_control_stream, orc_profile::hardware_map_is_valid(),
#endif
    kDiagnosticMode);

bool lidar_hardware_ready(const TelemetrySnapshot& snapshot) {
    // Drive calibration and PS4 availability intentionally do not gate scans.
    return !kDiagnosticMode && snapshot.motor_driver_ready &&
           snapshot.motor_driver_io_ok && snapshot.control_watchdog_ready &&
           snapshot.heartbeat_alive && snapshot.control_deadline_ok;
}

void control_task(void*) {
    bool watchdog_ready = register_current_task_with_watchdog();
    g_runtime.set_control_watchdog_ready(watchdog_ready);
    g_runtime.setup();
    g_lidar.begin(kDiagnosticMode);
    g_telemetry_mailbox.publish_control(g_runtime.latest_snapshot());
    g_control_initialized.store(true, std::memory_order_release);

    const TickType_t period = pdMS_TO_TICKS(kControlPeriodMs);
    TickType_t previous_wake = xTaskGetTickCount();
    while (true) {
        const bool wake_late =
            static_cast<TickType_t>(xTaskGetTickCount() - previous_wake) >= period;
        // The scan is from the previous LiDAR step in this same task.
        g_runtime.step(g_remote_channel, wake_late, &g_lidar.proximity());
        bool usb_heartbeat_fresh = false;
#if defined(ORC_USB_ONLY)
        usb_heartbeat_fresh = g_usb_link.authenticated_recent(
            millis(), kLidarHeartbeatFreshMs);
#endif
        bool usb_link_connected = false;
        uint32_t usb_link_epoch = 0;
        uint32_t usb_drive_session = 0;
#if defined(ORC_USB_ONLY)
        usb_link_connected = g_usb_link.transport_connected();
        usb_link_epoch = g_usb_link.transport_epoch();
        usb_drive_session = g_usb_link.drive_session();
#endif
        g_lidar.step(lidar_hardware_ready(g_runtime.latest_snapshot()) && !wake_late,
                     g_runtime.latest_hardware_sample(),
                     g_runtime.latest_snapshot().remote.auto_locked,
                     usb_heartbeat_fresh, usb_link_connected, usb_link_epoch,
                     usb_drive_session);
        // Stop on overrun before feeding the watchdog and publishing state.
        const TickType_t skipped = skip_missed_task_periods(
            previous_wake, xTaskGetTickCount(), period);
        g_runtime.finish_cycle(skipped);
        if (!lidar_hardware_ready(g_runtime.latest_snapshot()))
            g_lidar.emergency_stop("hardware_interlock");
        if (watchdog_ready && esp_task_wdt_reset() != ESP_OK) {
            watchdog_ready = false;
            g_runtime.watchdog_feed_failed();
            g_lidar.emergency_stop("control_watchdog_failure");
        }
        g_telemetry_mailbox.publish_control(g_runtime.latest_snapshot());
        // A failed stop transaction can take time too. Skip those deadlines.
        skip_missed_task_periods(previous_wake, xTaskGetTickCount(), period);
        vTaskDelayUntil(&previous_wake, period);
    }
}

void usb_task(void*) {
    // The USB task owns CDC RX and TX. The USB-only target has no text writer,
    // Wi-Fi task, TCP server or shared serial-line parser.
    g_resource_monitor.begin(millis());
#if defined(ORC_USB_ONLY)
    g_usb_link.set_record_handler(nullptr, usb_lidar_record);
    g_usb_lidar_status_due_ms = millis();
#endif
#if !defined(ORC_USB_ONLY)
    uint32_t last_status_ms = millis();
#endif
    while (true) {
        g_usb_service_gap.observe(micros());
#if !defined(ORC_USB_ONLY)
        g_resource_monitor.set_runtime_metrics(
            g_usb_service_gap.snapshot(), g_wifi_service_gap.snapshot(),
            resource_metrics::saturating_drop_sum(
                g_control_output.queue_full_drops(), g_wifi_output.queue_full_drops(),
                g_supervisor_output.queue_full_drops(), g_lidar_help_output.queue_full_drops()),
            resource_metrics::saturating_drop_sum(
                g_control_output.oversized_line_drops(), g_wifi_output.oversized_line_drops(),
                g_supervisor_output.oversized_line_drops(), g_lidar_help_output.oversized_line_drops()));
#else
        g_resource_monitor.set_runtime_metrics(g_usb_service_gap.snapshot(), {}, 0, 0);
#endif
        g_resource_monitor.update(millis());
        g_telemetry_mailbox.publish_resources(g_resource_monitor.telemetry());
#if defined(ORC_USB_ONLY)
        uint32_t caps_flags = orc_profile::hardware_map_is_valid()
            ? usb_link::kStatusHardwareProfileValid : 0u;
#if defined(ORC_DIAGNOSTIC_ONLY)
        caps_flags |= usb_link::kStatusDiagnosticOnly;
#endif
        const TelemetrySnapshot caps_snapshot =
            g_telemetry_mailbox.read_snapshot(micros());
        if (caps_snapshot.drive_calibration_ready)
            caps_flags |= usb_link::kStatusDriveCalibrationReady;
        g_usb_link.set_status_flags(caps_flags);
        g_usb_link.poll_rx(millis());
        const bool connected = g_usb_link.connected();
        const uint32_t epoch = connected ? g_usb_link.epoch() : 0;
        if (connected && epoch != g_usb_scan_epoch) {
            reset_usb_scan_state();
            g_lidar_request_sequence.begin_epoch(epoch);
            g_lidar_request_epoch = epoch;
            g_usb_scan_epoch = epoch;
        }
        if (g_usb_was_connected && !connected) {
            stop_usb_owned_lidar();
            g_lidar_request_sequence.begin_epoch(0);
            g_lidar_request_epoch = 0;
            g_usb_scan_epoch = 0;
        }
        if (connected && g_usb_last_drive_session &&
            g_usb_last_drive_session != g_usb_link.drive_session())
            stop_usb_owned_lidar();
        service_usb_lidar(millis());
        g_usb_was_connected = connected;
        g_usb_link.poll_tx(millis(), micros());
        if (connected && g_usb_last_drive_session &&
            g_usb_last_drive_session != g_usb_link.drive_session())
            stop_usb_owned_lidar();
        g_usb_last_drive_session = g_usb_link.drive_session();
#else
        const bool control_initialized =
            g_control_initialized.load(std::memory_order_acquire);
        bool lidar_streaming = false;
        if (control_initialized && !kDiagnosticMode) {
            // RX stays live when a prior human line needs another bounded TX
            // pass. Protocol TX waits until that line's newline is complete.
            g_lidar_console.poll_rx();
        }

        size_t drained_lines = 0;
        if (g_output_drainer.has_pending_line()) {
            drained_lines = g_output_drainer.drain(
                g_output_queue, g_serial_line_writer, 1);
        }

        if (control_initialized) {
            if (!kDiagnosticMode) {
                if (!g_output_drainer.has_pending_line())
                    g_lidar_console.poll_tx();
                LidarStatus lidar_status{};
                lidar_streaming = g_lidar_channels.status(lidar_status) &&
                                  lidar_status.active && lidar_status.streaming;
            }
            const TelemetrySnapshot snapshot =
                g_telemetry_mailbox.read_snapshot(micros());
            update_status_led(snapshot);
            const uint32_t now_ms = millis();
            if (!kDiagnosticMode && !lidar_streaming &&
                !g_output_drainer.has_pending_line() &&
                now_ms - last_status_ms >= 1000u &&
                Serial.availableForWrite() >= static_cast<int>(kTelemetryHeadroomBytes)) {
                last_status_ms = now_ms;
                g_telemetry.print(snapshot);
            }
        }

        // Reserve enough FIFO space for one maximum-size LiDAR scan plus the
        // largest permitted four-line log batch. USB command polling and frame
        // publication therefore retain priority even when the host is slow.
        if (!g_output_drainer.has_pending_line() &&
            drained_lines < kMaxQueuedLinesPerUsbPass &&
            Serial.availableForWrite() >=
            static_cast<int>(kMinLogDrainHeadroomBytes)) {
            g_output_drainer.drain(g_output_queue, g_serial_line_writer,
                                   kMaxQueuedLinesPerUsbPass - drained_lines);
        }
#endif
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

#if !defined(ORC_USB_ONLY)
void wifi_http_task(void*) {
    // Wi-Fi logs use a private line builder and never write HWCDC directly.
    while (!g_control_initialized.load(std::memory_order_acquire)) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    g_wifi_telemetry.begin(g_wifi_output);
    DriveLinkService drive_link(g_telemetry_mailbox, g_remote_channel, g_wifi_output);
    while (true) {
        g_wifi_service_gap.observe(micros());
        g_wifi_telemetry.service();
        drive_link.service();
        // Normal service yields to the higher-priority USB owner. handleClient
        // can still wait on a peer, but no USB or control operation shares it.
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
#endif

void start_tasks(uint32_t now_ms) {
    if (g_control_task == nullptr && g_control_retry.due(now_ms)) {
        const BaseType_t created = xTaskCreatePinnedToCore(
            control_task, resource_metrics::kTaskNames[0], kControlStackBytes, nullptr,
            kControlPriority, &g_control_task, kControlCore);
        if (created == pdPASS && g_control_task != nullptr) {
            g_control_retry.succeeded();
        } else {
            g_control_task = nullptr;
            g_control_retry.failed(now_ms);
#if !defined(ORC_USB_ONLY)
            g_supervisor_output.println(
                "Control task failed to start; outputs disabled, retry in 1 s.");
#endif
        }
    }
    if (g_usb_task == nullptr && g_usb_retry.due(now_ms)) {
        const BaseType_t created = xTaskCreatePinnedToCore(
            usb_task, resource_metrics::kTaskNames[1], kUsbStackBytes, nullptr,
            kUsbPriority, &g_usb_task, kUsbCore);
        if (created == pdPASS && g_usb_task != nullptr) {
            g_usb_retry.succeeded();
        } else {
            g_usb_task = nullptr;
            g_usb_retry.failed(now_ms);
#if !defined(ORC_USB_ONLY)
            g_supervisor_output.println("USB task failed to start; retry in 1 s.");
#endif
        }
    }
#if !defined(ORC_USB_ONLY)
    if (g_wifi_task == nullptr && g_wifi_retry.due(now_ms)) {
        const BaseType_t created = xTaskCreatePinnedToCore(
            wifi_http_task, resource_metrics::kTaskNames[2], kWifiStackBytes, nullptr,
            kWifiPriority, &g_wifi_task, kWifiCore);
        if (created == pdPASS && g_wifi_task != nullptr) {
            g_wifi_retry.succeeded();
        } else {
            g_wifi_task = nullptr;
            g_wifi_retry.failed(now_ms);
            g_supervisor_output.println("Wi-Fi task failed to start; retry in 1 s.");
        }
    }
#endif
}

}  // namespace

void configure_drive_tuning() {
    MotorFeedforward feedforward;
    feedforward.enabled = orc_profile::kMotorFeedforwardEnabled;
    for (int i = 0; i < 4; ++i) {
        feedforward.gain[i] = orc_profile::kMotorFeedforwardGain[i];
        feedforward.deadband[i] = orc_profile::kMotorFeedforwardDeadband[i];
    }
    g_control_loop.set_feedforward(feedforward);
    g_control_loop.set_yaw_rate_loop({orc_profile::kYawRateLoopEnabled,
                                      orc_profile::kYawRateKp, orc_profile::kYawRateKi,
                                      orc_profile::kYawRateKd,
                                      orc_profile::kYawRateMaxCorrectionRadps});
    g_control_loop.set_wheel_velocity_loop({
        orc_profile::kWheelVelocityLoopEnabled,
        orc_profile::kWheelVelocityKp,
        orc_profile::kWheelVelocityKi,
        orc_profile::kWheelVelocityKd,
        orc_profile::kWheelVelocityMaxCorrectionDuty,
        orc_profile::kWheelVelocityMaxDutySlewPerSecond,
        orc_profile::kWheelVelocityStallTimeoutUs,
        0.01f,
        0.005f,
        orc_profile::kWheelVelocityStartupDutyCap,
    });
}

void setup() {
    force_hub_motor_pins_low();
    configure_drive_tuning();
    g_lidar_channels.begin();
    Serial.setTxBufferSize(16384);
    Serial.begin(115200);
    Serial.setTxTimeoutMs(5);
    firmware_build::print_boot_identity(Serial);
    delay(500);
    const esp_reset_reason_t reset_reason = esp_reset_reason();
    Serial.print("ESP reset reason: ");
    Serial.print(reset_reason_name(reset_reason));
    Serial.print(" (");
    Serial.print(static_cast<int>(reset_reason));
    Serial.println(")");

#if !defined(ORC_USB_ONLY)
    const QueueHandle_t output_queue = xQueueCreateStatic(
        kOutputQueueDepth, sizeof(queued_output::CompleteLine),
        g_output_queue_bytes, &g_output_queue_storage);
    g_output_queue.configure(output_queue);
    if (output_queue == nullptr)
        Serial.println("Queued output unavailable; runtime logs will be dropped.");
#endif
    start_tasks(millis());
}

void loop() {
    // Arduino loopTask only supervises task startup; it never accesses I2C.
    start_tasks(millis());
    delay(100);
}

#endif  // ARDUINO
