#ifdef ARDUINO

#include <Arduino.h>
#include <atomic>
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
#include "net/wifi_telemetry.h"
#include "net/drive_link_service.h"
#include "app/task_channels.h"
#include "lidar_io/lidar_runtime.h"
#include "console/bounded_line_output.h"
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
constexpr BaseType_t kWifiCore = 0;
// HWCDC allocates its USB interrupt in setup(). Runtime Serial writes must
// share that core so FIFO flushes cannot interrupt a cross-core ISR copy.
static_assert(ARDUINO_RUNNING_CORE == kUsbCore,
              "Arduino setup/USB initialization and the USB writer must share a core.");
constexpr UBaseType_t kUsbPriority = 2;
constexpr UBaseType_t kWifiPriority = 1;
constexpr uint32_t kUsbStackBytes = 8192;
constexpr uint32_t kWifiStackBytes = 8192;
constexpr UBaseType_t kOutputQueueDepth = 24;
constexpr uint32_t kControlPeriodMs = 1000u / orc_profile::kControlLoopFrequencyHz;
constexpr uint32_t kTelemetryHeadroomBytes = 8192;
constexpr size_t kMaxQueuedLinesPerUsbPass = 4;
constexpr size_t kLidarFrameReserveBytes = 8192 + 256;
constexpr size_t kQueuedLogReserveBytes =
    kMaxQueuedLinesPerUsbPass * (queued_output::kMaxLineBytes + 1);
constexpr size_t kMinLogDrainHeadroomBytes =
    kLidarFrameReserveBytes + kQueuedLogReserveBytes;
static_assert(1000u % orc_profile::kControlLoopFrequencyHz == 0);
static_assert(pdMS_TO_TICKS(kControlPeriodMs) > 0);
static_assert(pdMS_TO_TICKS(kControlPeriodMs) * portTICK_PERIOD_MS == kControlPeriodMs);

TaskHandle_t g_control_task = nullptr;
TaskHandle_t g_usb_task = nullptr;
TaskHandle_t g_wifi_task = nullptr;
TaskStartRetry g_control_retry{1000};
TaskStartRetry g_usb_retry{1000};
TaskStartRetry g_wifi_retry{1000};
std::atomic<bool> g_control_initialized{false};
StaticQueue_t g_output_queue_storage;
uint8_t g_output_queue_bytes[kOutputQueueDepth * sizeof(queued_output::CompleteLine)];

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
TelemetryReporter g_telemetry(Serial);
queued_output::FreeRtosLineQueue g_output_queue;
queued_output::QueuePrint g_control_output(g_output_queue);
queued_output::QueuePrint g_wifi_output(g_output_queue);
queued_output::QueuePrint g_supervisor_output(g_output_queue);
queued_output::QueuePrint g_lidar_help_output(g_output_queue);
queued_output::QueuedSerialStream g_control_stream(Serial, g_control_output);
queued_output::PrintByteWriter g_serial_line_writer(Serial);
queued_output::BoundedLineDrainer g_output_drainer;
TelemetryMailbox<TaskCriticalSection> g_telemetry_mailbox;
RemoteChannel g_remote_channel;
LidarTcpLink g_lidar_tcp;
LidarConsole g_lidar_console(g_lidar_channels, g_lidar_help_output,
                            g_telemetry_mailbox, g_lidar_tcp);
WifiTelemetryServer g_wifi_telemetry(g_telemetry_mailbox);
ResourceMonitor g_resource_monitor;
resource_metrics::ServiceGapMaximum g_usb_service_gap;
resource_metrics::ServiceGapMaximum g_wifi_service_gap;

#if defined(ORC_DIAGNOSTIC_ONLY)
constexpr bool kDiagnosticMode = true;
#else
constexpr bool kDiagnosticMode = false;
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
    g_calibration_store, g_control_stream, orc_profile::hardware_map_is_valid(),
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
        g_lidar.step(lidar_hardware_ready(g_runtime.latest_snapshot()) && !wake_late,
                     g_runtime.latest_hardware_sample(),
                     g_runtime.latest_snapshot().remote.auto_locked);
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
    // This is the sole runtime Serial writer. Slow HTTP parsing runs at lower
    // priority in a separate task so a client cannot delay USB/LiDAR service.
    g_resource_monitor.begin(millis());
    uint32_t last_status_ms = millis();
    while (true) {
        g_usb_service_gap.observe(micros());
        g_resource_monitor.set_runtime_metrics(
            g_usb_service_gap.snapshot(), g_wifi_service_gap.snapshot(),
            resource_metrics::saturating_drop_sum(
                g_control_output.queue_full_drops(), g_wifi_output.queue_full_drops(),
                g_supervisor_output.queue_full_drops(), g_lidar_help_output.queue_full_drops()),
            resource_metrics::saturating_drop_sum(
                g_control_output.oversized_line_drops(), g_wifi_output.oversized_line_drops(),
                g_supervisor_output.oversized_line_drops(), g_lidar_help_output.oversized_line_drops()));
        g_resource_monitor.update(millis());
        g_telemetry_mailbox.publish_resources(g_resource_monitor.telemetry());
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
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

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
            g_supervisor_output.println(
                "Control task failed to start; outputs disabled, retry in 1 s.");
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
            g_supervisor_output.println("USB task failed to start; retry in 1 s.");
        }
    }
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
        0.5f,  // Keep the existing rear nonzero duty fall rate.
        {{orc_profile::kFrontLeftPwmRisePerSecond, orc_profile::kFrontRightPwmRisePerSecond,
          orc_profile::kRearLeftPwmRisePerSecond, orc_profile::kRearRightPwmRisePerSecond}},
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

    const QueueHandle_t output_queue = xQueueCreateStatic(
        kOutputQueueDepth, sizeof(queued_output::CompleteLine),
        g_output_queue_bytes, &g_output_queue_storage);
    g_output_queue.configure(output_queue);
    if (output_queue == nullptr)
        Serial.println("Queued output unavailable; runtime logs will be dropped.");
    start_tasks(millis());
}

void loop() {
    // Arduino loopTask only supervises task startup; it never accesses I2C.
    start_tasks(millis());
    delay(100);
}

#endif  // ARDUINO
