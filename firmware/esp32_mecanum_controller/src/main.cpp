#ifdef ARDUINO

#include <Arduino.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "control_loop/control_loop.h"
#include "firmware_runtime.h"
#include "hardware_map.h"
#include "odometry/odometry.h"
#include "orc_hardware.h"
#include "telemetry.h"
#include "resource_monitor.h"
#include "teleop/gesture_lease.h"
#include "teleop/ps4_mapper.h"
#include "wifi_telemetry.h"
#include "task_channels.h"
#include "lidar_runtime.h"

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
constexpr BaseType_t kCommunicationsCore = 0;
// HWCDC allocates its USB interrupt in setup(). Runtime Serial writes must
// share that core so FIFO flushes cannot interrupt a cross-core ISR copy.
static_assert(ARDUINO_RUNNING_CORE == kCommunicationsCore,
              "Arduino setup/USB initialization and communications must share a core.");
constexpr UBaseType_t kCommunicationsPriority = 1;
constexpr uint32_t kCommunicationsStackBytes = 8192;
constexpr uint32_t kControlPeriodMs = 1000u / orc_profile::kControlLoopFrequencyHz;
static_assert(1000u % orc_profile::kControlLoopFrequencyHz == 0);
static_assert(pdMS_TO_TICKS(kControlPeriodMs) > 0);
static_assert(pdMS_TO_TICKS(kControlPeriodMs) * portTICK_PERIOD_MS == kControlPeriodMs);

TaskHandle_t g_control_task = nullptr;
TaskHandle_t g_communications_task = nullptr;
TaskStartRetry g_control_retry{1000};
TaskStartRetry g_communications_retry{1000};
std::atomic<bool> g_control_initialized{false};
StaticQueue_t g_gesture_queue_storage;
uint8_t g_gesture_queue_bytes[IGestureEventSource::kCapacity * sizeof(GestureEvent)];

OrcHardware g_hardware(Wire);
LidarChannels g_lidar_channels;
LidarRuntime g_lidar(g_hardware, g_lidar_channels);
LidarConsole g_lidar_console(g_lidar_channels);
MecanumKinematics g_kinematics(orc_profile::kMeasuredWheelBaseXM,
                                orc_profile::kMeasuredWheelBaseYM,
                                orc_profile::kMeasuredEffectiveWheelRadiusM);
Ps4Mapper g_mapper(Ps4MapperConfig{
    static_cast<float>(orc_profile::kTeleopDeadzonePercent),
    orc_profile::kTeleopMaxLinearMps,
    orc_profile::kTeleopMaxYawRadps,
    orc_profile::kTeleopTurnDirection,
});
GestureLease g_gesture_lease;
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
};
Odometry g_odometry(g_odometry_calibration);
ControlLoop g_control_loop(g_hardware.motors(), g_kinematics,
                           orc_profile::kTeleopMaxLinearMps,
                           orc_profile::hardware_map_is_valid());
MemoryCalibrationStore g_calibration_store;
TelemetryReporter g_telemetry(Serial);
FreeRtosGestureQueue g_gesture_queue_backend;
GestureCommandQueue<FreeRtosGestureQueue> g_gesture_commands(g_gesture_queue_backend);
TelemetryMailbox<TaskCriticalSection> g_telemetry_mailbox;
WifiTelemetryServer g_wifi_telemetry(g_gesture_commands, g_telemetry_mailbox);
ResourceMonitor g_resource_monitor;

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
    if (snapshot.gesture_camera_mode) return {8, 0, 16};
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
    g_hardware, g_control_loop, g_odometry, g_mapper, g_gesture_lease,
    g_telemetry,
    g_calibration_store, Serial, orc_profile::hardware_map_is_valid(),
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
        g_runtime.step(g_gesture_commands, wake_late);
        g_lidar.step(lidar_hardware_ready(g_runtime.latest_snapshot()) && !wake_late,
                     g_runtime.latest_hardware_sample());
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

void communications_task(void*) {
    // Boot diagnostics finish before this task starts printing to Serial.
    while (!g_control_initialized.load(std::memory_order_acquire)) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    g_resource_monitor.begin(millis());
    g_wifi_telemetry.begin(Serial);
    uint32_t last_status_ms = millis();
    while (true) {
        g_resource_monitor.update(millis());
        g_telemetry_mailbox.publish_resources(g_resource_monitor.telemetry());
        g_wifi_telemetry.service();
        if (!kDiagnosticMode) g_lidar_console.poll();
        const TelemetrySnapshot snapshot = g_telemetry_mailbox.read_snapshot(micros());
        update_status_led(snapshot);
        const uint32_t now_ms = millis();
        if (!kDiagnosticMode && now_ms - last_status_ms >= 1000u) {
            last_status_ms = now_ms;
            g_telemetry.print(snapshot);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void start_tasks(uint32_t now_ms) {
    if (g_control_task == nullptr && g_control_retry.due(now_ms)) {
        const BaseType_t created = xTaskCreatePinnedToCore(
            control_task, "orc_control", kControlStackBytes, nullptr,
            kControlPriority, &g_control_task, kControlCore);
        if (created == pdPASS && g_control_task != nullptr) {
            g_control_retry.succeeded();
        } else {
            g_control_task = nullptr;
            g_control_retry.failed(now_ms);
            Serial.println("Control task failed to start; outputs disabled, retry in 1 s.");
        }
    }
    if (g_communications_task == nullptr && g_communications_retry.due(now_ms)) {
        const BaseType_t created = xTaskCreatePinnedToCore(
            communications_task, "orc_wifi_http", kCommunicationsStackBytes,
            nullptr, kCommunicationsPriority, &g_communications_task,
            kCommunicationsCore);
        if (created == pdPASS && g_communications_task != nullptr) {
            g_communications_retry.succeeded();
        } else {
            g_communications_task = nullptr;
            g_communications_retry.failed(now_ms);
            Serial.println("Communications task failed to start; retry in 1 s.");
        }
    }
}

}  // namespace

void setup() {
    force_hub_motor_pins_low();
    g_lidar_channels.begin();
    Serial.setTxBufferSize(16384);
    Serial.begin(115200);
    delay(500);
    const esp_reset_reason_t reset_reason = esp_reset_reason();
    Serial.print("ESP reset reason: ");
    Serial.print(reset_reason_name(reset_reason));
    Serial.print(" (");
    Serial.print(static_cast<int>(reset_reason));
    Serial.println(")");

    const QueueHandle_t queue = xQueueCreateStatic(
        IGestureEventSource::kCapacity, sizeof(GestureEvent),
        g_gesture_queue_bytes, &g_gesture_queue_storage);
    g_gesture_queue_backend.configure(queue);
    if (queue == nullptr) Serial.println("Gesture queue unavailable; gesture disabled.");
    start_tasks(millis());
}

void loop() {
    // Arduino loopTask only supervises task startup; it never accesses I2C.
    start_tasks(millis());
    delay(100);
}

#endif  // ARDUINO
