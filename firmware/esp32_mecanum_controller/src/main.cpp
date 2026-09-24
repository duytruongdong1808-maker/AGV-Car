#ifdef ARDUINO

#include <Arduino.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "control_loop/control_loop.h"
#include "firmware_runtime.h"
#include "hardware_map.h"
#include "odometry/odometry.h"
#include "orc_hardware.h"
#include "telemetry.h"
#include "teleop/gesture_lease.h"
#include "teleop/ps4_mapper.h"
#include "wifi_telemetry.h"

namespace {

#if !defined(CONFIG_ESP_TASK_WDT) || !CONFIG_ESP_TASK_WDT
#error "The ESP32 task watchdog must be enabled for this firmware."
#endif
#if !defined(CONFIG_ESP_TASK_WDT_PANIC) || !CONFIG_ESP_TASK_WDT_PANIC
#error "The ESP32 task watchdog must panic on timeout for this firmware."
#endif
static_assert(CONFIG_ESP_TASK_WDT_TIMEOUT_S == 5,
              "Loop task watchdog timeout must remain 5 seconds.");

constexpr uint32_t kLoopYieldMs = 1;
bool g_loop_task_watchdog_ready = false;

OrcHardware g_hardware(Wire);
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
WifiTelemetryServer g_wifi_telemetry(g_gesture_lease);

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
        snapshot.fault == RuntimeFault::kLoopWatchdogUnavailable) {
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
    kDiagnosticMode, orc_profile::kControlLoopFrequencyHz);

void feed_loop_task_watchdog() {
    if (!g_loop_task_watchdog_ready) return;
    if (esp_task_wdt_reset() == ESP_OK) return;

    g_loop_task_watchdog_ready = false;
    g_runtime.set_loop_watchdog_ready(false);
    g_hardware.stop_all();
    Serial.println("Loop task watchdog feed failed; drive locked.");
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(500);
    const esp_reset_reason_t reset_reason = esp_reset_reason();
    Serial.print("ESP reset reason: ");
    Serial.print(reset_reason_name(reset_reason));
    Serial.print(" (");
    Serial.print(static_cast<int>(reset_reason));
    Serial.println(")");

    g_loop_task_watchdog_ready = register_current_task_with_watchdog();
    g_runtime.set_loop_watchdog_ready(g_loop_task_watchdog_ready);
    Serial.print("Loop task watchdog registration: ");
    Serial.println(g_loop_task_watchdog_ready ? "ready" : "FAILED: drive locked");

    g_runtime.setup();
    g_wifi_telemetry.begin(Serial);
}

void loop() {
    g_runtime.loop();
    g_wifi_telemetry.update(g_runtime.latest_snapshot());
    g_wifi_telemetry.process_pending_gesture_commands();
    update_status_led(g_runtime.latest_snapshot());
    delay(kLoopYieldMs);
    feed_loop_task_watchdog();
}

#endif  // ARDUINO
