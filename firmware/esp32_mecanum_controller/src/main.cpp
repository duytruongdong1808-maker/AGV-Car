#ifdef ARDUINO

#include <Arduino.h>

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

FirmwareRuntime g_runtime(
    g_hardware, g_control_loop, g_odometry, g_mapper, g_gesture_lease,
    g_telemetry,
    g_calibration_store, Serial, orc_profile::hardware_map_is_valid(),
    kDiagnosticMode, orc_profile::kControlLoopFrequencyHz);

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(500);
    g_runtime.setup();
    g_wifi_telemetry.begin(Serial);
}

void loop() {
    g_runtime.loop();
    g_wifi_telemetry.update(g_runtime.latest_snapshot());
    g_wifi_telemetry.process_pending_gesture_commands();
}

#endif  // ARDUINO
