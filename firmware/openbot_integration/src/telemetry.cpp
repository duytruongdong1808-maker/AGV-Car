#ifdef ARDUINO

#include "telemetry.h"

#include "openbot_config.h"

namespace {

const char* status_name(bool ready) { return ready ? "OK" : "MISSING"; }

const char* motion_name(const openbot_drive::WheelCommand& wheels) {
    if (wheels.front_left == 0 && wheels.front_right == 0 &&
        wheels.rear_left == 0 && wheels.rear_right == 0) {
        return "stop";
    }
    if (wheels.front_left < 0 && wheels.front_right > 0 &&
        wheels.rear_left < 0 && wheels.rear_right > 0) {
        return "turn-left";
    }
    if (wheels.front_left > 0 && wheels.front_right < 0 &&
        wheels.rear_left > 0 && wheels.rear_right < 0) {
        return "turn-right";
    }
    if (wheels.front_left > 0 && wheels.front_right > 0 &&
        wheels.rear_left > 0 && wheels.rear_right > 0) {
        return "forward";
    }
    if (wheels.front_left < 0 && wheels.front_right < 0 &&
        wheels.rear_left < 0 && wheels.rear_right < 0) {
        return "reverse";
    }
    return "mixed";
}

const char* stop_reason(const OpenBotTelemetrySnapshot& snapshot) {
    if (!snapshot.driver_ready) return "motor driver unavailable";
    if (snapshot.mode == OpenBotControlMode::kReceiver) {
        if (!snapshot.receiver_ready) return "receiver unavailable";
        if (!snapshot.controller_connected) return "controller disconnected";
    } else if (!snapshot.heartbeat_active) {
        return "phone heartbeat absent/expired";
    }
    return snapshot.motors_stopped ? "zero command" : "none/driving";
}

}  // namespace

void OpenBotTelemetryReporter::print(
    const OpenBotTelemetrySnapshot& snapshot) const {
    const bool openbot_mode = snapshot.mode == OpenBotControlMode::kOpenBot;
    const auto& w = snapshot.logical_wheels;

    // Every diagnostic line begins with '#', an unsupported OpenBot message
    // header. This keeps the same USB CDC port safe for the Android app.
    out_.println("#");
    out_.println("#========== ORC K2 / OPENBOT STATUS ==========");
    out_.print("#STATE     : ");
    out_.print(snapshot.driver_ready ? "ready" : "fault");
    out_.print(" | MODE: ");
    out_.print(openbot_mode ? "OPENBOT" : "RECEIVER");
    out_.print(" | STOP: ");
    out_.println(stop_reason(snapshot));

    out_.print("#HARDWARE  : MDV2=");
    out_.print(status_name(snapshot.driver_ready));
    out_.print(" | PS4_RECEIVER=");
    out_.print(status_name(snapshot.receiver_ready));
    out_.print(" | PS4=");
    out_.print(snapshot.controller_connected ? "CONNECTED" : "DISCONNECTED");
    out_.print(" | PS4_BYTES=");
    out_.print(snapshot.receiver_packet_bytes);
    out_.print(" | PS4_STATUS=0x");
    if (snapshot.receiver_status < 0x10) out_.print('0');
    out_.println(snapshot.receiver_status, HEX);

    out_.print("#LINK      : USB_CDC=ENABLED");
    out_.print(" | HEARTBEAT=");
    out_.print(snapshot.heartbeat_active ? "OK" : "WAITING");
    out_.print(" | age=");
    if (snapshot.heartbeat_active) {
        out_.print(snapshot.heartbeat_age_ms);
        out_.print(" ms");
    } else {
        out_.print("N/A");
    }
    out_.print(" | timeout=");
    out_.print(snapshot.heartbeat_timeout_ms);
    out_.println(" ms");

    out_.print("#BATTERY   : ");
    if (snapshot.driver_measurements_valid) {
        out_.print(snapshot.battery_v, 1);
        out_.print(" V");
        if (snapshot.battery_v < openbot_config::kVoltageMin) {
            out_.print(" (BELOW MIN; verify battery/driver reading)");
        }
        out_.println();
    } else {
        out_.println("UNAVAILABLE");
    }

    out_.print("#COMMAND   : ");
    out_.print(motion_name(w));
    out_.print(" | receiver(leftX,leftY)=(");
    out_.print(snapshot.receiver_left_x);
    out_.print(',');
    out_.print(snapshot.receiver_left_y);
    out_.print(") | phone(left,right)=(");
    out_.print(snapshot.phone_left);
    out_.print(',');
    out_.print(snapshot.phone_right);
    out_.println(")");

    out_.print("#WHEELS    : duty(logical FL,FR,RL,RR)=(");
    out_.print(w.front_left);
    out_.print(',');
    out_.print(w.front_right);
    out_.print(',');
    out_.print(w.rear_left);
    out_.print(',');
    out_.print(w.rear_right);
    out_.print(")% | driver(M1,M2,E1,E2)=(");
    out_.print(w.front_left * openbot_config::kFrontLeftDirection);
    out_.print(',');
    out_.print(w.front_right * openbot_config::kFrontRightDirection);
    out_.print(',');
    out_.print(w.rear_left * openbot_config::kRearLeftDirection);
    out_.print(',');
    out_.print(w.rear_right * openbot_config::kRearRightDirection);
    out_.println(")%");

    out_.print("#ENCODERS  : ");
    if (snapshot.driver_measurements_valid) {
        out_.print("E1 raw=");
        out_.print(snapshot.e1_raw);
        out_.print(" delta=");
        out_.print(snapshot.e1_delta);
        out_.print(" rpm=");
        out_.print(snapshot.e1_rpm, 1);
        out_.print(" | E2 raw=");
        out_.print(snapshot.e2_raw);
        out_.print(" delta=");
        out_.print(snapshot.e2_delta);
        out_.print(" rpm=");
        out_.println(snapshot.e2_rpm, 1);
    } else {
        out_.println("UNAVAILABLE (motor driver read failed)");
    }

    out_.println("#IMU/ODOM  : not initialized in OpenBot firmware");
    out_.print("#PROTOCOL  : fDIY:v:wb: | rx_ok=");
    out_.print(snapshot.valid_command_count);
    out_.print(" | rx_bad=");
    out_.print(snapshot.invalid_command_count);
    out_.print(" | uptime=");
    out_.print(snapshot.uptime_ms);
    out_.println(" ms");
    out_.println("#=============================================");
}

#endif  // ARDUINO
