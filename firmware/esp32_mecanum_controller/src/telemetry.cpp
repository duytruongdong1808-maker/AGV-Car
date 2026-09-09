#ifdef ARDUINO

#include "telemetry.h"

namespace {

const char* stop_reason_name(StopReason reason) {
    switch (reason) {
        case StopReason::kNone: return "none/driving";
        case StopReason::kNeverCommanded: return "no PS4 command yet";
        case StopReason::kCommandTimeout: return "PS4 command timeout";
        case StopReason::kAgentDisconnected: return "PS4 receiver disconnected";
        case StopReason::kHardwareNotMeasured: return "calibration required";
        case StopReason::kDiagnosticMode: return "diagnostic mode";
    }
    return "unknown";
}

void print_bool(Print& out, bool value) { out.print(value ? "yes" : "no"); }

}  // namespace

void TelemetryReporter::print(const TelemetrySnapshot& snapshot) const {
    const OdometryTelemetry& odom = snapshot.odometry;

    out_.print("[status] state=");
    out_.print(runtime_state_name(snapshot.state));
    out_.print(" fault=");
    out_.print(runtime_fault_name(snapshot.fault));
    out_.print(" stop=");
    out_.print(stop_reason_name(snapshot.stop_reason));
    out_.print(" drive_cal=");
    print_bool(out_, snapshot.drive_calibration_ready);
    out_.print(" odom=");
    out_.print(odometry_status_name(odom.status));
    out_.print(" ps4=");
    print_bool(out_, snapshot.ps4_connected);
    out_.print(" mdv2=");
    print_bool(out_, snapshot.motor_driver_ready);
    out_.print(" imu=");
    print_bool(out_, snapshot.imu_ready);
    out_.print(" heartbeat=");
    print_bool(out_, snapshot.heartbeat_alive);
    out_.print(" battery=");
    out_.print(snapshot.battery_v, 1);
    out_.println("V");

    out_.print("[teleop] dir=");
    out_.print(Ps4Mapper::direction_name(snapshot.teleop.direction));
    out_.print(" translation=");
    out_.print(snapshot.teleop.translation_speed_mps, 3);
    out_.print(" cmd=(");
    out_.print(snapshot.teleop.twist.vx, 3);
    out_.print(",");
    out_.print(snapshot.teleop.twist.vy, 3);
    out_.print(",");
    out_.print(snapshot.teleop.twist.wz, 3);
    out_.print(") duty=(");
    for (int i = 0; i < 4; ++i) {
        if (i != 0) out_.print(",");
        out_.print(snapshot.motor_duty[i], 3);
    }
    out_.println(")");

    out_.print("[sensors] E1 raw=");
    out_.print(odom.raw_e1_ticks);
    out_.print(" delta=");
    out_.print(static_cast<long long>(odom.raw_delta_e1_ticks));
    out_.print(" v=");
    out_.print(odom.rear_left_velocity_mps, 4);
    out_.print(" m/s | E2 raw=");
    out_.print(odom.raw_e2_ticks);
    out_.print(" delta=");
    out_.print(static_cast<long long>(odom.raw_delta_e2_ticks));
    out_.print(" v=");
    out_.print(odom.rear_right_velocity_mps, 4);
    out_.print(" m/s | gyro_z sensor=");
    out_.print(odom.gyro_z_sensor_radps, 5);
    out_.print(" canonical=");
    out_.print(odom.gyro_z_radps, 5);
    out_.print(" rad/s valid=");
    print_bool(out_, odom.gyro_sample_valid);
    out_.println();

    if (odom.valid) {
        out_.print("[odom] vx=");
        out_.print(odom.body_velocity.vx, 4);
        out_.print(" vy=");
        out_.print(odom.body_velocity.vy, 4);
        out_.print(" wz=");
        out_.print(odom.body_velocity.wz, 4);
        out_.print(" pose=(");
        out_.print(odom.pose.x, 4);
        out_.print(",");
        out_.print(odom.pose.y, 4);
        out_.print(",");
        out_.print(odom.pose.theta, 4);
        out_.println(")");
    } else {
        out_.println("[odom] invalid/not-ready; no pose is reported as valid");
    }
}

#endif  // ARDUINO
