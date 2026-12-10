#ifdef ARDUINO

#include "app/telemetry.h"

namespace {

const char* stop_reason_name(StopReason reason) {
    switch (reason) {
        case StopReason::kNone: return "none/driving";
        case StopReason::kNeverCommanded: return "no PS4 command yet";
        case StopReason::kCommandTimeout: return "PS4 command timeout";
        case StopReason::kAgentDisconnected: return "command source disconnected";
        case StopReason::kHardwareNotMeasured: return "calibration required";
        case StopReason::kDiagnosticMode: return "diagnostic mode";
        case StopReason::kMotorIoFailure: return "motor driver I/O failure";
        case StopReason::kControlDeadlineMissed: return "control deadline missed";
        case StopReason::kInvalidCommand: return "invalid motor command";
        case StopReason::kEncoderStartupStall: return "encoder startup stall";
    }
    return "unknown";
}

const char* status_name(bool value) { return value ? "OK" : "MISSING"; }

void print_battery(Print& out, float voltage) {
    out.print("BATTERY   : ");
    if (voltage <= 0.0f) {
        out.println("UNAVAILABLE (0.0 V)");
        return;
    }

    out.print(voltage, 1);
    out.println(" V");
}

void print_memory_pool(Print& out, const char* label,
                       const MemoryPoolUsage& memory) {
    out.print(label);
    out.print(" : ");
    if (!memory.available) {
        out.println("UNAVAILABLE");
        return;
    }

    out.print("used=");
    out.print(memory.used_bytes);
    out.print("/");
    out.print(memory.capacity_bytes);
    out.print(" B (");
    out.print(memory.used_percent);
    out.print("%) | static=");
    out.print(memory.static_bytes);
    out.print(" B | heap free=");
    out.print(memory.heap_free_bytes);
    out.print(" B | low=");
    out.print(memory.min_free_bytes);
    out.print(" B | largest block=");
    out.print(memory.largest_free_block_bytes);
    out.println(" B");
}

void print_resources(Print& out, const ResourceTelemetry& resources) {
    out.print("CPU       : ");
    for (int core = 0; core < 2; ++core) {
        if (core != 0) out.print(" | ");
        out.print("core");
        out.print(core);
        out.print("=");
        if (resources.cpu[core].valid) {
            out.print(resources.cpu[core].busy_percent);
            out.print("%");
        } else {
            out.print("N/A");
        }
    }
    if (resources.cpu_window_ms > 0) {
        out.print(" | window=");
        out.print(resources.cpu_window_ms);
        out.print(" ms");
    }
    out.println();

    print_memory_pool(out, "RAM INTERNAL", resources.internal_memory);
    print_memory_pool(out, "RAM PSRAM  ", resources.psram_memory);
    out.print("STACK MIN : ");
    for (unsigned index = 0; index < 3; ++index) {
        if (index) out.print(" | ");
        out.print(resource_metrics::kTaskNames[index]);
        out.print("=");
        if (resources.task_stacks[index].available)
            out.print(resources.task_stacks[index].minimum_free_bytes);
        else out.print("N/A");
    }
    out.println(" B");
    out.print("SERVICE MAX GAP us: USB=");
    if (resources.usb_service_gap.available) out.print(resources.usb_service_gap.maximum_us);
    else out.print("N/A");
    out.print(" | HTTP=");
    if (resources.wifi_service_gap.available) out.print(resources.wifi_service_gap.maximum_us);
    else out.print("N/A");
    out.println();
    out.print("LOG DROPS : full=");
    out.print(resources.output_queue_full_drops);
    out.print(" | oversized=");
    out.println(resources.output_oversized_line_drops);
}

}  // namespace

void TelemetryReporter::print(const TelemetrySnapshot& snapshot) const {
    const OdometryTelemetry& odom = snapshot.odometry;

    out_.println();
    out_.println("========== ORC K2 STATUS ==========");

    out_.print("STATE     : ");
    out_.print(runtime_state_name(snapshot.state));
    out_.print(" | FAULT: ");
    out_.print(runtime_fault_name(snapshot.fault));
    out_.print(" | STOP: ");
    out_.print(stop_reason_name(snapshot.stop_reason));
    out_.println();

    out_.print("CONTROL   : cycle=");
    out_.print(snapshot.control_cycle_us);
    out_.print(" us | max=");
    out_.print(snapshot.control_max_cycle_us);
    out_.print(" us | deadline misses=");
    out_.print(snapshot.control_deadline_misses);
    out_.print(" | snapshot=");
    out_.println(snapshot.stale ? "STALE" : "FRESH");

    out_.print("START ASSIST: state=");
    out_.print(encoder_start_assist_state_name(snapshot.encoder_start_assist_state));
    out_.print(" | duty floor=");
    out_.print(snapshot.encoder_start_assist_duty_floor, 3);
    out_.print(" | startup stall=");
    out_.println(snapshot.encoder_start_assist_stalled ? "YES" : "NO");

    out_.print("CALIBRATION: drive=");
    out_.print(snapshot.drive_calibration_ready ? "READY" : "REQUIRED");
    out_.print(" | odometry=");
    out_.print(odometry_status_name(odom.status));
    out_.println();

    out_.print("HARDWARE  : MDV2=");
    out_.print(status_name(snapshot.motor_driver_ready));
    out_.print(" | IMU=");
    out_.print(status_name(snapshot.imu_ready));
    out_.print(" | PS4_RECEIVER=");
    out_.print(status_name(snapshot.ps4_receiver_ready));
    out_.print(" | PS4=");
    out_.print(snapshot.ps4_connected ? "CONNECTED" : "DISCONNECTED");
    out_.print(" | PS4_BYTES=");
    out_.print(snapshot.ps4_packet_bytes);
    out_.print(" | PS4_STATUS=0x");
    if (snapshot.ps4_status_byte < 0x10) out_.print("0");
    out_.print(snapshot.ps4_status_byte, HEX);
    out_.print(" | PS4_DRIVE_GATE=");
    out_.print(ps4_drive_gate_name(snapshot.ps4_drive_gate));
    out_.print(" | HEARTBEAT=");
    out_.print(status_name(snapshot.heartbeat_alive));
    out_.print(" | CONTROL_WDT=");
    out_.println(status_name(snapshot.control_watchdog_ready));
    print_battery(out_, snapshot.battery_v);

    out_.print("COMMAND   : ");
    out_.print(Ps4Mapper::direction_name(snapshot.teleop.direction));
    out_.print(" | speed=");
    out_.print(snapshot.teleop.translation_speed_mps, 3);
    out_.print(" m/s | cmd(vx,vy,wz)=(");
    out_.print(snapshot.teleop.twist.vx, 3);
    out_.print(",");
    out_.print(snapshot.teleop.twist.vy, 3);
    out_.print(",");
    out_.print(snapshot.teleop.twist.wz, 3);
    out_.print(") [ROS REP-103] | duty(logical FL,FR,RL,RR)=(");
    for (int i = 0; i < 4; ++i) {
        if (i != 0) out_.print(",");
        out_.print(snapshot.motor_duty[i], 3);
    }
    out_.print(") | M3 conveyor=");
    out_.print(snapshot.conveyor_percent);
    out_.println("%");

    out_.print("ENCODERS  : E1 raw=");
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
    out_.print(" m/s\nIMU       : gyro_z raw=");
    out_.print(odom.gyro_z_sensor_radps, 5);
    out_.print(" rad/s | corrected=");
    out_.print(odom.gyro_z_radps, 5);
    out_.print(" rad/s | sample=");
    out_.print(odom.gyro_sample_valid ? "VALID" : "INVALID");
    out_.println();

    if (odom.valid) {
        out_.print("ODOMETRY  : VALID | velocity(vx,vy,wz)=(");
        out_.print(odom.body_velocity.vx, 4);
        out_.print(",");
        out_.print(odom.body_velocity.vy, 4);
        out_.print(",");
        out_.print(odom.body_velocity.wz, 4);
        out_.print(") | pose(x,y,yaw)=(");
        out_.print(odom.pose.x, 4);
        out_.print(",");
        out_.print(odom.pose.y, 4);
        out_.print(",");
        out_.print(odom.pose.theta, 4);
        out_.println(")");
    } else {
        out_.println("ODOMETRY  : NOT READY (no valid pose)");
    }

    print_resources(out_, snapshot.resources);

    out_.println("===================================");
}

#endif  // ARDUINO
