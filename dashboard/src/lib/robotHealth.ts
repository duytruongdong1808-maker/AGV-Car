import type { RobotTelemetry } from "../types/telemetry";

/** `true` passes, `false` needs attention, `null` was not reported. */
export interface HealthCheck {
  label: string;
  ok: boolean | null;
}

export type HealthVerdict = "nominal" | "attention" | "incomplete";

export interface HealthSummary {
  verdict: HealthVerdict;
  checks: HealthCheck[];
  failing: string[];
  unknown: string[];
}

/** Firmware stop reasons that mean "idle, waiting for a command", not a fault. */
const IDLE_STOP_REASONS = new Set([
  "none/driving",
  "no-ps4-command",
  "ps4-command-timeout",
  "command-source-disconnected",
]);

function stopReasonOk(stopReason: string | null): boolean | null {
  if (stopReason === null) return null;
  return IDLE_STOP_REASONS.has(stopReason);
}

function esp32Checks(telemetry: RobotTelemetry): HealthCheck[] {
  const { hardware, state, fault } = telemetry;
  return [
    {
      label: "Robot state",
      ok: state === null ? null : state === "ready" || state === "driving",
    },
    { label: "Fault state", ok: fault === null ? null : fault === "none" },
    { label: "Stop reason", ok: stopReasonOk(telemetry.stopReason) },
    { label: "Heartbeat", ok: hardware.heartbeatAlive },
    { label: "Motor driver", ok: hardware.motorDriver },
    { label: "Driver I/O", ok: hardware.motorDriverIoOk },
    { label: "IMU", ok: hardware.imuReady },
    { label: "Gyro sample", ok: hardware.gyroSampleValid },
    { label: "Drive calibration", ok: telemetry.driveCalibrationReady },
    { label: "Odometry calibration", ok: telemetry.odometryCalibrationReady },
  ];
}

function rosChecks(telemetry: RobotTelemetry): HealthCheck[] {
  const health = telemetry.rosHealth;
  return [
    { label: "ROS inputs", ok: health.ros },
    { label: "Drive controller", ok: health.controller },
    { label: "Odometry", ok: health.odometry },
    { label: "LiDAR", ok: health.lidar },
    { label: "Localization", ok: health.localization },
  ];
}

/**
 * One health model for every view: "nominal" only when every check is
 * reported and passing; unreported checks never count as healthy.
 */
export function evaluateRobotHealth(telemetry: RobotTelemetry): HealthSummary {
  const checks =
    telemetry.source === "ros2" ? rosChecks(telemetry) : esp32Checks(telemetry);
  const failing = checks
    .filter((check) => check.ok === false)
    .map((check) => check.label);
  const unknown = checks
    .filter((check) => check.ok === null)
    .map((check) => check.label);
  return {
    verdict: failing.length
      ? "attention"
      : unknown.length
        ? "incomplete"
        : "nominal",
    checks,
    failing,
    unknown,
  };
}
