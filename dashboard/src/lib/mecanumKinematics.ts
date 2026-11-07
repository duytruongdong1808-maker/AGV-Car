import type { Velocity } from "../types/telemetry";

export type WheelKey = "FL" | "FR" | "RL" | "RR";

/** Chassis geometry from config/robot/robot_params_real.yaml. */
export const MECANUM_GEOMETRY = {
  halfLengthM: 0.085,
  halfWidthM: 0.12,
  wheelRadiusM: 0.03,
} as const;

/**
 * Sign of vy in each wheel's inverse kinematics. It also gives the wheel's
 * traction direction in the robot frame: (forward 1, left sign).
 * Matches firmware lib/mecanum/mecanum.h, whose lateral terms are reversed
 * for this chassis after bench testing.
 */
export const WHEEL_LATERAL_SIGN: Record<WheelKey, 1 | -1> = {
  FL: 1,
  FR: -1,
  RL: -1,
  RR: 1,
};

const WHEEL_YAW_SIGN: Record<WheelKey, 1 | -1> = {
  FL: -1,
  FR: 1,
  RL: -1,
  RR: 1,
};

/** Wheel surface speeds [m/s] for a body twist, as firmware commands them. */
export function mecanumWheelSpeeds(
  velocity: Velocity,
  geometry = MECANUM_GEOMETRY,
): Record<WheelKey, number> {
  const scale = geometry.halfLengthM + geometry.halfWidthM;
  const speed = (wheel: WheelKey) =>
    velocity.vx +
    WHEEL_LATERAL_SIGN[wheel] * velocity.vy +
    WHEEL_YAW_SIGN[wheel] * scale * velocity.wz;
  return { FL: speed("FL"), FR: speed("FR"), RL: speed("RL"), RR: speed("RR") };
}
