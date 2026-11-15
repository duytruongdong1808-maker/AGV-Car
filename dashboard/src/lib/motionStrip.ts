import type { DataSource, RobotTelemetry } from "../types/telemetry";
import { motionDisplayState, type MotionType } from "./format";

export interface MotionStripModel {
  label: string;
  motionType: MotionType | null;
  speedMps: number | null;
  headingDeg: number | null;
  turnRadS: number | null;
}

/**
 * The label follows the command when one is present; the numbers are always
 * measured, so a commanded velocity is never shown as actual motion.
 */
export function buildMotionStrip(
  telemetry: RobotTelemetry | null,
  source: DataSource,
): MotionStripModel {
  const velocity = telemetry?.velocity ?? null;
  const pose = telemetry?.pose ?? null;
  const motion = telemetry?.command ?? velocity;
  const motionType: MotionType = telemetry?.command ? "commanded" : "measured";
  return {
    label: motionDisplayState(motion, source, motionType).label,
    motionType: motion ? motionType : null,
    speedMps: velocity ? Math.hypot(velocity.vx, velocity.vy) : null,
    headingDeg: pose ? (pose.yaw * 180) / Math.PI : null,
    turnRadS: velocity ? velocity.wz : null,
  };
}
