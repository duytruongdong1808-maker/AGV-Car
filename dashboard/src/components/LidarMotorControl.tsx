import { useState } from "react";
import {
  lidarMotorView,
  type LidarMotorAction,
  type LidarMotorState,
} from "../lib/lidarMotor";

/** Start/stop the LiDAR from Overview so mapping needs no trip to the LiDAR tab. */
export function LidarMotorControl({
  state,
  onCommand,
}: {
  state: LidarMotorState;
  onCommand: (action: LidarMotorAction) => Promise<string | null>;
}) {
  const [busy, setBusy] = useState(false);
  const [commandError, setCommandError] = useState<string | null>(null);
  const view = lidarMotorView(state, busy);
  const error = commandError || view.error;

  const run = async () => {
    setBusy(true);
    setCommandError(await onCommand(view.action));
    setBusy(false);
  };

  return (
    <section className="lidar-motor glass" aria-label="LiDAR motor">
      <div className="lidar-motor-state">
        <span className="metric-label">LiDAR motor</span>
        <strong>{view.status}</strong>
        {error && (
          <span className="lidar-motor-error" role="alert">
            {error}
          </span>
        )}
      </div>
      <button
        type="button"
        className="button"
        onClick={() => void run()}
        disabled={view.disabled}
      >
        {view.button}
      </button>
      <p className="lidar-motor-note">
        Stops by itself a few seconds after this page closes, unless it was
        started from the PS4.
      </p>
    </section>
  );
}
