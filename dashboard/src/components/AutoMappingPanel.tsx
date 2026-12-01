import { useState } from "react";
import type { ExplorationState } from "../lib/exploration";
import type { DriveCommand } from "../lib/robotDrive";
import { formatValue } from "../lib/format";

function elapsed(seconds: number): string {
  const total = Math.floor(seconds);
  const hours = Math.floor(total / 3_600);
  const minutes = Math.floor((total % 3_600) / 60);
  const rest = total % 60;
  return hours > 0
    ? `${hours}:${String(minutes).padStart(2, "0")}:${String(rest).padStart(2, "0")}`
    : `${minutes}:${String(rest).padStart(2, "0")}`;
}

const stateLabels: Record<ExplorationState["state"], string> = {
  idle: "Ready",
  running: "Exploring",
  stopping: "Stopping exploration",
  paused: "Paused",
  completed: "Mapping complete",
  blocked: "Exploration blocked",
  stopped: "Exploration stopped",
};

export function AutoMappingPanel({
  state,
  onCommand,
}: {
  state: ExplorationState;
  onCommand: (command: DriveCommand) => Promise<string | null>;
}) {
  const [error, setError] = useState<string | null>(null);
  const mapSaveDetail =
    state.mapSaveStatus === "not_requested"
      ? null
      : state.mapSaveStatus === "saving"
        ? "Saving occupancy map and SLAM pose graph…"
        : state.mapSaveStatus === "failed"
          ? `Automatic map save failed: ${state.mapSaveMessage ?? "unknown error"}`
          : (state.mapSaveMessage ?? "Map and pose graph saved");
  const returnHomeDetail =
    state.returnHomeStatus === "not_requested"
      ? null
      : state.returnHomeStatus === "planning"
        ? "Checking a known-safe path to Home…"
        : state.returnHomeStatus === "requesting"
          ? "Requesting Return Home…"
          : state.returnHomeStatus === "running"
            ? (state.returnHomeMessage ?? "Return Home mission running")
            : state.returnHomeStatus === "completed"
              ? (state.returnHomeMessage ?? "Return Home completed")
              : state.returnHomeStatus === "requested"
                ? (state.returnHomeMessage ?? "Return Home requested")
                : `Return Home ${state.returnHomeStatus}: ${state.returnHomeMessage ?? "not available"}`;
  const run = async (type: DriveCommand["type"]) => {
    setError(null);
    const result = await onCommand({ type } as DriveCommand);
    setError(result);
  };
  const canStop = state.state === "running" || state.state === "paused";
  const statusLabel =
    state.state === "running" && state.waitingForMap
      ? "Waiting for map update"
      : stateLabels[state.state];

  return (
    <section className="auto-mapping glass" aria-label="Auto Mapping">
      <div className="auto-mapping-heading">
        <h2>Auto Mapping</h2>
        <span
          className={`tag ${state.state === "running" ? "tone-good" : ""}`}
          role="status"
        >
          {statusLabel}
        </span>
      </div>
      <div
        className="auto-mapping-actions"
        role="group"
        aria-label="Mapping session"
      >
        <button
          type="button"
          className="button"
          disabled={!state.canStart}
          onClick={() => void run("start_exploration")}
        >
          Start
        </button>
        <button
          type="button"
          className="button"
          disabled={!state.canPause}
          onClick={() => void run("pause_exploration")}
        >
          Pause
        </button>
        <button
          type="button"
          className="button"
          disabled={!state.canResume}
          onClick={() => void run("resume_exploration")}
        >
          Resume
        </button>
        <button
          type="button"
          className="button"
          disabled={!canStop}
          onClick={() => void run("cancel_exploration")}
        >
          Stop mapping
        </button>
      </div>
      <dl className="auto-mapping-metrics">
        <div>
          <dt>Elapsed</dt>
          <dd>{elapsed(state.elapsedSeconds)}</dd>
        </div>
        <div>
          <dt>Goals attempted</dt>
          <dd>{state.attempts}</dd>
        </div>
        <div>
          <dt>Known free area</dt>
          <dd>
            {state.discoveredAreaM2 === null
              ? "Unavailable"
              : formatValue(state.discoveredAreaM2, {
                  digits: 2,
                  suffix: " m²",
                })}
          </dd>
        </div>
        <div>
          <dt>Reachable frontiers</dt>
          <dd>
            {state.remainingReachableFrontiers === null
              ? "Not reported"
              : state.remainingReachableFrontiers}
          </dd>
        </div>
      </dl>
      {state.currentGoal && (
        <p className="auto-mapping-detail" role="status">
          Current exploration goal: {state.currentGoal.x.toFixed(2)},{" "}
          {state.currentGoal.y.toFixed(2)} m
        </p>
      )}
      {state.reason && (
        <p className="auto-mapping-detail" role="status">
          {state.reason}
        </p>
      )}
      {mapSaveDetail && (
        <p className="auto-mapping-detail" role="status">
          {mapSaveDetail}
        </p>
      )}
      {returnHomeDetail && (
        <p className="auto-mapping-detail" role="status">
          {returnHomeDetail}
        </p>
      )}
      {!state.canStart && state.state === "idle" && (
        <p className="auto-mapping-detail" role="status">
          {state.readinessReason ??
            "Select Auto and wait for fresh map, LiDAR, odometry, TF and Nav2."}
        </p>
      )}
      {error && (
        <p className="drive-error" role="alert">
          {error}
        </p>
      )}
    </section>
  );
}
