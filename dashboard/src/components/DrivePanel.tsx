import {
  useLayoutEffect,
  useRef,
  useState,
  type ComponentProps,
  type ReactNode,
} from "react";
import { formatValue } from "../lib/format";
import { buildMotionStrip } from "../lib/motionStrip";
import { AutoMappingPanel } from "./AutoMappingPanel";
import type { ExplorationState } from "../lib/exploration";
import {
  attachHoldToDrive,
  drivePad,
  driveStopMessage,
  stopCommands,
  type DriveCommand,
  type DriveState,
} from "../lib/robotDrive";
import type { Pose, RosSessionMode } from "../types/telemetry";
import type { OperatorSessionState } from "../types/telemetry";
import { MapLocationCard } from "./cards/MapLocationCard";

export function DrivePanel({
  driveState,
  onCommand,
  mapProps,
  tools,
  sessionMode,
  driveMode,
  explorationState,
  operatorSession,
}: {
  driveState: DriveState | null;
  onCommand: (command: DriveCommand) => Promise<string | null>;
  mapProps: ComponentProps<typeof MapLocationCard>;
  tools?: ReactNode;
  sessionMode?: RosSessionMode;
  driveMode?: DriveState["drive_mode"];
  explorationState?: ExplorationState | null;
  operatorSession: OperatorSessionState | null;
}) {
  const [error, setError] = useState<string | null>(null);
  const [pendingMode, setPendingMode] = useState<
    DriveState["drive_mode"] | null
  >(null);
  const [modeMismatch, setModeMismatch] = useState(false);
  const [stopping, setStopping] = useState(false);
  const [goal, setGoal] = useState<Pose | null>(null);
  const hold = useRef<ReturnType<typeof attachHoldToDrive> | null>(null);
  const simulation = sessionMode === "simulation";
  const ownsControl = operatorSession?.ownsControl === true;
  const linked = simulation
    ? mapProps.connection === "connected"
    : driveState?.linked === true;
  const armed = simulation ? linked : linked && driveState?.armed === true;
  const returning = !simulation && driveState?.returning_home === true;
  const mode = simulation
    ? driveMode ?? mapProps.telemetry?.driveMode ?? "manual"
    : driveState?.drive_mode ?? "manual";
  const canDrive =
    armed && ownsControl && !stopping && !returning && !pendingMode;
  const canHold = canDrive && mode === "manual";
  const autoUnlocked =
    !simulation && mode === "auto" && !driveState?.auto_locked;
  const stopReason = driveState?.stop_reason;
  const { speedMps } = buildMotionStrip(mapProps.telemetry, mapProps.source);

  useLayoutEffect(() => {
    setModeMismatch(false);
    if (!autoUnlocked) return;
    const timer = setTimeout(() => setModeMismatch(true), 500);
    return () => clearTimeout(timer);
  }, [autoUnlocked]);
  const canPickGoal =
    canDrive &&
    mode === "auto" &&
    mapProps.connection === "connected" &&
    !!mapProps.telemetry?.occupancyGrid &&
    !!mapProps.telemetry.pose &&
    !["running", "stopping", "paused"].includes(
      explorationState?.state ?? "idle",
    );

  useLayoutEffect(() => {
    if (!canPickGoal) setGoal(null);
  }, [canPickGoal]);

  useLayoutEffect(() => {
    if (!canHold) return;
    const controls = attachHoldToDrive(
      window,
      () => document.hasFocus(),
      (command) => {
        void onCommand(command);
      },
    );
    hold.current = controls;
    return () => {
      hold.current = null;
      controls.dispose();
    };
  }, [canHold, onCommand]);

  const run = async (...commands: DriveCommand[]) => {
    setError(null);
    const results = await Promise.all(
      commands.map((command) => onCommand(command)),
    );
    setError(
      results.find(
        (result, index) =>
          result &&
          !(
            commands[index]?.type === "cancel_navigation" &&
            commands.length > 1 &&
            result === "no active navigation goal"
          ),
      ) ?? null,
    );
  };
  const stop = (...commands: DriveCommand[]) => {
    setStopping(true);
    setGoal(null);
    hold.current?.release();
    void run(...commands);
  };

  const switchMode = async (nextMode: DriveState["drive_mode"]) => {
    hold.current?.release();
    setGoal(null);
    setPendingMode(nextMode);
    setStopping(false);
    try {
      await run({ type: "set_drive_mode", mode: nextMode });
    } finally {
      setPendingMode(null);
    }
  };

  return (
    <div className="map-workspace">
      <div
        className="drive-actions drive-safety glass"
        role="group"
        aria-label="Drive safety"
      >
        <button
          type="button"
          className="button drive-stop"
          disabled={!linked || !ownsControl}
          onClick={() =>
            stop(
              ...(simulation ? [{ type: "soft_stop" } as const] : stopCommands),
            )
          }
        >
          Stop
        </button>
        {operatorSession ? (
          <>
            <span role="status">
              {operatorSession.handoffPending
                ? "Safety handoff stopping robot"
                : ownsControl
                  ? "Dashboard owns operator control"
                  : operatorSession.ownerPresent
                    ? "Read-only · another operator owns control"
                    : "Read-only · claim control to operate"}
            </span>
            <button
              type="button"
              className="button"
              disabled={
                operatorSession.handoffPending ||
                (!ownsControl && (!linked || operatorSession.ownerPresent))
              }
              onClick={() =>
                void run({
                  type: ownsControl ? "release_operator" : "claim_operator",
                })
              }
            >
              {ownsControl ? "Release control" : "Claim control"}
            </button>
          </>
        ) : (
          <span role="status">Waiting for operator ownership state</span>
        )}
        {!simulation && (
          <>
            <button
              type="button"
              className="button"
              disabled={!linked || !ownsControl || armed || returning}
              onClick={() => {
                setStopping(false);
                void run({ type: "drive_arm" });
              }}
            >
              Arm
            </button>
            <button
              type="button"
              className="button"
              disabled={!armed || !ownsControl}
              onClick={() => stop({ type: "drive_disarm" })}
            >
              Disarm
            </button>
          </>
        )}
      </div>
      <div className="map-workspace-body">
        <div className="map-workspace-map">
          <MapLocationCard
            {...mapProps}
            home={driveState?.home}
            goal={canPickGoal ? goal : explorationState?.currentGoal ?? null}
            onPickGoal={canPickGoal ? setGoal : undefined}
          />
        </div>
        <aside className="map-workspace-controls" aria-label="Robot drive">
          <div className="drive-controls glass">
            <div
              className="drive-status-chips"
              role="group"
              aria-label="Drive status"
            >
              <span className={armed ? "tag tone-good" : "tag"}>
                {armed ? "Armed" : "Disarmed"}
              </span>
              <span className="tag">{mode === "auto" ? "Auto" : "Manual"}</span>
              <span className="tag">
                {speedMps === null
                  ? "Speed unavailable"
                  : formatValue(speedMps, { digits: 2, suffix: " m/s" })}
              </span>
            </div>
            <p role="status">
              {linked ? "Linked" : "Link lost"}
              {driveState?.lease_age_ms != null &&
                ` · Lease age ${driveState.lease_age_ms} ms`}
            </p>
            {!simulation && stopReason && stopReason !== "none" && (
              <p>{driveStopMessage(stopReason) ?? stopReason}</p>
            )}
            <div
              className="drive-actions drive-mode"
              role="group"
              aria-label="Drive mode"
              aria-busy={pendingMode !== null}
            >
              {(["manual", "auto"] as const).map((value) => (
                <button
                  key={value}
                  type="button"
                  className="button"
                  aria-pressed={mode === value}
                  disabled={
                    !linked ||
                    !ownsControl ||
                    !!pendingMode ||
                    mode === value ||
                    (value === "auto" && (!armed || returning))
                  }
                  onClick={() => void switchMode(value)}
                >
                  {value === "manual" ? "Manual" : "Auto"}
                </button>
              ))}
            </div>
            {!simulation && (
              <p role="status">
                {driveState?.auto_locked
                  ? "PS4 locked - press X to stop"
                  : "PS4 overrides dashboard driving"}
              </p>
            )}
            {mode === "manual" ? (
              <>
                <p>
                  Hold a button or W/A/S/D/Q/E · Max 0.35 m/s and 1.20 rad/s
                </p>
                <div
                  className="drive-actions drive-pad"
                  role="group"
                  aria-label="Hold to drive"
                >
                  {drivePad.map(({ key, label }) => (
                    <button
                      key={key}
                      type="button"
                      className="button"
                      disabled={!canHold}
                      onPointerDown={(event) => {
                        if (!event.isPrimary || event.button !== 0) return;
                        event.currentTarget.setPointerCapture(event.pointerId);
                        hold.current?.press(key);
                      }}
                      onPointerUp={() => hold.current?.release()}
                      onPointerCancel={() => hold.current?.release()}
                      onLostPointerCapture={() => hold.current?.release()}
                    >
                      {label} <kbd>{key.toUpperCase()}</kbd>
                    </button>
                  ))}
                </div>
              </>
            ) : (
              <div className="drive-actions map-goal-actions">
                {canPickGoal &&
                  (goal ? (
                    <>
                      <span role="status">
                        Goal at {goal.x.toFixed(2)}, {goal.y.toFixed(2)} m
                      </span>
                      <button
                        type="button"
                        className="button"
                        onClick={() => {
                          hold.current?.release();
                          setGoal(null);
                          void run({ type: "navigate_goal", ...goal });
                        }}
                      >
                        Confirm goal
                      </button>
                      <button
                        type="button"
                        className="button"
                        onClick={() => setGoal(null)}
                      >
                        Discard goal
                      </button>
                    </>
                  ) : (
                    <span>Click the map to select a Nav2 goal.</span>
                  ))}
                <button
                  type="button"
                  className="button"
                  disabled={!linked || !ownsControl}
                  onClick={() => void run({ type: "cancel_navigation" })}
                >
                  Cancel navigation
                </button>
              </div>
            )}
            {(mode === "auto" || returning) && (
              <div className="drive-actions">
                {!simulation && mode === "auto" && (
                  <button
                    type="button"
                    className="button"
                    disabled={!canDrive || !mapProps.telemetry?.pose}
                    onClick={() => void run({ type: "set_home" })}
                  >
                    Set home
                  </button>
                )}
                {returning ? (
                  <button
                    type="button"
                    className="button"
                    disabled={!linked || !ownsControl}
                    onClick={() => void run({ type: "cancel_return_home" })}
                  >
                    Cancel return home
                  </button>
                ) : !simulation && mode === "auto" ? (
                  <button
                    type="button"
                    className="button"
                    disabled={!canDrive || !driveState?.home}
                    onClick={() => {
                      hold.current?.release();
                      setGoal(null);
                      void run({ type: "return_home" });
                    }}
                  >
                    Return home
                  </button>
                ) : null}
              </div>
            )}
            {pendingMode && (
              <p role="status">
                Requesting {pendingMode === "auto" ? "Auto" : "Manual"}...
              </p>
            )}
            {modeMismatch && (
              <p className="drive-error" role="alert">
                Robot is not in Auto
              </p>
            )}
            {returning && (
              <p className="drive-returning" role="status">
                Returning home
              </p>
            )}
            {error && (
              <p className="drive-error" role="alert">
                {error}
              </p>
            )}
          </div>
          <fieldset
            className="dashboard-operator-tools"
            disabled={!ownsControl}
            aria-label="Operator tools"
          >
            {tools}
            {explorationState && (
              <AutoMappingPanel state={explorationState} onCommand={onCommand} />
            )}
          </fieldset>
        </aside>
      </div>
    </div>
  );
}
