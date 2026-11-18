import { useLayoutEffect, useRef, useState, type ComponentProps } from "react";
import {
  attachHoldToDrive,
  drivePad,
  stopCommands,
  type DriveCommand,
  type DriveState,
} from "../lib/robotDrive";
import type { Pose } from "../types/telemetry";
import { MapLocationCard } from "./cards/MapLocationCard";

export function DrivePanel({
  driveState,
  onCommand,
  mapProps,
}: {
  driveState: DriveState | null;
  onCommand: (command: DriveCommand) => Promise<string | null>;
  mapProps: ComponentProps<typeof MapLocationCard>;
}) {
  const [error, setError] = useState<string | null>(null);
  const [stopping, setStopping] = useState(false);
  const [goal, setGoal] = useState<Pose | null>(null);
  const hold = useRef<ReturnType<typeof attachHoldToDrive> | null>(null);
  const linked = driveState?.linked === true;
  const armed = linked && driveState.armed;
  const returning = driveState?.returning_home === true;
  const canDrive = armed && !stopping && !returning;
  const canPickGoal =
    canDrive &&
    mapProps.connection === "connected" &&
    !!mapProps.telemetry?.occupancyGrid &&
    !!mapProps.telemetry.pose;

  useLayoutEffect(() => {
    if (!canPickGoal) setGoal(null);
  }, [canPickGoal]);

  useLayoutEffect(() => {
    if (!canDrive) return;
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
  }, [canDrive, onCommand]);

  const run = async (...commands: DriveCommand[]) => {
    setError(null);
    const results = await Promise.all(commands.map(onCommand));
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

  return (
    <>
      <section className="drive-panel glass" aria-label="Robot drive">
        <div className="drive-panel-header">
          <div>
            <h2>Robot drive</h2>
            <p role="status">
              {linked
                ? armed
                  ? "Linked · Armed"
                  : "Linked · Disarmed"
                : "Link lost"}
              {driveState?.lease_age_ms != null &&
                ` · Lease age ${driveState.lease_age_ms} ms`}
            </p>
            {driveState?.stop_reason && <p>{driveState.stop_reason}</p>}
          </div>
          <button
            type="button"
            className="button drive-stop"
            disabled={!linked}
            onClick={() => stop(...stopCommands)}
          >
            Stop
          </button>
        </div>
        {returning && (
          <p className="drive-returning" role="status">
            Returning home
          </p>
        )}
        <div className="drive-actions">
          <button
            type="button"
            className="button"
            disabled={!linked || armed || returning}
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
            disabled={!armed}
            onClick={() => stop({ type: "drive_disarm" })}
          >
            Disarm
          </button>
          <button
            type="button"
            className="button"
            disabled={!canDrive || !mapProps.telemetry?.pose}
            onClick={() => void run({ type: "set_home" })}
          >
            Set home
          </button>
          {returning ? (
            <button
              type="button"
              className="button"
              disabled={!linked}
              onClick={() => void run({ type: "cancel_return_home" })}
            >
              Cancel return home
            </button>
          ) : (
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
          )}
        </div>
        <p>Hold a button or W/A/S/D/Q/E · Max 0.10 m/s and 0.30 rad/s</p>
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
              disabled={!canDrive}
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
        {error && (
          <p className="drive-error" role="alert">
            {error}
          </p>
        )}
      </section>
      <MapLocationCard
        {...mapProps}
        home={driveState?.home}
        goal={canPickGoal ? goal : null}
        onPickGoal={canPickGoal ? setGoal : undefined}
        goalControls={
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
              disabled={!linked}
              onClick={() => void run({ type: "cancel_navigation" })}
            >
              Cancel navigation
            </button>
          </div>
        }
      />
    </>
  );
}
