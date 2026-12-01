import { driveStopMessage, type DriveState } from "../lib/robotDrive";

export function DriveStatusLine({
  driveState,
  onOpenMap,
}: {
  driveState: DriveState | null;
  onOpenMap?: () => void;
}) {
  const linked = driveState?.linked === true;
  const stopReason = driveState?.stop_reason;

  return (
    <section
      className="drive-status-line glass"
      aria-label="Robot drive status"
    >
      <div className="drive-status-copy" role="status">
        <p>
          {linked ? "Linked" : "Link lost"}
          {driveState && (
            <>
              {" · "}
              {linked && driveState.armed ? "Armed" : "Disarmed"}
              {" · "}
              {driveState.drive_mode === "auto" ? "Auto" : "Manual"}
              {driveState.returning_home && " · Returning home"}
            </>
          )}
        </p>
        {stopReason && stopReason !== "none" && (
          <p>{driveStopMessage(stopReason) ?? stopReason}</p>
        )}
      </div>
      {onOpenMap && (
        <button className="button" type="button" onClick={onOpenMap}>
          Open Map
        </button>
      )}
    </section>
  );
}
