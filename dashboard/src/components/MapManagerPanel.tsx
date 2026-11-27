import { useState, type FormEvent } from "react";
import type { InitialPoseEstimate, MapManagerState } from "../lib/mapManager";

export function MapManagerPanel({
  state,
  onLoadMap,
  onSetInitialPose,
}: {
  state: MapManagerState | null;
  onLoadMap: (name: string) => Promise<string | null>;
  onSetInitialPose: (pose: InitialPoseEstimate) => Promise<string | null>;
}) {
  const [selectedMap, setSelectedMap] = useState("");
  const [fields, setFields] = useState({
    x: "",
    y: "",
    yaw: "",
    sigma_x: "",
    sigma_y: "",
    sigma_yaw: "",
  });
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState<string | null>(null);
  const maps = state?.maps ?? [];
  const mapName = maps.some((map) => map.name === selectedMap)
    ? selectedMap
    : (maps[0]?.name ?? "");
  const selectedEntry = maps.find((map) => map.name === mapName);
  const numeric: InitialPoseEstimate = {
    x: Number(fields.x),
    y: Number(fields.y),
    yaw: Number(fields.yaw),
    sigma_x: Number(fields.sigma_x),
    sigma_y: Number(fields.sigma_y),
    sigma_yaw: Number(fields.sigma_yaw),
  };
  const validPose =
    Object.values(fields).every((value) => value.trim() !== "") &&
    Object.values(numeric).every(Number.isFinite) &&
    numeric.sigma_x > 0 &&
    numeric.sigma_y > 0 &&
    numeric.sigma_yaw > 0 &&
    [numeric.sigma_x, numeric.sigma_y, numeric.sigma_yaw].every((value) =>
      Number.isFinite(value * value) && value * value > 0,
    );

  const load = async () => {
    if (!mapName) return;
    setBusy(true);
    setMessage(null);
    try {
      const error = await onLoadMap(mapName);
      setMessage(error ?? `Loaded ${mapName}; set an initial pose before navigation.`);
    } catch (error) {
      setMessage(error instanceof Error ? error.message : "Map load failed");
    } finally {
      setBusy(false);
    }
  };

  const setInitialPose = async (event: FormEvent<HTMLFormElement>) => {
    event.preventDefault();
    if (!validPose) return;
    setBusy(true);
    setMessage(null);
    try {
      const error = await onSetInitialPose(numeric);
      setMessage(
        error ?? "Initial pose sent. Wait for localization, then set Home for this map.",
      );
    } catch (error) {
      setMessage(error instanceof Error ? error.message : "Initial pose was rejected");
    } finally {
      setBusy(false);
    }
  };

  return (
    <section className="lidar-motor glass map-manager" aria-label="Map manager">
      <h3>Map manager</h3>
      <p className="map-manager-mode">
        Mode: <strong>{state?.mode ?? "waiting for gateway"}</strong>
      </p>
      <label className="map-manager-field">
        Saved map
        <select
          value={mapName}
          onChange={(event) => setSelectedMap(event.target.value)}
          disabled={maps.length === 0 || busy}
        >
          {maps.length === 0 ? (
            <option value="">No saved maps</option>
          ) : (
            maps.map((map) => (
              <option key={map.name} value={map.name}>
                {map.name}
              </option>
            ))
          )}
        </select>
      </label>
      {selectedEntry && (
        <p className="map-manager-detail">
          Saved {selectedEntry.modifiedAt} · {selectedEntry.sizeBytes} bytes
        </p>
      )}
      {state?.loadedMap && (
        <p className="map-manager-detail">Loaded map: {state.loadedMap}</p>
      )}
      <button
        type="button"
        className="button"
        onClick={() => void load()}
        disabled={busy || !state?.canLoad || !mapName}
      >
        {state?.loadStatus === "loading" || busy ? "Working…" : "Load map"}
      </button>
      {state?.loadMessage && (
        <p className="map-manager-detail" role="status">{state.loadMessage}</p>
      )}
      {state?.loadReason && !state.canLoad && (
        <p className="map-manager-detail" role="status">{state.loadReason}</p>
      )}
      {state?.catalogError && (
        <p className="map-manager-detail" role="alert">{state.catalogError}</p>
      )}
      {state?.homeRequiresRevalidation && (
        <p className="map-manager-detail" role="status">
          This map changed. Set an initial pose, wait for fresh localization, then set Home again.
        </p>
      )}
      <form className="map-manager-pose" onSubmit={(event) => void setInitialPose(event)}>
        <h4>Initial pose</h4>
        <div className="map-manager-grid">
          {(
            [
              ["x", "X (m)"],
              ["y", "Y (m)"],
              ["yaw", "Yaw (rad)"],
              ["sigma_x", "σ X (m)"],
              ["sigma_y", "σ Y (m)"],
              ["sigma_yaw", "σ Yaw (rad)"],
            ] as const
          ).map(([key, label]) => (
            <label className="map-manager-field" key={key}>
              {label}
              <input
                type="number"
                step="any"
                value={fields[key]}
                onChange={(event) =>
                  setFields((current) => ({ ...current, [key]: event.target.value }))
                }
                required
              />
            </label>
          ))}
        </div>
        <button
          type="submit"
          className="button"
          disabled={busy || !state?.canSetInitialPose || !validPose}
        >
          Set initial pose
        </button>
        {state?.initialPoseReason && !state.canSetInitialPose && (
          <p className="map-manager-detail" role="status">{state.initialPoseReason}</p>
        )}
      </form>
      {message && <p className="map-manager-detail" role="status">{message}</p>}
      <p className="map-manager-detail">
        Switching Mapping and Localization requires stopping the robot and relaunching the
        existing bringup in the requested mode. Loading a map does not start navigation.
        Verify the chassis is physically stationary before map operations.
      </p>
    </section>
  );
}
