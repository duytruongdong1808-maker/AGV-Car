import { useState, type FormEvent } from "react";
import type {
  InitialPoseEstimate,
  MapAlignmentPose,
  MapManagerState,
} from "../lib/mapManager";

export function MapManagerPanel({
  state,
  onLoadMap,
  onPreviewMap,
  onExtendMap,
  onSetInitialPose,
}: {
  state: MapManagerState | null;
  onLoadMap: (name: string) => Promise<string | null>;
  onPreviewMap: (name: string) => Promise<string | null>;
  onExtendMap: (
    name: string,
    mapId: string,
    pose: MapAlignmentPose,
  ) => Promise<string | null>;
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
  const [alignmentFields, setAlignmentFields] = useState({ x: "", y: "", yaw: "" });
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
  const alignmentPose: MapAlignmentPose = {
    x: Number(alignmentFields.x),
    y: Number(alignmentFields.y),
    yaw: Number(alignmentFields.yaw),
  };
  const validAlignmentPose =
    Object.values(alignmentFields).every((value) => value.trim() !== "") &&
    Object.values(alignmentPose).every(Number.isFinite);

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

  const extend = async (event: FormEvent<HTMLFormElement>) => {
    event.preventDefault();
    const mapId = state?.previewMapId;
    if (
      !mapName || !validAlignmentPose || !mapId ||
      state?.previewMap !== mapName
    ) return;
    setBusy(true);
    setMessage(null);
    try {
      const error = await onExtendMap(mapName, mapId, alignmentPose);
      setMessage(error ?? `Extended ${mapName}; inspect the updated map before continuing.`);
    } catch (error) {
      setMessage(error instanceof Error ? error.message : "Map extension was rejected");
    } finally {
      setBusy(false);
    }
  };

  const preview = async () => {
    if (!mapName) return;
    setBusy(true);
    setMessage(null);
    try {
      const error = await onPreviewMap(mapName);
      setMessage(error ?? `Preview ready for ${mapName}.`);
    } catch (error) {
      setMessage(error instanceof Error ? error.message : "Map preview failed");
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
          onChange={(event) => {
            setSelectedMap(event.target.value);
            setAlignmentFields({ x: "", y: "", yaw: "" });
          }}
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
      {state?.mode === "mapping" && (
        <>
          <button
            type="button"
            className="button"
            onClick={() => void preview()}
            disabled={busy || !state.canPreview || !mapName}
          >
            {state.previewStatus === "verifying" || state.previewStatus === "loading" || busy
              ? "Loading preview…"
              : "Preview saved map"}
          </button>
          {state.previewMessage && (
            <p className="map-manager-detail" role="status">{state.previewMessage}</p>
          )}
          {state.previewReason && !state.canPreview && (
            <p className="map-manager-detail" role="status">{state.previewReason}</p>
          )}
        </>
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
      {state?.mode === "mapping" && (
        <form className="map-manager-pose" onSubmit={(event) => void extend(event)}>
          <h4>Extend Existing</h4>
          <p className="map-manager-detail">
            Preview the saved map, then use RViz’s Set Initial Pose tool to choose the
            robot position and yaw in the map frame.
          </p>
          <div className="map-manager-grid">
            {([ ["x", "X (m)"], ["y", "Y (m)"], ["yaw", "Yaw (rad)"] ] as const).map(
              ([key, label]) => (
                <label className="map-manager-field" key={key}>
                  {label}
                  <input
                    type="number"
                    step="any"
                    value={alignmentFields[key]}
                    onChange={(event) =>
                      setAlignmentFields((current) => ({
                        ...current,
                        [key]: event.target.value,
                      }))
                    }
                    required
                  />
                </label>
              ),
            )}
          </div>
          <button
            type="submit"
            className="button"
            disabled={
              busy || !state.canExtend || !mapName || !validAlignmentPose ||
              state.previewMap !== mapName || !state.previewMapId
            }
          >
            {state.extendStatus === "verifying" || state.extendStatus === "extending" || busy
              ? "Working…"
              : "Extend Existing"}
          </button>
          {state.extendMessage && (
            <p className="map-manager-detail" role="status">{state.extendMessage}</p>
          )}
          {state.extendReason && !state.canExtend && (
            <p className="map-manager-detail" role="status">{state.extendReason}</p>
          )}
        </form>
      )}
      {state?.catalogError && (
        <p className="map-manager-detail" role="alert">{state.catalogError}</p>
      )}
      {state?.homeRequiresRevalidation && (
        <p className="map-manager-detail" role="status">
          This map changed. Reconfirm localization and set Home again before Return Home.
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
