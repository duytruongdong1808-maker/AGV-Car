import { useState } from "react";

export function SaveMapButton({
  onSaveMap,
}: {
  onSaveMap: () => Promise<string | null>;
}) {
  const [busy, setBusy] = useState(false);
  const [result, setResult] = useState<string | null>();

  const save = async () => {
    setBusy(true);
    setResult(undefined);
    setResult(await onSaveMap());
    setBusy(false);
  };

  return (
    <section className="lidar-motor glass" aria-label="Map saving">
      <div className="lidar-motor-state">
        <span role="status">{result === null ? "Map saved" : ""}</span>
        {result && (
          <span className="lidar-motor-error" role="alert">
            {result}
          </span>
        )}
      </div>
      <button
        type="button"
        className="button"
        onClick={() => void save()}
        disabled={busy}
      >
        {busy ? "Saving map…" : "Save map"}
      </button>
    </section>
  );
}
