import type {
  DataSource,
  MemoryPoolResourceUsage,
  RobotTelemetry,
} from "../../types/telemetry";
import { DISPLAY_LOCALE } from "../../lib/format";
import { DataList, DataRow, Metric, MetricGrid, Panel, type Tone } from "../ui";

function resourceBytes(value: number | null | undefined): string {
  return value === null || value === undefined
    ? "N/A"
    : `${value.toLocaleString(DISPLAY_LOCALE)} B`;
}

function loadTone(percent: number | null): Tone | undefined {
  if (percent === null) return undefined;
  if (percent >= 90) return "bad";
  if (percent >= 75) return "warn";
  return undefined;
}

function MemoryUsageCard({
  label,
  memory,
}: {
  label: string;
  memory: MemoryPoolResourceUsage | null;
}) {
  const percent = memory?.usedPct ?? null;
  const percentLabel = percent === null ? "N/A" : `${percent}%`;
  const tone = loadTone(percent);
  return (
    <article className={`resource-memory${tone ? ` tone-${tone}` : ""}`}>
      <div className="resource-meter-heading">
        <span>{label}</span>
        <strong>{percentLabel}</strong>
      </div>
      <div
        className="meter-track"
        role="progressbar"
        aria-label={`${label} memory used`}
        aria-valuemin={0}
        aria-valuemax={100}
        aria-valuenow={percent ?? undefined}
        aria-valuetext={percentLabel}
      >
        <span
          className={percent === null ? "is-unknown" : ""}
          style={percent === null ? undefined : { width: `${percent}%` }}
        />
      </div>
      {memory ? (
        <DataList>
          <DataRow
            label="Used / app capacity"
            value={`${resourceBytes(memory.usedBytes)} / ${resourceBytes(memory.capacityBytes)}`}
          />
          <DataRow
            label="Static data / BSS"
            value={resourceBytes(memory.staticBytes)}
          />
          <DataRow
            label="Runtime heap free / total"
            value={`${resourceBytes(memory.heapFreeBytes)} / ${resourceBytes(memory.heapTotalBytes)}`}
          />
          <DataRow
            label="Heap low-water mark"
            value={resourceBytes(memory.minFreeBytes)}
          />
          <DataRow
            label="Largest allocatable block"
            value={resourceBytes(memory.largestFreeBlockBytes)}
          />
        </DataList>
      ) : (
        <p className="panel-footnote">Memory pool unavailable</p>
      )}
    </article>
  );
}

export function HardwareResourcesCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  if (source !== "esp32") return null;
  const resources = telemetry?.resources ?? null;
  const cpuWindowLabel = !telemetry
    ? "Waiting for telemetry"
    : !resources
      ? "Firmware resource fields unavailable"
      : resources.cpu.windowMs
        ? `${resources.cpu.windowMs} ms window`
        : "Waiting for first CPU sample";
  const cores = [
    { label: "Core 0", value: resources?.cpu.core0Pct ?? null },
    { label: "Core 1", value: resources?.cpu.core1Pct ?? null },
  ];

  return (
    <Panel
      title="Hardware Resources"
      subtitle="ESP32-S3 per-core CPU load and application RAM"
      icon="diagnostics"
      className="resources-panel"
    >
      <div className="resources-layout">
        <section aria-label="CPU utilization">
          <h3 className="section-label">
            CPU <span>{cpuWindowLabel}</span>
          </h3>
          <MetricGrid columns={2}>
            {cores.map((core) => (
              <Metric
                key={core.label}
                label={core.label}
                value={core.value === null ? "N/A" : `${core.value}%`}
                unit="Busy estimate"
                tone={loadTone(core.value)}
              />
            ))}
          </MetricGrid>
        </section>
        <section aria-label="RAM utilization">
          <h3 className="section-label">RAM utilization</h3>
          <div className="resource-memory-grid">
            <MemoryUsageCard
              label="Internal RAM"
              memory={resources?.memory.internal ?? null}
            />
            <MemoryUsageCard
              label="PSRAM"
              memory={resources?.memory.psram ?? null}
            />
          </div>
          <p className="panel-footnote">
            Capacity includes linker static data/BSS and heap regions available
            to the application. System-reserved and instruction-only memory are
            excluded.
          </p>
        </section>
      </div>
    </Panel>
  );
}
