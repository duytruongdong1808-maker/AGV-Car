import { useMemo } from "react";
import type { Pose, TrendSample, Velocity } from "../types/telemetry";
import { formatValue } from "../lib/format";

const SERIES = [
  { key: "vx", label: "vx", unit: "m/s", color: "#159a69" },
  { key: "vy", label: "vy", unit: "m/s", color: "#2d6fe8" },
  { key: "wz", label: "wz", unit: "rad/s", color: "#9256dd" },
] as const;

export function RobotTopView({ motion }: { motion: Velocity | null }) {
  const isActive = (value: number | undefined) =>
    value !== undefined && Math.abs(value) > 0.01;
  const active = motion !== null;
  return (
    <div
      className="robot-topview"
      aria-label="Top view of a four-wheel mecanum robot"
    >
      <div
        className={`motion-direction forward ${active && isActive(motion?.vy) && motion!.vy > 0 ? "is-active" : ""}`}
      >
        <span className="direction-shaft" />
        <span>Forward</span>
      </div>
      <div
        className={`motion-direction backward ${active && isActive(motion?.vy) && motion!.vy < 0 ? "is-active" : ""}`}
      >
        <span className="direction-shaft" />
        <span>Reverse</span>
      </div>
      <div
        className={`motion-direction left ${active && isActive(motion?.vx) && motion!.vx < 0 ? "is-active" : ""}`}
      >
        <span className="direction-shaft" />
        <span>Left</span>
      </div>
      <div
        className={`motion-direction right ${active && isActive(motion?.vx) && motion!.vx > 0 ? "is-active" : ""}`}
      >
        <span className="direction-shaft" />
        <span>Right</span>
      </div>
      <div className="robot-chassis">
        <div className="wheel wheel-fl">
          <span>FL</span>
        </div>
        <div className="wheel wheel-fr">
          <span>FR</span>
        </div>
        <div className="wheel wheel-rl">
          <span>RL</span>
        </div>
        <div className="wheel wheel-rr">
          <span>RR</span>
        </div>
        <div className="chassis-body">
          <span className="chassis-nose" />
          <span className="chassis-sensor sensor-top-left" />
          <span className="chassis-sensor sensor-top-right" />
          <span className="chassis-sensor sensor-bottom-left" />
          <span className="chassis-sensor sensor-bottom-right" />
          <span className="chassis-panel" />
          <span className="chassis-label">ORC K2</span>
        </div>
      </div>
      <div
        className={`rotation-indicator ${active && isActive(motion?.wz) ? "is-active" : ""}`}
      >
        {active && isActive(motion?.wz) ? (motion!.wz > 0 ? "↶" : "↷") : "↻"}
        <span>Yaw</span>
      </div>
      <p className="diagram-note">
        Motion arrows follow the active command or measured velocity.
      </p>
    </div>
  );
}

export function PosePlot({
  pose,
  large = false,
}: {
  pose: Pose | null;
  large?: boolean;
}) {
  const size = 240;
  const pad = 24;
  const inner = size - pad * 2;
  const domain = useMemo(() => {
    if (!pose) return { minX: -2, maxX: 2, minY: -2, maxY: 2 };
    return {
      minX: Math.min(-2, pose.x - 1),
      maxX: Math.max(2, pose.x + 1),
      minY: Math.min(-2, pose.y - 1),
      maxY: Math.max(2, pose.y + 1),
    };
  }, [pose]);
  const xAt = (value: number) =>
    pad + ((value - domain.minX) / (domain.maxX - domain.minX)) * inner;
  const yAt = (value: number) =>
    pad + ((domain.maxY - value) / (domain.maxY - domain.minY)) * inner;
  const ticks = [-2, -1, 0, 1, 2].filter(
    (tick) => tick >= domain.minX && tick <= domain.maxX,
  );

  return (
    <div className={`pose-plot ${large ? "pose-plot-large" : ""}`}>
      {pose ? (
        <svg
          viewBox={`0 0 ${size} ${size}`}
          role="img"
          aria-label={`Robot pose at ${formatValue(pose.x)} metres by ${formatValue(pose.y)} metres`}
        >
          {ticks.map((tick) => (
            <g key={`grid-${tick}`}>
              <line
                x1={xAt(tick)}
                y1={pad}
                x2={xAt(tick)}
                y2={size - pad}
                className="plot-gridline"
              />
              <line
                x1={pad}
                y1={yAt(tick)}
                x2={size - pad}
                y2={yAt(tick)}
                className="plot-gridline"
              />
              <text
                x={xAt(tick)}
                y={size - 7}
                textAnchor="middle"
                className="plot-tick"
              >
                {tick}
              </text>
              <text
                x={10}
                y={yAt(tick) + 3}
                textAnchor="middle"
                className="plot-tick"
              >
                {tick}
              </text>
            </g>
          ))}
          <line
            x1={xAt(0)}
            y1={pad}
            x2={xAt(0)}
            y2={size - pad}
            className="plot-axis"
          />
          <line
            x1={pad}
            y1={yAt(0)}
            x2={size - pad}
            y2={yAt(0)}
            className="plot-axis"
          />
          <g
            transform={`translate(${xAt(pose.x)} ${yAt(pose.y)}) rotate(${(-pose.yaw * 180) / Math.PI})`}
          >
            <circle r="11" className="pose-marker-halo" />
            <path d="M0 -14 8 7 0 3 -8 7Z" className="pose-marker" />
          </g>
          <text
            x={size - 13}
            y={size - 7}
            textAnchor="end"
            className="plot-axis-label"
          >
            X (m)
          </text>
        </svg>
      ) : (
        <div className="plot-empty">
          <span className="plot-empty-cross">＋</span>
          <span>Waiting for valid pose</span>
        </div>
      )}
    </div>
  );
}

export function SpeedTrend({
  history,
  stale = false,
}: {
  history: TrendSample[];
  stale?: boolean;
}) {
  const width = 700;
  const height = 144;
  const left = 8;
  const right = width - 8;
  const laneHeight = height / 3;
  const paths = useMemo(
    () =>
      SERIES.map((series, seriesIndex) => {
        if (history.length < 2) return { ...series, path: "" };
        const values = history.map((sample) => sample[series.key]);
        const max = Math.max(0.05, ...values.map(Math.abs));
        const center = laneHeight * seriesIndex + laneHeight / 2;
        const amplitude = laneHeight * 0.36;
        const path = values
          .map((value, index) => {
            const x = left + (index / (values.length - 1)) * (right - left);
            const y = center - (value / max) * amplitude;
            return `${index === 0 ? "M" : "L"}${x.toFixed(2)},${y.toFixed(2)}`;
          })
          .join(" ");
        return { ...series, path };
      }),
    [history, laneHeight, left, right],
  );

  return (
    <div className="trend-chart-wrap">
      {history.length > 0 ? (
        <svg
          viewBox={`0 0 ${width} ${height}`}
          className={`trend-chart ${stale ? "is-stale" : ""}`}
          role="img"
          aria-label="Recent valid vx, vy and wz telemetry samples"
        >
          {[0, 1, 2].map((lane) => (
            <g key={lane}>
              <line
                x1={left}
                y1={lane * laneHeight + laneHeight / 2}
                x2={right}
                y2={lane * laneHeight + laneHeight / 2}
                className="trend-zero"
              />
              {lane > 0 && (
                <line
                  x1={left}
                  y1={lane * laneHeight}
                  x2={right}
                  y2={lane * laneHeight}
                  className="trend-divider"
                />
              )}
            </g>
          ))}
          {paths.map(
            (series) =>
              series.path && (
                <path
                  key={series.key}
                  d={series.path}
                  fill="none"
                  stroke={series.color}
                  strokeWidth="2.4"
                  strokeLinecap="round"
                  strokeLinejoin="round"
                />
              ),
          )}
        </svg>
      ) : (
        <div className="trend-empty">
          <span className="trend-empty-grid" />
          <span>No valid odometry samples yet</span>
        </div>
      )}
      <div className="trend-axis-note">
        <span>Each trace uses its own recent range</span>
        <span>
          {history.length ? `${history.length} samples` : "0 samples"}
        </span>
      </div>
    </div>
  );
}
