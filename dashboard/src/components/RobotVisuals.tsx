import { useMemo } from "react";
import type { Pose, TrendSample, Velocity } from "../types/telemetry";
import { formatValue, motionDirectionState } from "../lib/format";

const SERIES = [
  { key: "vx", label: "vx", unit: "m/s", color: "#159a69" },
  { key: "vy", label: "vy", unit: "m/s", color: "#2d6fe8" },
  { key: "wz", label: "wz", unit: "rad/s", color: "#9256dd" },
] as const;

export function RobotTopView({ motion }: { motion: Velocity | null }) {
  const direction = motionDirectionState(motion);
  return (
    <div className="robot-diagram">
      <div
        className="robot-topview"
        role="img"
        aria-label={`Top view of a four-wheel mecanum robot. ${direction.label}. ${direction.mode}.`}
      >
        <div
          className={`motion-direction forward ${direction.forward ? "is-active" : ""}`}
        >
          <span className="direction-shaft" />
          <span>Forward</span>
        </div>
        <div
          className={`motion-direction backward ${direction.reverse ? "is-active" : ""}`}
        >
          <span className="direction-shaft" />
          <span>Reverse</span>
        </div>
        <div
          className={`motion-direction left ${direction.left ? "is-active" : ""}`}
        >
          <span className="direction-shaft" />
          <span>Strafe left</span>
        </div>
        <div
          className={`motion-direction right ${direction.right ? "is-active" : ""}`}
        >
          <span className="direction-shaft" />
          <span>Strafe right</span>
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
          className={`rotation-indicator ${direction.rotating ? "is-active" : ""}`}
        >
          {direction.turnLeft ? "↶" : direction.turnRight ? "↷" : "↻"}
          <span>{direction.mode}</span>
        </div>
      </div>
      <p className="diagram-note">
        vx: forward / reverse · vy: strafe left / right · wz: turn left / right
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
    const extent = Math.max(
      2,
      Math.abs(pose?.x ?? 0) + 1,
      Math.abs(pose?.y ?? 0) + 1,
    );
    return { minX: -extent, maxX: extent, minY: -extent, maxY: extent };
  }, [pose]);
  const xAt = (value: number) =>
    pad + ((value - domain.minX) / (domain.maxX - domain.minX)) * inner;
  const yAt = (value: number) =>
    pad + ((domain.maxY - value) / (domain.maxY - domain.minY)) * inner;
  const rawTick = domain.maxX / 2;
  const magnitude = 10 ** Math.floor(Math.log10(rawTick));
  const normalizedTick = rawTick / magnitude;
  const tickStep =
    (normalizedTick <= 1
      ? 1
      : normalizedTick <= 2
        ? 2
        : normalizedTick <= 5
          ? 5
          : 10) * magnitude;
  const ticks = Array.from(
    { length: Math.floor((domain.maxX - domain.minX) / tickStep) + 1 },
    (_, index) =>
      Math.ceil(domain.minX / tickStep) * tickStep + index * tickStep,
  ).filter((tick) => tick <= domain.maxX);

  return (
    <div className={`pose-plot ${large ? "pose-plot-large" : ""}`}>
      {pose ? (
        <svg
          viewBox={`0 0 ${size} ${size}`}
          role="img"
          aria-label={`Odometry position at ${formatValue(pose.x)} metres by ${formatValue(pose.y)} metres. Zero yaw points along positive X; positive yaw turns left.`}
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
            <path d="M14 0 -7 -8 -7 8Z" className="pose-marker" />
          </g>
          <text
            x={size - 13}
            y={pad - 8}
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
