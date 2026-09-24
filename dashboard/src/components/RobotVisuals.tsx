import { useId, useMemo } from "react";
import type {
  DataSource,
  Pose,
  TrendSample,
  Velocity,
} from "../types/telemetry";
import { formatValue, motionDirectionState } from "../lib/format";

const SERIES = [
  { key: "vx", label: "vx", unit: "m/s", color: "#159a69" },
  { key: "vy", label: "vy", unit: "m/s", color: "#2d6fe8" },
  { key: "wz", label: "wz", unit: "rad/s", color: "#9256dd" },
] as const;

function motionForDisplay(
  motion: Velocity | null,
  source: DataSource,
  motionType: "commanded" | "measured",
): Velocity | null {
  return source === "esp32" && motionType === "commanded" && motion
    ? { ...motion, vy: 0 }
    : motion;
}

function motionLabelForDisplay(
  label: string,
  source: DataSource,
  motionType: "commanded" | "measured",
): string {
  return source === "esp32" && motionType === "measured"
    ? label
        .replaceAll("Strafe left", "Lateral drift left (measured)")
        .replaceAll("Strafe right", "Lateral drift right (measured)")
    : label;
}

function MecanumWheel({
  x,
  y,
  slant,
  clipId,
}: {
  x: number;
  y: number;
  slant: 1 | -1;
  clipId: string;
}) {
  return (
    <g
      transform={`translate(${x} ${y})`}
      data-robot-part="mecanum-wheel"
      className="orc-k2-wheel"
    >
      <rect
        x="-35"
        y="-20"
        width="70"
        height="40"
        rx="13"
        fill="#1d2427"
        stroke="#101619"
        strokeWidth="2"
      />
      <g clipPath={`url(#${clipId})`}>
        {[-54, -39, -24, -9, 6, 21, 36, 51].map((offset) => (
          <path
            key={offset}
            d={slant > 0 ? `M${offset} -23 l22 46` : `M${offset} -23 l-22 46`}
            stroke={offset % 2 ? "#d89813" : "#f0bb27"}
            strokeWidth="8"
            strokeLinecap="round"
          />
        ))}
      </g>
      <circle r="12" fill="#12191c" stroke="#475158" strokeWidth="2" />
      <circle r="4" fill="#aeb8bb" />
    </g>
  );
}

export function RobotTopView({
  motion,
  source,
  motionType,
}: {
  motion: Velocity | null;
  source: DataSource;
  motionType: "commanded" | "measured";
}) {
  const svgId = useId().replaceAll(":", "");
  const esp32View = source === "esp32";
  const displayedMotion = motionForDisplay(motion, source, motionType);
  const direction = motionDirectionState(displayedMotion);
  const motionLabel = direction.available
    ? motionLabelForDisplay(direction.label, source, motionType)
    : "Waiting for motion data";
  const sourceDescription = esp32View
    ? "ESP32 motion view; PS4 steering has no lateral command."
    : "ROS 2 motion view with lateral strafing.";
  const axisDescription = esp32View
    ? motionType === "measured"
      ? "Positive vx is forward, negative vx is reverse, positive vy reports measured lateral drift left, negative vy reports measured lateral drift right, positive wz turns left, and negative wz turns right."
      : "Positive vx is forward, negative vx is reverse, positive wz turns left, and negative wz turns right."
    : "Positive vx is forward, negative vx is reverse, positive vy strafes left, negative vy strafes right, positive wz turns left, and negative wz turns right.";
  const diagramNote = esp32View
    ? motionType === "measured"
      ? "Front ↑ · measured vy lateral drift · +vx forward · −vx reverse · +wz turn left · −wz turn right"
      : "Front ↑ · +vx forward · −vx reverse · +wz turn left · −wz turn right"
    : "Front ↑ · +vx forward · +vy strafe left · −vy strafe right · +wz turn left · −wz turn right";
  const markerClass = (active: boolean) =>
    `motion-indicator${active ? " is-active" : ""}`;
  const conveyorClip = `${svgId}-conveyor-clip`;
  const wheelClip = `${svgId}-wheel-clip`;

  return (
    <div className="robot-diagram">
      <div
        className="robot-topview"
        role="img"
        aria-label={`ORC K2 mecanum robot, front at the top. ${sourceDescription} Motion: ${motionLabel}. ${axisDescription}`}
      >
        <svg
          className="orc-k2-illustration"
          viewBox="0 0 400 400"
          aria-hidden="true"
          focusable="false"
        >
          <defs>
            <clipPath id={conveyorClip}>
              <rect x="139" y="73" width="122" height="250" rx="5" />
            </clipPath>
            <clipPath id={wheelClip}>
              <rect x="-35" y="-20" width="70" height="40" rx="13" />
            </clipPath>
          </defs>

          <ellipse
            cx="200"
            cy="344"
            rx="126"
            ry="16"
            fill="#26343a"
            opacity="0.12"
          />

          <g data-robot-part="orange-frame">
            <rect
              x="105"
              y="59"
              width="190"
              height="278"
              rx="15"
              fill="#e36d22"
              stroke="#a84919"
              strokeWidth="4"
            />
            <rect
              x="116"
              y="69"
              width="168"
              height="258"
              rx="9"
              fill="#293338"
              stroke="#f08a38"
              strokeWidth="3"
            />
            <path
              d="M118 85H282 M118 309H282"
              stroke="#7d3d1c"
              strokeWidth="4"
            />
          </g>

          <g data-robot-part="raised-conveyor">
            <rect
              x="132"
              y="66"
              width="136"
              height="263"
              rx="11"
              fill="#a95f16"
              stroke="#8f4e16"
              strokeWidth="3"
            />
            <rect
              x="139"
              y="73"
              width="122"
              height="250"
              rx="5"
              fill="#eab320"
              clipPath={`url(#${conveyorClip})`}
            />
            {Array.from({ length: 16 }, (_, index) => (
              <g key={index} clipPath={`url(#${conveyorClip})`}>
                <rect
                  x="139"
                  y={78 + index * 15}
                  width="122"
                  height="8"
                  fill={index % 2 === 0 ? "#fff4d2" : "#f3c632"}
                />
                <path
                  d={`M139 ${88 + index * 15}H261`}
                  stroke="#b77d19"
                  strokeWidth="1"
                  opacity="0.45"
                />
              </g>
            ))}
            <path d="M130 78V317M270 78V317" stroke="#f28b3d" strokeWidth="7" />
            <path
              d="M140 75H260M140 321H260"
              stroke="#3a3430"
              strokeWidth="5"
            />
          </g>

          <g data-robot-part="visible-motors-and-wiring">
            <rect
              x="151"
              y="91"
              width="98"
              height="56"
              rx="5"
              fill="#20282b"
              stroke="#485256"
              strokeWidth="2"
            />
            <rect
              x="127"
              y="96"
              width="20"
              height="43"
              rx="8"
              fill="#aeb7b8"
              stroke="#687174"
              strokeWidth="2"
            />
            <rect
              x="253"
              y="96"
              width="20"
              height="43"
              rx="8"
              fill="#aeb7b8"
              stroke="#687174"
              strokeWidth="2"
            />
            <path d="M135 104v27M261 104v27" stroke="#e0e5e3" strokeWidth="2" />
            <path
              d="M148 111C169 91 212 151 252 111"
              fill="none"
              stroke="#e6bb25"
              strokeWidth="3"
            />
            <path
              d="M148 116C174 145 218 88 252 117"
              fill="none"
              stroke="#4b982d"
              strokeWidth="2.5"
            />
            <path
              d="M148 121C174 97 222 143 252 122"
              fill="none"
              stroke="#cf4e32"
              strokeWidth="2"
            />
            <circle cx="161" cy="101" r="2" fill="#66c5a0" />
            <circle cx="239" cy="137" r="2" fill="#e7ba39" />
          </g>

          <g data-robot-part="conveyor-frame-details">
            <path
              d="M118 160H131V179H118zM269 160H282V179H269z"
              fill="#ef8733"
              stroke="#9f4c1e"
              strokeWidth="2"
            />
            <path
              d="M118 288H131V307H118zM269 288H282V307H269z"
              fill="#ef8733"
              stroke="#9f4c1e"
              strokeWidth="2"
            />
            <rect
              x="151"
              y="183"
              width="98"
              height="26"
              rx="4"
              fill="#303a3e"
              stroke="#576165"
              strokeWidth="2"
            />
            <text
              x="200"
              y="200"
              textAnchor="middle"
              fill="#e3e8e6"
              fontSize="10"
              fontFamily="sans-serif"
              fontWeight="700"
              letterSpacing="1.5"
            >
              ORC K2
            </text>
          </g>

          <g data-robot-part="front" className="orc-k2-front-mark">
            <path
              d="M190 58h20l-10-16z"
              fill="#f5f6f1"
              stroke="#a84919"
              strokeWidth="2"
            />
          </g>

          <MecanumWheel x={76} y={119} slant={1} clipId={wheelClip} />
          <MecanumWheel x={324} y={119} slant={-1} clipId={wheelClip} />
          <MecanumWheel x={76} y={279} slant={-1} clipId={wheelClip} />
          <MecanumWheel x={324} y={279} slant={1} clipId={wheelClip} />

          <g
            className={`${markerClass(direction.forward)} motion-forward`}
            data-direction="forward"
            data-active={direction.forward}
          >
            <path d="M200 53V27m-8 9 8-9 8 9" />
            <text x="200" y="18" textAnchor="middle">
              Forward
            </text>
          </g>
          <g
            className={`${markerClass(direction.reverse)} motion-reverse`}
            data-direction="reverse"
            data-active={direction.reverse}
          >
            <path d="M200 347v27m-8-9 8 9 8-9" />
            <text x="200" y="393" textAnchor="middle">
              Reverse
            </text>
          </g>
          <g
            className={`${markerClass(direction.turnLeft)} motion-turn-left`}
            data-direction="turn-left"
            data-active={direction.turnLeft}
          >
            <text x="7" y="165" textAnchor="start">
              ↶ Turn left
            </text>
          </g>
          <g
            className={`${markerClass(direction.turnRight)} motion-turn-right`}
            data-direction="turn-right"
            data-active={direction.turnRight}
          >
            <text x="393" y="165" textAnchor="end">
              Turn right ↷
            </text>
          </g>
          {esp32View && motionType === "measured" && direction.left && (
            <g
              className={`${markerClass(true)} motion-lateral-drift`}
              data-direction="lateral-drift-left"
              data-active="true"
            >
              <path d="M88 211H57m9-8-9 8 9 8" />
              <text x="7" y="234" textAnchor="start">
                Lateral drift left
              </text>
            </g>
          )}
          {esp32View && motionType === "measured" && direction.right && (
            <g
              className={`${markerClass(true)} motion-lateral-drift`}
              data-direction="lateral-drift-right"
              data-active="true"
            >
              <path d="M312 211h31m-9-8 9 8-9 8" />
              <text x="393" y="234" textAnchor="end">
                Lateral drift right
              </text>
            </g>
          )}
          {!esp32View && (
            <>
              <g
                className={`${markerClass(direction.left)} motion-strafe-left`}
                data-direction="strafe-left"
                data-active={direction.left}
              >
                <path d="M88 211H57m9-8-9 8 9 8" />
                <text x="7" y="234" textAnchor="start">
                  Strafe left
                </text>
              </g>
              <g
                className={`${markerClass(direction.right)} motion-strafe-right`}
                data-direction="strafe-right"
                data-active={direction.right}
              >
                <path d="M312 211h31m-9-8 9 8-9 8" />
                <text x="393" y="234" textAnchor="end">
                  Strafe right
                </text>
              </g>
            </>
          )}
        </svg>
      </div>
      <p className="diagram-note">{diagramNote}</p>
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
