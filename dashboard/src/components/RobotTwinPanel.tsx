import type { HealthPanelModel } from "../lib/healthPanel";
import type { OperatorStatusTone } from "../lib/operatorStatus";
import {
  buildRobotTwin,
  type TwinPart,
  type TwinPartKey,
} from "../lib/robotTwin";
import type { DataSource } from "../types/telemetry";
import { Icon, type IconName } from "./Icon";

/** Marker number, side of the robot and position in the drawing (viewBox units). */
const LAYOUT: Record<
  TwinPartKey,
  { n: number; side: "left" | "right"; x: number; y: number }
> = {
  lidar: { n: 1, side: "right", x: 150, y: 96 },
  imu: { n: 2, side: "right", x: 150, y: 214 },
  localization: { n: 3, side: "right", x: 150, y: 34 },
  battery: { n: 4, side: "right", x: 150, y: 293 },
  controller: { n: 5, side: "left", x: 112, y: 168 },
  wheels: { n: 6, side: "left", x: 51, y: 296 },
  driver: { n: 7, side: "left", x: 206, y: 340 },
  link: { n: 8, side: "left", x: 88, y: 372 },
};

function displayTone(part: TwinPart): OperatorStatusTone {
  if (part.available && part.rows.every((row) => row.group === "info"))
    return "info";
  return part.tone;
}

const TONE_ICON: Record<OperatorStatusTone, IconName> = {
  good: "check",
  warn: "alert",
  bad: "alert",
  info: "info",
  neutral: "clock",
};

function Callout({ part }: { part: TwinPart }) {
  const tone = displayTone(part);
  return (
    <li
      className={`twin-callout tone-${tone} ${part.available ? "" : "is-unavailable"}`}
    >
      <span className="twin-number" aria-hidden="true">
        {LAYOUT[part.key].n}
      </span>
      <span className="twin-badge" aria-hidden="true">
        <Icon name={TONE_ICON[tone]} size={14} />
      </span>
      <div className="twin-callout-copy">
        <strong>{part.label}</strong>
        <span>{part.value}</span>
        <small>{part.hint}</small>
      </div>
    </li>
  );
}

function Wheel({ x, y, flip }: { x: number; y: number; flip: boolean }) {
  return (
    <g>
      <rect x={x} y={y} width="34" height="92" rx="11" className="twin-wheel" />
      {Array.from({ length: 6 }, (_, i) => (
        <path
          key={i}
          className="twin-roller"
          d={
            flip
              ? `M${x + 7} ${y + 6 + i * 14}l20 8`
              : `M${x + 7} ${y + 20 + i * 14}l20 -8`
          }
        />
      ))}
    </g>
  );
}

function RobotFigure({ parts }: { parts: TwinPart[] }) {
  return (
    <svg
      className="twin-robot"
      viewBox="22 6 256 388"
      role="img"
      aria-label="Top-down view of the robot, front at the top, with a numbered marker on each part"
    >
      <defs>
        <linearGradient id="twin-plate" x1="0" y1="0" x2="1" y2="1">
          <stop offset="0" stopColor="var(--twin-plate-a)" />
          <stop offset="1" stopColor="var(--twin-plate-b)" />
        </linearGradient>
      </defs>
      <path d="M138 30 150 14 162 30Z" className="twin-front" />
      <Wheel x={34} y={74} flip={false} />
      <Wheel x={232} y={74} flip />
      <Wheel x={34} y={250} flip />
      <Wheel x={232} y={250} flip={false} />
      <rect
        x="68"
        y="52"
        width="164"
        height="316"
        rx="24"
        className="twin-plate"
      />
      <rect
        x="80"
        y="64"
        width="140"
        height="292"
        rx="16"
        className="twin-plate-edge"
      />
      <circle cx="150" cy="96" r="30" className="twin-part" />
      <circle cx="150" cy="96" r="19" className="twin-part-inner" />
      <rect
        x="98"
        y="146"
        width="104"
        height="44"
        rx="6"
        className="twin-part"
      />
      <rect
        x="134"
        y="202"
        width="32"
        height="24"
        rx="4"
        className="twin-part"
      />
      <rect
        x="100"
        y="262"
        width="100"
        height="62"
        rx="9"
        className="twin-part"
      />
      <path d="M125 270v46M150 270v46M175 270v46" className="twin-part-line" />
      <rect
        x="188"
        y="326"
        width="36"
        height="28"
        rx="5"
        className="twin-part"
      />
      <path d="M88 352V368" className="twin-antenna" />
      {parts.map((part) => {
        const { n, x, y } = LAYOUT[part.key];
        return (
          <g
            key={part.key}
            className={`twin-marker tone-${displayTone(part)} ${part.available ? "" : "is-unavailable"}`}
          >
            <circle cx={x} cy={y} r="13" className="twin-marker-halo" />
            <circle cx={x} cy={y} r="13" className="twin-marker-dot" />
            <text x={x} y={y}>
              {n}
            </text>
          </g>
        );
      })}
    </svg>
  );
}

function Headline({ text }: { text: string }) {
  const match = /^(\d+ of \d+)(.*)$/.exec(text);
  if (!match) return <>{text}</>;
  return (
    <>
      <em>{match[1]}</em>
      {match[2]}
    </>
  );
}

/** First answer on Overview: is the robot OK, and which part of it is not. */
export function RobotTwinPanel({
  health,
  source,
}: {
  health: HealthPanelModel;
  source: DataSource;
}) {
  const twin = buildRobotTwin(health, source);
  const side = (s: "left" | "right") =>
    twin.parts
      .filter((part) => LAYOUT[part.key].side === s)
      .sort((a, b) => LAYOUT[a.key].n - LAYOUT[b.key].n);
  return (
    <section className="panel twin-panel" aria-labelledby="twin-title">
      <header className="twin-head">
        <div>
          <h2 className="twin-eyebrow" id="twin-title">
            System health · robot view
          </h2>
          <p className={`twin-headline tone-${health.tone}`} role="status">
            <Headline text={health.headline} />
          </p>
        </div>
        <p className="twin-summary">
          <span>
            {twin.passing} {twin.passing === 1 ? "check" : "checks"} passing
          </span>
          {twin.battery && <span>Battery {twin.battery}</span>}
        </p>
      </header>
      <div className="twin-body">
        <ul className="twin-callouts is-left">
          {side("left").map((part) => (
            <Callout key={part.key} part={part} />
          ))}
        </ul>
        <div className="twin-figure">
          <RobotFigure parts={twin.parts} />
        </div>
        <ul className="twin-callouts is-right">
          {side("right").map((part) => (
            <Callout key={part.key} part={part} />
          ))}
        </ul>
      </div>
    </section>
  );
}
