import {
  Component,
  Suspense,
  lazy,
  useCallback,
  useEffect,
  useRef,
  useState,
} from "react";
import type { PointerEvent, ReactNode } from "react";
import type { MotionDisplayState } from "../lib/format";

const RobotModel3DScene = lazy(() => import("./RobotModel3DScene"));

export interface ModelCameraPose {
  yaw: number;
  pitch: number;
  distance: number;
}

const INITIAL_CAMERA: ModelCameraPose = {
  yaw: 0.62,
  pitch: 0.94,
  distance: 12,
};

interface DragState {
  pointerId: number;
  startX: number;
  startY: number;
  startYaw: number;
  startPitch: number;
}

type ModelTheme = "light" | "dark";

function currentModelTheme(): ModelTheme {
  return typeof document !== "undefined" &&
    document.documentElement.dataset.theme === "dark"
    ? "dark"
    : "light";
}

function boundedCamera(camera: ModelCameraPose): ModelCameraPose {
  return {
    yaw: camera.yaw,
    pitch: Math.max(0.45, Math.min(1.36, camera.pitch)),
    distance: Math.max(9.6, Math.min(17, camera.distance)),
  };
}

function PosterFallback({
  motionState,
  motionSource,
  theme = "light",
  loading = false,
}: {
  motionState: MotionDisplayState;
  motionSource: string;
  theme?: ModelTheme;
  loading?: boolean;
}) {
  return (
    <div
      className="robot-model-fallback"
      role="img"
      aria-label={
        "AGV car robot model poster. Current motion: " +
        motionState.label +
        ". " +
        motionSource
      }
    >
      <img
        src={
          theme === "dark"
            ? "/models/orc-k2-poster-dark.png"
            : "/models/orc-k2-poster.png"
        }
        alt="AGV car mecanum robot with an elevated white and yellow conveyor, orange supports, and four yellow and black mecanum wheels"
      />
      <div className="robot-model-fallback-copy">
        <span>
          {loading
            ? "Loading interactive model"
            : "Interactive view unavailable"}
        </span>
        <strong>Current motion · {motionState.label}</strong>
        <small>{motionSource}</small>
      </div>
    </div>
  );
}

class ModelErrorBoundary extends Component<
  { children: ReactNode; fallback: ReactNode },
  { failed: boolean }
> {
  state = { failed: false };

  static getDerivedStateFromError() {
    return { failed: true };
  }

  componentDidCatch(error: Error) {
    console.error("Unable to render the AGV car 3D model.", error);
  }

  render() {
    return this.state.failed ? this.props.fallback : this.props.children;
  }
}

function CameraButton({
  label,
  glyph,
  onClick,
  className = "",
}: {
  label: string;
  glyph: string;
  onClick: () => void;
  className?: string;
}) {
  return (
    <button
      className={"robot-camera-button " + className}
      type="button"
      aria-label={label}
      title={label}
      onPointerDown={(event) => event.stopPropagation()}
      onClick={onClick}
    >
      {glyph}
    </button>
  );
}

export function RobotModel3D({
  motionState,
  motionSource,
}: {
  motionState: MotionDisplayState;
  motionSource: string;
}) {
  const [camera, setCamera] = useState(INITIAL_CAMERA);
  const [contextLost, setContextLost] = useState(false);
  const [theme, setTheme] = useState<ModelTheme>(currentModelTheme);
  const drag = useRef<DragState | null>(null);
  const stageRef = useRef<HTMLDivElement>(null);
  const removeContextListener = useRef<(() => void) | null>(null);

  const onContextLost = useCallback(() => setContextLost(true), []);
  const onSceneCreated = useCallback(
    ({ gl }: { gl: { domElement: HTMLCanvasElement } }) => {
      const canvas = gl.domElement;
      canvas.addEventListener("webglcontextlost", onContextLost);
      removeContextListener.current = () =>
        canvas.removeEventListener("webglcontextlost", onContextLost);
    },
    [onContextLost],
  );

  useEffect(() => () => removeContextListener.current?.(), []);

  useEffect(() => {
    const root = document.documentElement;
    const observer = new MutationObserver(() => setTheme(currentModelTheme()));
    observer.observe(root, {
      attributes: true,
      attributeFilter: ["data-theme"],
    });
    setTheme(currentModelTheme());
    return () => observer.disconnect();
  }, []);

  const updateCamera = (
    change: (current: ModelCameraPose) => ModelCameraPose,
  ) => setCamera((current) => boundedCamera(change(current)));

  const handlePointerDown = (event: PointerEvent<HTMLDivElement>) => {
    if (!event.isPrimary || event.button !== 0) return;
    if (event.target instanceof HTMLElement && event.target.closest("button"))
      return;
    drag.current = {
      pointerId: event.pointerId,
      startX: event.clientX,
      startY: event.clientY,
      startYaw: camera.yaw,
      startPitch: camera.pitch,
    };
    event.currentTarget.setPointerCapture(event.pointerId);
  };

  const handlePointerMove = (event: PointerEvent<HTMLDivElement>) => {
    const active = drag.current;
    if (!active || active.pointerId !== event.pointerId) return;
    updateCamera((current) => ({
      ...current,
      yaw: active.startYaw - (event.clientX - active.startX) * 0.008,
      pitch: active.startPitch + (event.clientY - active.startY) * 0.006,
    }));
  };

  const endDrag = (event: PointerEvent<HTMLDivElement>) => {
    if (drag.current?.pointerId !== event.pointerId) return;
    drag.current = null;
    if (event.currentTarget.hasPointerCapture(event.pointerId))
      event.currentTarget.releasePointerCapture(event.pointerId);
  };

  const fallback = (
    <PosterFallback
      motionState={motionState}
      motionSource={motionSource}
      theme={theme}
    />
  );
  const directionSummary = [
    motionState.forward && "Forward",
    motionState.reverse && "Reverse",
    motionState.left && motionState.lateralLabel === "lateral drift"
      ? "Lateral drift left"
      : motionState.left
        ? "Strafe left"
        : null,
    motionState.right && motionState.lateralLabel === "lateral drift"
      ? "Lateral drift right"
      : motionState.right
        ? "Strafe right"
        : null,
    motionState.turnLeft && "Turn left",
    motionState.turnRight && "Turn right",
  ]
    .filter((direction): direction is string => Boolean(direction))
    .join(", ");

  return (
    <div
      className="robot-model-3d"
      data-forward={motionState.forward}
      data-reverse={motionState.reverse}
      data-left={motionState.left}
      data-right={motionState.right}
      data-turn-left={motionState.turnLeft}
      data-turn-right={motionState.turnRight}
      data-lateral-label={motionState.lateralLabel}
    >
      <div
        ref={stageRef}
        className={"robot-model-stage" + (drag.current ? " is-dragging" : "")}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={endDrag}
        onPointerCancel={endDrag}
        onWheel={(event) => {
          event.preventDefault();
          updateCamera((current) => ({
            ...current,
            distance: current.distance + Math.sign(event.deltaY) * 0.55,
          }));
        }}
      >
        {contextLost ? (
          fallback
        ) : (
          <ModelErrorBoundary fallback={fallback}>
            <Suspense
              fallback={
                <PosterFallback
                  motionState={motionState}
                  motionSource={motionSource}
                  theme={theme}
                  loading
                />
              }
            >
              <RobotModel3DScene
                camera={camera}
                theme={theme}
                motionState={motionState}
                onCreated={onSceneCreated}
              />
            </Suspense>
          </ModelErrorBoundary>
        )}
        <span className="sr-only" role="img">
          AGV car model with an elevated conveyor and four mecanum wheels. Front
          marker points along +vx. Current motion: {motionState.label}.
          {directionSummary ? " Active directions: " + directionSummary : ""}
        </span>
        <div className="robot-model-badge" aria-hidden="true">
          <span className="robot-model-badge-dot" />
          <span>AGV CAR · INSPECTION VIEW</span>
        </div>
        <div className="robot-model-front-tag" aria-hidden="true">
          FRONT <b>+vx</b>
        </div>
      </div>
      <div
        className="robot-camera-controls"
        role="group"
        aria-label="3D camera controls"
      >
        <CameraButton
          label="Tilt model up"
          glyph="↑"
          onClick={() =>
            updateCamera((current) => ({
              ...current,
              pitch: current.pitch - 0.13,
            }))
          }
        />
        <CameraButton
          label="Orbit model left"
          glyph="←"
          onClick={() =>
            updateCamera((current) => ({
              ...current,
              yaw: current.yaw + 0.24,
            }))
          }
        />
        <CameraButton
          label="Reset model view"
          glyph="↻"
          className="is-reset"
          onClick={() => setCamera(INITIAL_CAMERA)}
        />
        <CameraButton
          label="Orbit model right"
          glyph="→"
          onClick={() =>
            updateCamera((current) => ({
              ...current,
              yaw: current.yaw - 0.24,
            }))
          }
        />
        <CameraButton
          label="Tilt model down"
          glyph="↓"
          onClick={() =>
            updateCamera((current) => ({
              ...current,
              pitch: current.pitch + 0.13,
            }))
          }
        />
        <CameraButton
          label="Zoom out"
          glyph="−"
          onClick={() =>
            updateCamera((current) => ({
              ...current,
              distance: current.distance + 0.65,
            }))
          }
        />
        <CameraButton
          label="Zoom in"
          glyph="+"
          onClick={() =>
            updateCamera((current) => ({
              ...current,
              distance: current.distance - 0.65,
            }))
          }
        />
      </div>
      <span className="sr-only robot-model-interaction-description">
        Drag or touch to orbit. Scroll to zoom. Keyboard camera buttons are
        available. {motionSource}. Active motion: {directionSummary || "none"}.
      </span>
      <div className="robot-model-instructions" aria-hidden="true">
        Drag to orbit <span>·</span> scroll to zoom
      </div>
    </div>
  );
}

export { PosterFallback };
