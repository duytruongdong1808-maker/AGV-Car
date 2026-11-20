import {
  useCallback,
  useEffect,
  useMemo,
  useRef,
  useState,
  type KeyboardEvent,
  type PointerEvent,
} from "react";
import {
  canvasRobotHeading,
  gridToScreen,
  MIRROR_MAP_X,
  niceDistance,
  robotGridHeading,
  screenToMapPoint,
  worldToGrid,
} from "../lib/rosMap";
import type {
  OccupancyGrid,
  Point2D,
  Pose,
  RosDataStatus,
} from "../types/telemetry";

interface RosMapCanvasProps {
  map: OccupancyGrid | null;
  pose: Pose | null;
  lidarPoints: Point2D[] | null;
  lidarStatus: RosDataStatus;
  stale: boolean;
  theme: string;
  home?: Pose | null;
  goal?: Pose | null;
  onPickGoal?: (goal: Pose) => void;
}

interface CameraState {
  zoom: number;
  offsetX: number;
  offsetY: number;
}

interface DragState {
  pointerId: number;
  startX: number;
  startY: number;
  offsetX: number;
  offsetY: number;
  moved: boolean;
  canPickGoal: boolean;
}

const INITIAL_CAMERA: CameraState = { zoom: 1, offsetX: 0, offsetY: 0 };
const GOAL_CLICK_THRESHOLD_PX = 5;
const occupancyRasterCache = new WeakMap<
  OccupancyGrid,
  Map<string, HTMLCanvasElement>
>();

function cssColor(name: string, fallback: string): string {
  const value = getComputedStyle(document.documentElement)
    .getPropertyValue(name)
    .trim();
  return value || fallback;
}

function occupancyRaster(
  map: OccupancyGrid,
  theme: string,
): HTMLCanvasElement | null {
  const palette = {
    occupied: cssColor("--map-occupied", "#b4463d"),
    free: cssColor("--map-free", "#dbe3dc"),
    unknown: cssColor("--map-unknown", "#27343b"),
  };
  const key = `${theme}:${palette.occupied}:${palette.free}:${palette.unknown}`;
  const cached = occupancyRasterCache.get(map)?.get(key);
  if (cached) return cached;

  const canvas = document.createElement("canvas");
  canvas.width = map.width;
  canvas.height = map.height;
  const context = canvas.getContext("2d");
  if (!context) return null;
  const image = context.createImageData(map.width, map.height);
  const colorCanvas = document.createElement("canvas");
  colorCanvas.width = 1;
  colorCanvas.height = 1;
  const colorContext = colorCanvas.getContext("2d");
  const toRgb = (color: string): [number, number, number] => {
    if (!colorContext) return [0, 0, 0];
    colorContext.clearRect(0, 0, 1, 1);
    colorContext.fillStyle = color;
    colorContext.fillRect(0, 0, 1, 1);
    const channels = colorContext.getImageData(0, 0, 1, 1).data;
    return [channels[0] ?? 0, channels[1] ?? 0, channels[2] ?? 0];
  };
  const rgb = {
    occupied: toRgb(palette.occupied),
    free: toRgb(palette.free),
    unknown: toRgb(palette.unknown),
  };
  for (let row = 0; row < map.height; row += 1) {
    const sourceY = map.height - row - 1;
    for (let x = 0; x < map.width; x += 1) {
      const sourceX = MIRROR_MAP_X ? map.width - x - 1 : x;
      const value = map.data[sourceY * map.width + sourceX] ?? -1;
      const color =
        rgb[value < 0 ? "unknown" : value >= 65 ? "occupied" : "free"];
      const offset = (row * map.width + x) * 4;
      image.data[offset] = color[0];
      image.data[offset + 1] = color[1];
      image.data[offset + 2] = color[2];
      image.data[offset + 3] = 255;
    }
  }
  context.putImageData(image, 0, 0);
  let themeCache = occupancyRasterCache.get(map);
  if (!themeCache) {
    themeCache = new Map();
    occupancyRasterCache.set(map, themeCache);
  }
  themeCache.set(key, canvas);
  return canvas;
}

function niceScaleLabel(meters: number): string {
  if (meters < 1) return `${Number(meters.toPrecision(2))} m`;
  return `${Number(meters.toPrecision(2))} m`;
}

export function RosMapCanvas({
  map,
  pose,
  lidarPoints,
  lidarStatus,
  stale,
  theme,
  home,
  goal,
  onPickGoal,
}: RosMapCanvasProps) {
  const viewportRef = useRef<HTMLDivElement>(null);
  const mapCanvasRef = useRef<HTMLCanvasElement>(null);
  const overlayCanvasRef = useRef<HTMLCanvasElement>(null);
  const dragRef = useRef<DragState | null>(null);
  const [viewport, setViewport] = useState({ width: 0, height: 0 });
  const [camera, setCamera] = useState<CameraState>(INITIAL_CAMERA);
  const [showLidar, setShowLidar] = useState(true);
  const [poseOnMap, setPoseOnMap] = useState(false);
  const lidarAvailable = Boolean(
    lidarPoints && lidarStatus === "ready" && !stale,
  );
  const view = useMemo(() => {
    if (!map || viewport.width <= 0 || viewport.height <= 0) return null;
    const pixelsPerCell =
      (Math.min(
        Math.max(1, viewport.width - 56) / map.width,
        Math.max(1, viewport.height - 56) / map.height,
      ) || 1) * camera.zoom;
    return {
      pixelsPerCell,
      left: (viewport.width - map.width * pixelsPerCell) / 2 + camera.offsetX,
      top: (viewport.height - map.height * pixelsPerCell) / 2 + camera.offsetY,
    };
  }, [camera, map, viewport.height, viewport.width]);

  useEffect(() => {
    const element = viewportRef.current;
    if (!element) return;
    const update = () => {
      setViewport({ width: element.clientWidth, height: element.clientHeight });
    };
    update();
    const observer = new ResizeObserver(update);
    observer.observe(element);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const canvas = mapCanvasRef.current;
    if (!canvas || !map || !view || viewport.width <= 0 || viewport.height <= 0)
      return;
    const dpr = Math.max(1, window.devicePixelRatio || 1);
    canvas.width = Math.round(viewport.width * dpr);
    canvas.height = Math.round(viewport.height * dpr);
    const context = canvas.getContext("2d");
    if (!context) return;
    context.setTransform(dpr, 0, 0, dpr, 0, 0);
    context.clearRect(0, 0, viewport.width, viewport.height);
    context.fillStyle = cssColor("--map-background", "#172128");
    context.fillRect(0, 0, viewport.width, viewport.height);

    const raster = occupancyRaster(map, theme);
    if (!raster) return;
    context.save();
    context.imageSmoothingEnabled = false;
    context.drawImage(
      raster,
      view.left,
      view.top,
      map.width * view.pixelsPerCell,
      map.height * view.pixelsPerCell,
    );
    if (view.pixelsPerCell >= 8) {
      context.strokeStyle = cssColor("--map-grid", "rgba(24, 38, 42, 0.15)");
      context.lineWidth = 0.5;
      context.beginPath();
      for (let x = 0; x <= map.width; x += 1) {
        const screenX = view.left + x * view.pixelsPerCell;
        context.moveTo(screenX, view.top);
        context.lineTo(screenX, view.top + map.height * view.pixelsPerCell);
      }
      for (let y = 0; y <= map.height; y += 1) {
        const screenY = view.top + y * view.pixelsPerCell;
        context.moveTo(view.left, screenY);
        context.lineTo(view.left + map.width * view.pixelsPerCell, screenY);
      }
      context.stroke();
    }
    context.strokeStyle = cssColor("--map-border", "#87939a");
    context.lineWidth = 1;
    context.strokeRect(
      view.left,
      view.top,
      map.width * view.pixelsPerCell,
      map.height * view.pixelsPerCell,
    );
    context.restore();
  }, [map, theme, view, viewport.height, viewport.width]);

  useEffect(() => {
    const canvas = overlayCanvasRef.current;
    if (!canvas || !map || !view || viewport.width <= 0 || viewport.height <= 0)
      return;
    const dpr = Math.max(1, window.devicePixelRatio || 1);
    canvas.width = Math.round(viewport.width * dpr);
    canvas.height = Math.round(viewport.height * dpr);
    const context = canvas.getContext("2d");
    if (!context) return;
    context.setTransform(dpr, 0, 0, dpr, 0, 0);
    context.clearRect(0, 0, viewport.width, viewport.height);
    context.save();
    context.beginPath();
    context.rect(
      view.left,
      view.top,
      map.width * view.pixelsPerCell,
      map.height * view.pixelsPerCell,
    );
    context.clip();

    if (showLidar && lidarAvailable && lidarPoints) {
      context.fillStyle = cssColor("--map-lidar", "#e4a62f");
      const radius = Math.max(1.7, Math.min(3.2, view.pixelsPerCell * 0.16));
      for (const point of lidarPoints) {
        const grid = worldToGrid(point, map);
        if (
          grid.x < 0 ||
          grid.y < 0 ||
          grid.x > map.width ||
          grid.y > map.height
        )
          continue;
        const screen = gridToScreen(grid, map, view);
        context.beginPath();
        context.arc(screen.x, screen.y, radius, 0, Math.PI * 2);
        context.fill();
      }
    }

    for (const marker of [
      { point: home, label: "H", color: "#08735f" },
      { point: goal, label: "G", color: "#6d3ac7" },
    ]) {
      if (!marker.point) continue;
      const screen = gridToScreen(worldToGrid(marker.point, map), map, view);
      context.beginPath();
      context.arc(screen.x, screen.y, 10, 0, Math.PI * 2);
      context.fillStyle = marker.color;
      context.fill();
      context.strokeStyle = "#fff";
      context.lineWidth = 2;
      context.stroke();
      context.fillStyle = "#fff";
      context.font = "bold 11px sans-serif";
      context.textAlign = "center";
      context.textBaseline = "middle";
      context.fillText(marker.label, screen.x, screen.y);
    }

    let poseOnMap = false;
    if (pose) {
      const grid = worldToGrid(pose, map);
      poseOnMap =
        grid.x >= 0 &&
        grid.y >= 0 &&
        grid.x <= map.width &&
        grid.y <= map.height;
      if (poseOnMap) {
        const screen = gridToScreen(grid, map, view);
        const size = Math.max(8, Math.min(17, view.pixelsPerCell * 0.42));
        context.save();
        context.translate(screen.x, screen.y);
        context.rotate(canvasRobotHeading(robotGridHeading(pose, map)));
        context.fillStyle = cssColor("--map-robot", "#2563eb");
        context.strokeStyle = cssColor("--map-robot-outline", "#ffffff");
        context.lineWidth = 2;
        context.beginPath();
        context.moveTo(size, 0);
        context.lineTo(-size * 0.78, -size * 0.62);
        context.lineTo(-size * 0.78, size * 0.62);
        context.closePath();
        context.fill();
        context.stroke();
        context.restore();
      }
    }
    context.restore();
    setPoseOnMap(poseOnMap);
  }, [
    goal,
    home,
    lidarAvailable,
    lidarPoints,
    map,
    pose,
    showLidar,
    theme,
    view,
    viewport.height,
    viewport.width,
  ]);

  const scale =
    map && view ? niceDistance((76 * map.resolution) / view.pixelsPerCell) : 1;
  const scaleWidth =
    map && view ? (scale / map.resolution) * view.pixelsPerCell : 0;
  const mapState = stale
    ? "Snapshot stale"
    : map
      ? "Map live"
      : "Map unavailable";
  const lidarLabel =
    lidarStatus === "ready" && !stale
      ? showLidar
        ? "LiDAR on"
        : "LiDAR off"
      : lidarStatus === "stale" || stale
        ? "LiDAR stale"
        : lidarStatus === "invalid"
          ? "LiDAR invalid"
          : "LiDAR unavailable";

  const fitMap = () => setCamera(INITIAL_CAMERA);
  const centerRobot = () => {
    if (!map || !pose || !view) return;
    const grid = worldToGrid(pose, map);
    setCamera((current) => {
      const scaleNow = view.pixelsPerCell;
      return {
        ...current,
        offsetX: (MIRROR_MAP_X ? 1 : -1) * (grid.x - map.width / 2) * scaleNow,
        offsetY: (grid.y - map.height / 2) * scaleNow,
      };
    });
  };
  const zoomAt = useCallback(
    (
      factor: number,
      anchorX = viewport.width / 2,
      anchorY = viewport.height / 2,
    ) => {
      setCamera((current) => {
        const zoom = Math.min(8, Math.max(0.25, current.zoom * factor));
        const ratio = zoom / current.zoom;
        return {
          zoom,
          offsetX:
            anchorX -
            viewport.width / 2 -
            (anchorX - viewport.width / 2 - current.offsetX) * ratio,
          offsetY:
            anchorY -
            viewport.height / 2 -
            (anchorY - viewport.height / 2 - current.offsetY) * ratio,
        };
      });
    },
    [viewport.height, viewport.width],
  );
  const panBy = (x: number, y: number) =>
    setCamera((current) => ({
      ...current,
      offsetX: current.offsetX + x,
      offsetY: current.offsetY + y,
    }));

  const onPointerDown = (event: PointerEvent<HTMLDivElement>) => {
    if (!map) return;
    if (onPickGoal && (!event.isPrimary || event.button !== 0)) return;
    event.currentTarget.setPointerCapture(event.pointerId);
    dragRef.current = {
      pointerId: event.pointerId,
      startX: event.clientX,
      startY: event.clientY,
      offsetX: camera.offsetX,
      offsetY: camera.offsetY,
      moved: false,
      canPickGoal: !!onPickGoal,
    };
  };
  const onPointerMove = (event: PointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current;
    if (!drag || drag.pointerId !== event.pointerId) return;
    const dx = event.clientX - drag.startX;
    const dy = event.clientY - drag.startY;
    if (
      drag.canPickGoal &&
      !drag.moved &&
      Math.hypot(dx, dy) <= GOAL_CLICK_THRESHOLD_PX
    ) return;
    drag.moved = true;
    setCamera((current) => ({
      ...current,
      offsetX: drag.offsetX + dx,
      offsetY: drag.offsetY + dy,
    }));
  };
  const onPointerUp = (event: PointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current;
    if (!drag || drag.pointerId !== event.pointerId) return;
    dragRef.current = null;
    if (
      !drag.canPickGoal ||
      !onPickGoal ||
      !map ||
      !view ||
      !pose ||
      drag.moved ||
      Math.hypot(event.clientX - drag.startX, event.clientY - drag.startY) >
        GOAL_CLICK_THRESHOLD_PX
    ) return;
    const { left, top } = event.currentTarget.getBoundingClientRect();
    const point = screenToMapPoint(
      {
        x: event.clientX - left - event.currentTarget.clientLeft,
        y: event.clientY - top - event.currentTarget.clientTop,
      },
      map,
      view,
    );
    if (point) onPickGoal({ ...point, yaw: pose.yaw });
  };
  const cancelDrag = (event: PointerEvent<HTMLDivElement>) => {
    if (dragRef.current?.pointerId === event.pointerId) dragRef.current = null;
  };
  const onKeyDown = (event: KeyboardEvent<HTMLDivElement>) => {
    const pans: Record<string, [number, number]> = {
      ArrowUp: [0, 32],
      ArrowDown: [0, -32],
      ArrowLeft: [32, 0],
      ArrowRight: [-32, 0],
    };
    const amount = pans[event.key];
    if (amount) {
      event.preventDefault();
      panBy(amount[0], amount[1]);
    } else if (event.key === "+" || event.key === "=") {
      event.preventDefault();
      zoomAt(1.2);
    } else if (event.key === "-") {
      event.preventDefault();
      zoomAt(1 / 1.2);
    }
  };
  useEffect(() => {
    const element = viewportRef.current;
    if (!element || !map) return;
    const onWheel = (event: globalThis.WheelEvent) => {
      event.preventDefault();
      const bounds = element.getBoundingClientRect();
      zoomAt(
        event.deltaY < 0 ? 1.15 : 1 / 1.15,
        event.clientX - bounds.left,
        event.clientY - bounds.top,
      );
    };
    element.addEventListener("wheel", onWheel, { passive: false });
    return () => element.removeEventListener("wheel", onWheel);
  }, [map, zoomAt]);

  return (
    <div className="ros-map-viewer">
      <div className="map-toolbar" role="group" aria-label="Map controls">
        <div className="map-toolbar-status" role="status">
          <span
            className={`map-live-mark ${stale ? "is-stale" : map ? "is-live" : ""}`}
          />
          {mapState}
        </div>
        <div className="map-toolbar-actions">
          <button
            type="button"
            data-map-action="zoom-out"
            aria-label="Zoom map out"
            title="Zoom out"
            disabled={!view}
            onClick={() => zoomAt(1 / 1.2)}
          >
            −
          </button>
          <span className="map-zoom-value" aria-live="polite">
            {Math.round(camera.zoom * 100)}%
          </span>
          <button
            type="button"
            data-map-action="zoom-in"
            aria-label="Zoom map in"
            title="Zoom in"
            disabled={!view}
            onClick={() => zoomAt(1.2)}
          >
            +
          </button>
          <button
            type="button"
            data-map-action="fit"
            disabled={!view}
            onClick={fitMap}
          >
            Fit map
          </button>
          <button
            type="button"
            data-map-action="center"
            disabled={!view || !pose}
            onClick={centerRobot}
          >
            Center robot
          </button>
          <button
            type="button"
            data-map-lidar-toggle
            aria-pressed={showLidar && lidarAvailable}
            disabled={!lidarAvailable}
            onClick={() => setShowLidar((current) => !current)}
          >
            {lidarLabel}
          </button>
        </div>
      </div>

      <div
        ref={viewportRef}
        className={`map-canvas-viewport ${map ? "has-map" : "is-empty"}${onPickGoal ? " can-pick-goal" : ""}`}
        tabIndex={map ? 0 : -1}
        aria-label="Occupancy map. Drag to pan. Use arrow keys to pan and plus or minus to zoom."
        onPointerDown={onPointerDown}
        onPointerMove={onPointerMove}
        onPointerUp={onPointerUp}
        onPointerCancel={cancelDrag}
        onLostPointerCapture={cancelDrag}
        onKeyDown={onKeyDown}
      >
        {map ? (
          <>
            <canvas
              ref={mapCanvasRef}
              className="map-canvas-layer"
              aria-hidden="true"
            />
            <canvas
              ref={overlayCanvasRef}
              className="map-canvas-layer map-overlay-layer"
              aria-hidden="true"
            />
            {!pose && (
              <div className="map-data-message">Robot pose unavailable</div>
            )}
            {pose && !poseOnMap && (
              <div className="map-data-message">
                Robot pose is outside map bounds
              </div>
            )}
          </>
        ) : (
          <div className="map-empty-state" role="status">
            <strong>
              {stale ? "ROS map data is stale" : "No occupancy map available"}
            </strong>
            <span>
              {stale
                ? "Live pose and obstacle data are hidden until a valid snapshot arrives."
                : "Connect to a valid ROS 2 gateway snapshot to display the occupancy grid."}
            </span>
          </div>
        )}
      </div>

      <div className="map-footer">
        <div className="map-legend" aria-label="Occupancy map legend">
          <span>
            <i className="legend-occupied" />
            Occupied
          </span>
          <span>
            <i className="legend-free" />
            Free
          </span>
          <span>
            <i className="legend-unknown" />
            Unknown
          </span>
          <span>
            <i className="legend-lidar legend-dot" />
            LiDAR scan (live)
          </span>
          <span>
            <i className="legend-robot" />
            Robot
          </span>
          {home && <span>H · Home</span>}
          {goal && <span>G · Pending goal</span>}
        </div>
        {map && view ? (
          <div
            className="map-scale"
            aria-label={`Scale bar ${niceScaleLabel(scale)}`}
          >
            <span>{niceScaleLabel(scale)}</span>
            <i style={{ width: `${scaleWidth}px` }} />
          </div>
        ) : (
          <span className="map-frame-label">Waiting for map frame</span>
        )}
      </div>
      <p className="map-frame-note">
        Map frame · metres · map origin yaw retained
      </p>
    </div>
  );
}
