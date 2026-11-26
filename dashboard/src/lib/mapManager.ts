export type MapOperationMode =
  | "simulation"
  | "mapping"
  | "localization"
  | "unknown";
export type MapLoadStatus = "not_requested" | "loading" | "loaded" | "failed";

export interface SavedMap {
  name: string;
  modifiedAt: string;
  sizeBytes: number;
}

export interface MapManagerState {
  mode: MapOperationMode;
  maps: SavedMap[];
  catalogError: string | null;
  canLoad: boolean;
  loadReason: string | null;
  canSetInitialPose: boolean;
  initialPoseReason: string | null;
  loadStatus: MapLoadStatus;
  loadMessage: string | null;
  loadedMap: string | null;
  homeRequiresRevalidation: boolean;
  initialPoseApplied: boolean;
}

export interface InitialPoseEstimate {
  x: number;
  y: number;
  yaw: number;
  sigma_x: number;
  sigma_y: number;
  sigma_yaw: number;
}

function record(value: unknown): Record<string, unknown> | null {
  return value !== null && typeof value === "object" && !Array.isArray(value)
    ? (value as Record<string, unknown>)
    : null;
}

function optionalText(value: unknown): value is string | null {
  return value === null || typeof value === "string";
}

export function parseMapManagerState(value: unknown): MapManagerState | null {
  const source = record(value);
  if (!source || !Array.isArray(source.maps)) return null;
  const mode = source.mode;
  const loadStatus = source.loadStatus;
  const maps: SavedMap[] = [];
  for (const value of source.maps) {
    const map = record(value);
    if (
      !map ||
      typeof map.name !== "string" ||
      !map.name ||
      typeof map.modifiedAt !== "string" ||
      typeof map.sizeBytes !== "number" ||
      !Number.isInteger(map.sizeBytes) ||
      map.sizeBytes < 0
    ) {
      return null;
    }
    maps.push({
      name: map.name,
      modifiedAt: map.modifiedAt,
      sizeBytes: map.sizeBytes,
    });
  }
  if (
    (mode !== "simulation" &&
      mode !== "mapping" &&
      mode !== "localization" &&
      mode !== "unknown") ||
    (loadStatus !== "not_requested" &&
      loadStatus !== "loading" &&
      loadStatus !== "loaded" &&
      loadStatus !== "failed") ||
    typeof source.canLoad !== "boolean" ||
    typeof source.canSetInitialPose !== "boolean" ||
    typeof source.homeRequiresRevalidation !== "boolean" ||
    typeof source.initialPoseApplied !== "boolean" ||
    !optionalText(source.catalogError) ||
    !optionalText(source.loadReason) ||
    !optionalText(source.initialPoseReason) ||
    !optionalText(source.loadMessage) ||
    !optionalText(source.loadedMap)
  ) {
    return null;
  }
  return {
    mode,
    maps,
    catalogError: source.catalogError,
    canLoad: source.canLoad,
    loadReason: source.loadReason,
    canSetInitialPose: source.canSetInitialPose,
    initialPoseReason: source.initialPoseReason,
    loadStatus,
    loadMessage: source.loadMessage,
    loadedMap: source.loadedMap,
    homeRequiresRevalidation: source.homeRequiresRevalidation,
    initialPoseApplied: source.initialPoseApplied,
  };
}
