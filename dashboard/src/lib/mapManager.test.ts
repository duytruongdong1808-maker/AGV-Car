import { describe, expect, it } from "vitest";
import { parseMapManagerState } from "./mapManager";

const payload = {
  mode: "localization",
  maps: [{ name: "room.yaml", modifiedAt: "2026-11-26T08:00:00+00:00", sizeBytes: 42 }],
  catalogError: null,
  canLoad: false,
  loadReason: "Disarm the robot before changing map or initial pose",
  canSetInitialPose: false,
  initialPoseReason: "Disarm the robot before changing map or initial pose",
  canExtend: false,
  extendReason: "Extend Existing is available only in Mapping mode",
  canPreview: false,
  previewReason: "Extend Existing is available only in Mapping mode",
  previewStatus: "not_requested",
  previewMessage: null,
  previewMap: null,
  previewMapId: null,
  extendStatus: "not_requested",
  extendMessage: null,
  loadStatus: "loaded",
  loadMessage: "Loaded room.yaml",
  loadedMap: "room.yaml",
  homeRequiresRevalidation: true,
  initialPoseApplied: false,
};

describe("parseMapManagerState", () => {
  it("parses map catalog and safe operation state", () => {
    expect(parseMapManagerState(payload)).toEqual(payload);
  });

  it("rejects malformed map metadata and status fields", () => {
    expect(
      parseMapManagerState({ ...payload, maps: [{ ...payload.maps[0], sizeBytes: -1 }] }),
    ).toBeNull();
    expect(parseMapManagerState({ ...payload, loadStatus: "running" })).toBeNull();
    expect(parseMapManagerState({ ...payload, extendStatus: "running" })).toBeNull();
    expect(parseMapManagerState({ ...payload, canLoad: 1 })).toBeNull();
  });
});
