import { renderToStaticMarkup } from "react-dom/server";
import { expect, it } from "vitest";
import { MapManagerPanel } from "./MapManagerPanel";
import type { MapManagerState } from "../lib/mapManager";

const state: MapManagerState = {
  mode: "localization",
  maps: [
    { name: "office.yaml", modifiedAt: "2026-11-26T08:00:00Z", sizeBytes: 128 },
  ],
  catalogError: null,
  canLoad: true,
  loadReason: null,
  canSetInitialPose: true,
  initialPoseReason: null,
  loadStatus: "not_requested",
  loadMessage: null,
  loadedMap: null,
  homeRequiresRevalidation: false,
  initialPoseApplied: false,
};

const noError = () => Promise.resolve(null);

it("shows saved map selection and initial pose fields in Localization mode", () => {
  const markup = renderToStaticMarkup(
    <MapManagerPanel state={state} onLoadMap={noError} onSetInitialPose={noError} />,
  );
  expect(markup).toContain("Mode: <strong>localization</strong>");
  expect(markup).toContain('value="office.yaml"');
  expect(markup).toContain("Saved 2026-11-26T08:00:00Z · 128 bytes");
  expect(markup).toContain(">Load map</button>");
  expect(markup).toContain('aria-label="Map manager"');
  expect(markup).toContain("Switching Mapping and Localization requires stopping the robot");
  expect(markup).toContain("Verify the chassis is physically stationary");
});

it("keeps map operations disabled when the gateway safety gate is closed", () => {
  const markup = renderToStaticMarkup(
    <MapManagerPanel
      state={{
        ...state,
        canLoad: false,
        loadReason: "Disarm the robot before changing map or initial pose",
        canSetInitialPose: false,
        initialPoseReason: "Disarm the robot before changing map or initial pose",
        homeRequiresRevalidation: true,
      }}
      onLoadMap={noError}
      onSetInitialPose={noError}
    />,
  );
  expect(markup).toContain("Disarm the robot before changing map or initial pose");
  expect(markup).toContain("Set an initial pose, wait for fresh localization, then set Home again.");
  expect(markup).toMatch(/<button[^>]*disabled=""[^>]*>Load map<\/button>/);
});
