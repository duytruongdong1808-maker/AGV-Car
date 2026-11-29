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
  loadStatus: "not_requested",
  loadMessage: null,
  loadedMap: null,
  homeRequiresRevalidation: false,
  initialPoseApplied: false,
};

const noError = () => Promise.resolve(null);

it("shows saved map selection and initial pose fields in Localization mode", () => {
  const markup = renderToStaticMarkup(
    <MapManagerPanel
      state={state}
      onLoadMap={noError}
      onPreviewMap={noError}
      onExtendMap={noError}
      onSetInitialPose={noError}
    />,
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
      onPreviewMap={noError}
      onExtendMap={noError}
      onSetInitialPose={noError}
    />,
  );
  expect(markup).toContain("Disarm the robot before changing map or initial pose");
  expect(markup).toContain("Reconfirm localization and set Home again before Return Home.");
  expect(markup).toMatch(/<button[^>]*disabled=""[^>]*>Load map<\/button>/);
});

it("shows the map-frame alignment form only in Mapping mode", () => {
  const markup = renderToStaticMarkup(
    <MapManagerPanel
      state={{
        ...state, mode: "mapping", canExtend: true, extendReason: null,
        canPreview: true, previewMap: "office.yaml", previewMapId: "map-id",
      }}
      onLoadMap={noError}
      onPreviewMap={noError}
      onExtendMap={noError}
      onSetInitialPose={noError}
    />,
  );
  expect(markup).toContain("use RViz’s Set Initial Pose tool");
  expect(markup).toContain('>Preview saved map</button>');
  expect(markup).toContain(">Extend Existing</button>");
  expect(
    renderToStaticMarkup(
      <MapManagerPanel
        state={state}
        onLoadMap={noError}
        onPreviewMap={noError}
        onExtendMap={noError}
        onSetInitialPose={noError}
      />,
    ),
  ).not.toContain(">Extend Existing</button>");
});
