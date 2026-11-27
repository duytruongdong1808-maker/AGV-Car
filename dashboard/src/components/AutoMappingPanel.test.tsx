import * as React from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { afterEach, expect, it, vi } from "vitest";
import { AutoMappingPanel } from "./AutoMappingPanel";
import type { ExplorationState } from "../lib/exploration";
import type { DriveCommand } from "../lib/robotDrive";

vi.mock("react", async (original) => {
  const actual = await original<typeof React>();
  return {
    ...actual,
    useState: vi.fn((value) => [value, vi.fn()]),
  };
});

type Element = React.ReactElement<Record<string, unknown>>;
function find(tree: React.ReactNode, label: string): Element {
  const nodes: Element[] = [];
  const visit = (node: React.ReactNode) => {
    React.Children.forEach(node, (child) => {
      if (!React.isValidElement<Record<string, unknown>>(child)) return;
      nodes.push(child);
      visit(child.props.children as React.ReactNode);
    });
  };
  visit(tree);
  const result = nodes.find(
    (node) => node.type === "button" && node.props.children === label,
  );
  if (!result) throw new Error(`Missing ${label} button`);
  return result;
}

const click = (element: Element) =>
  (element.props.onClick as (() => void) | undefined)?.();

const base: ExplorationState = {
  state: "idle",
  reason: null,
  attempts: 0,
  canStart: true,
  readinessReason: null,
  canPause: false,
  canResume: false,
  waitingForMap: false,
  currentGoal: null,
  discoveredAreaM2: 4.2,
  elapsedSeconds: 0,
  remainingReachableFrontiers: 2,
  mapSaveStatus: "not_requested",
  mapSaveMessage: null,
  returnHomeStatus: "not_requested",
  returnHomeMessage: null,
};

afterEach(() => vi.restoreAllMocks());

it("sends Start, Pause, Resume and Stop mapping commands", async () => {
  const onCommand = vi.fn<(command: DriveCommand) => Promise<string | null>>(() =>
    Promise.resolve(null),
  );
  const runState = { ...base, state: "running" as const, canStart: false, canPause: true };
  let tree = AutoMappingPanel({ state: base, onCommand });
  expect(find(tree, "Start").props.disabled).toBe(false);
  click(find(tree, "Start"));
  expect(onCommand).toHaveBeenLastCalledWith({ type: "start_exploration" });

  tree = AutoMappingPanel({ state: runState, onCommand });
  expect(find(tree, "Pause").props.disabled).toBe(false);
  expect(find(tree, "Stop mapping").props.disabled).toBe(false);
  click(find(tree, "Pause"));
  click(find(tree, "Stop mapping"));
  expect(onCommand.mock.calls.map(([command]) => command.type)).toEqual([
    "start_exploration",
    "pause_exploration",
    "cancel_exploration",
  ]);

  tree = AutoMappingPanel({
    state: { ...runState, state: "paused", canPause: false, canResume: true },
    onCommand,
  });
  click(find(tree, "Resume"));
  expect(onCommand).toHaveBeenLastCalledWith({ type: "resume_exploration" });
  await Promise.resolve();
});

it("reports measurements without presenting room coverage as a percentage", () => {
  const tree = AutoMappingPanel({
    state: {
      ...base,
      state: "blocked",
      reason: "no reachable safe frontier viewpoint remains",
      currentGoal: { x: 1.25, y: -0.5, yaw: 0.2 },
      elapsedSeconds: 65,
      discoveredAreaM2: 8.45,
      remainingReachableFrontiers: 3,
      mapSaveStatus: "failed",
      mapSaveMessage: "save service unavailable",
      returnHomeStatus: "skipped",
      returnHomeMessage: "No safe path to Home",
    },
    onCommand: vi.fn(() => Promise.resolve(null)),
  });
  const markup = renderToStaticMarkup(tree);
  expect(markup).toContain("no reachable safe frontier viewpoint remains");
  expect(markup).toContain("Current exploration goal");
  expect(markup).toContain("Reachable frontiers");
  expect(markup).toContain("save service unavailable");
  expect(markup).toContain("No safe path to Home");
  expect(markup).not.toContain("% complete");
});

it("shows the safety readiness reason when Auto Mapping cannot start", () => {
  const tree = AutoMappingPanel({
    state: {
      ...base,
      canStart: false,
      readinessReason: "LiDAR scan is stale",
    },
    onCommand: vi.fn(() => Promise.resolve(null)),
  });

  expect(renderToStaticMarkup(tree)).toContain("LiDAR scan is stale");
});

it("shows that exploration is waiting for a fresh map observation", () => {
  const tree = AutoMappingPanel({
    state: {
      ...base,
      state: "running",
      canStart: false,
      canPause: true,
      waitingForMap: true,
    },
    onCommand: vi.fn(() => Promise.resolve(null)),
  });

  expect(renderToStaticMarkup(tree)).toContain("Waiting for map update");
});
