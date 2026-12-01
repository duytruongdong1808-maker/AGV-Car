import { describe, expect, it } from "vitest";
import { parseExplorationState } from "./exploration";

const payload = {
  state: "running",
  reason: null,
  attempts: 2,
  canStart: false,
  readinessReason: null,
  canPause: true,
  canResume: false,
  waitingForMap: false,
  currentGoal: { x: 1.25, y: -0.5, yaw: 0.2 },
  discoveredAreaM2: 8.45,
  elapsedSeconds: 12.5,
  remainingReachableFrontiers: 3,
  mapSaveStatus: "not_requested",
  mapSaveMessage: null,
  returnHomeStatus: "not_requested",
  returnHomeMessage: null,
};

describe("exploration state parser", () => {
  it("accepts finite progress data and a current goal", () => {
    expect(parseExplorationState(payload)).toEqual(payload);
  });

  it.each([
    { ...payload, attempts: -1 },
    { ...payload, canStart: 1 },
    { ...payload, readinessReason: 1 },
    { ...payload, state: "returning" },
    { ...payload, currentGoal: { x: Infinity, y: 0, yaw: 0 } },
    { ...payload, discoveredAreaM2: -1 },
    { ...payload, remainingReachableFrontiers: 0.5 },
    { ...payload, mapSaveStatus: "done" },
    { ...payload, mapSaveMessage: 4 },
    { ...payload, returnHomeStatus: "unknown" },
    { ...payload, returnHomeMessage: false },
  ])("rejects malformed state %j", (value) => {
    expect(parseExplorationState(value)).toBeNull();
  });

  it.each(["running", "completed"])(
    "accepts managed Return Home status %s",
    (returnHomeStatus) => {
      expect(
        parseExplorationState({ ...payload, returnHomeStatus }),
      ).not.toBeNull();
    },
  );

  it("accepts nullable map statistics for an unavailable map", () => {
    expect(
      parseExplorationState({
        ...payload,
        currentGoal: null,
        discoveredAreaM2: null,
        remainingReachableFrontiers: null,
      }),
    ).not.toBeNull();
  });

  it("reports when a new occupancy-map observation is pending", () => {
    expect(
      parseExplorationState({ ...payload, waitingForMap: true }),
    ).toMatchObject({
      state: "running",
      waitingForMap: true,
    });
    expect(
      parseExplorationState({ ...payload, waitingForMap: "yes" }),
    ).toBeNull();
  });
});
