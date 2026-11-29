import * as React from "react";
import { afterEach, expect, it, vi } from "vitest";
import { DrivePanel } from "./DrivePanel";
import { MapLocationCard } from "./cards/MapLocationCard";
import type { DriveCommand, DriveState } from "../lib/robotDrive";
import { normalizeRosSnapshot } from "../services/robotTelemetry";
import type { ExplorationState } from "../lib/exploration";
import type { OperatorSessionState } from "../types/telemetry";

vi.mock("react", async (original) => {
  const actual = await original<typeof React>();
  return {
    ...actual,
    useState: vi.fn(actual.useState),
    useRef: vi.fn(actual.useRef),
    useLayoutEffect: vi.fn(actual.useLayoutEffect),
  };
});

const state: DriveState = {
  version: 2,
  drive_mode: "manual",
  auto_locked: false,
  linked: true,
  armed: true,
  returning_home: false,
  stop_reason: "",
  lease_age_ms: 40,
  rtt_ms_p95: 25,
  loss: 0,
  state_age_s: 0.05,
  boot_id: 1,
  home: { x: 1, y: 2, yaw: 0 },
};
const telemetry = normalizeRosSnapshot({
  valid: true,
  pose: { x: 0, y: 0, yaw: 0 },
  velocity: { vx: 0, vy: 0, wz: 0 },
  map: {
    width: 1,
    height: 1,
    resolution: 1,
    origin: { x: 0, y: 0, yaw: 0 },
    data: [0],
  },
});

// Exercise the panel's hooks and JSX handlers without a browser DOM dependency.
function mount(
  initial = state,
  send = vi.fn<(command: DriveCommand) => Promise<string | null>>(() =>
    Promise.resolve(null),
  ),
  options: {
    sessionMode?: "robot" | "simulation";
    driveMode?: "manual" | "auto";
    explorationState?: ExplorationState | null;
    operatorSession?: OperatorSessionState | null;
  } = {},
) {
  let cursor = 0;
  const slots: unknown[] = [];
  const effects: { deps?: React.DependencyList; cleanup?: () => void }[] = [];
  let queued: (() => void)[] = [];
  vi.mocked(React.useState).mockImplementation(((value: unknown) => {
    const index = cursor++;
    if (!(index in slots)) slots[index] = value;
    return [
      slots[index],
      (next: unknown) => {
        slots[index] = next;
      },
    ];
  }) as typeof React.useState);
  vi.mocked(React.useRef).mockImplementation(((value: unknown) => {
    const index = cursor++;
    if (!(index in slots)) slots[index] = { current: value };
    return slots[index];
  }) as typeof React.useRef);
  vi.mocked(React.useLayoutEffect).mockImplementation((effect, deps) => {
    const index = cursor++;
    const previous = effects[index];
    if (
      previous &&
      deps?.every((value, i) => Object.is(value, previous.deps?.[i]))
    )
      return;
    queued.push(() => {
      previous?.cleanup?.();
      effects[index] = { deps, cleanup: effect() || undefined };
    });
  });
  const events = new EventTarget();
  vi.stubGlobal("window", events);
  vi.stubGlobal("document", { hasFocus: () => true });
  let current = initial;
  const render = (next = current) => {
    current = next;
    cursor = 0;
    const tree = DrivePanel({
      driveState: current,
      onCommand: send,
      sessionMode: options.sessionMode ?? "robot",
      driveMode: options.driveMode,
      explorationState: options.explorationState,
      operatorSession: options.operatorSession ?? {
        clientId: "dashboard:current",
        ownerClientId: "dashboard:current",
        ownerPresent: true,
        handoffPending: false,
        ownsControl: true,
      },
      mapProps: {
        source: "ros2",
        telemetry,
        connection: "connected",
        theme: "dark",
      },
    });
    const pending = queued;
    queued = [];
    pending.forEach((effect) => effect());
    return tree;
  };
  return {
    render,
    send,
    events,
    dispose: () => effects.forEach((effect) => effect.cleanup?.()),
  };
}

it("claims and releases the shared operator lease from the Dashboard", () => {
  const panel = mount(state, undefined, {
    operatorSession: {
      clientId: "dashboard:current",
      ownerClientId: null,
      ownerPresent: false,
      handoffPending: false,
      ownsControl: false,
    },
  });
  click(button(panel.render(), "Claim control"));
  expect(panel.send).toHaveBeenCalledWith({ type: "claim_operator" });

  const ownerPanel = mount();
  click(button(ownerPanel.render(), "Release control"));
  expect(ownerPanel.send).toHaveBeenCalledWith({ type: "release_operator" });
  panel.dispose();
  ownerPanel.dispose();
});

type Element = React.ReactElement<Record<string, unknown>>;
function find(
  tree: React.ReactNode,
  predicate: (element: Element) => boolean,
): Element {
  const nodes: Element[] = [];
  const visit = (node: React.ReactNode) => {
    React.Children.forEach(node, (child) => {
      if (!React.isValidElement<Record<string, unknown>>(child)) return;
      nodes.push(child);
      visit(child.props.children as React.ReactNode);
    });
  };
  visit(tree);
  const result = nodes.find(predicate);
  if (!result) throw new Error("Expected element missing");
  return result;
}
const button = (tree: React.ReactNode, label: string) =>
  find(
    tree,
    (element) => element.type === "button" && element.props.children === label,
  );
const click = (element: Element) => (element.props.onClick as () => void)();
const key = () =>
  Object.assign(new Event("keydown", { cancelable: true }), {
    key: "w",
    code: "KeyW",
  });

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
  vi.useRealTimers();
});

it("requests Auto, shows pending without optimistic selection, then follows telemetry", async () => {
  let reply!: (error: string | null) => void;
  const send = vi.fn<(command: DriveCommand) => Promise<string | null>>(
    () =>
      new Promise((resolve) => {
        reply = resolve;
      }),
  );
  const panel = mount(state, send);
  click(button(panel.render(), "Auto"));
  expect(send.mock.calls[0]?.[0]).toEqual({
    type: "set_drive_mode",
    mode: "auto",
  });
  let tree = panel.render();
  expect(button(tree, "Manual").props["aria-pressed"]).toBe(true);
  expect(button(tree, "Auto").props.disabled).toBe(true);
  expect(
    find(tree, (element) => element.props["aria-label"] === "Drive mode").props[
      "aria-busy"
    ],
  ).toBe(true);
  reply(null);
  await Promise.resolve();
  await Promise.resolve();
  await Promise.resolve();
  tree = panel.render();
  expect(button(tree, "Manual").props["aria-pressed"]).toBe(true);
  tree = panel.render({ ...state, drive_mode: "auto", auto_locked: true });
  expect(button(tree, "Auto").props["aria-pressed"]).toBe(true);
  click(button(tree, "Manual"));
  expect(send.mock.calls.at(-1)?.[0]).toEqual({
    type: "set_drive_mode",
    mode: "manual",
  });
  reply(null);
  await Promise.resolve();
  await Promise.resolve();
  await Promise.resolve();
  panel.dispose();
});

it("releases held motion on Auto, detaches keys, and reattaches in Manual", () => {
  vi.useFakeTimers();
  const panel = mount();
  const add = vi.spyOn(panel.events, "addEventListener");
  const remove = vi.spyOn(panel.events, "removeEventListener");
  panel.render();
  panel.events.dispatchEvent(key());
  expect(panel.send).toHaveBeenLastCalledWith(
    expect.objectContaining({ deadman: true }),
  );
  panel.render({ ...state, drive_mode: "auto", auto_locked: true });
  expect(panel.send).toHaveBeenLastCalledWith(
    expect.objectContaining({ deadman: false }),
  );
  expect(remove).toHaveBeenCalledWith("keydown", expect.any(Function));
  panel.send.mockClear();
  add.mockClear();
  panel.events.dispatchEvent(key());
  vi.advanceTimersByTime(300);
  expect(panel.send).not.toHaveBeenCalled();
  expect(add).not.toHaveBeenCalled();
  panel.render(state);
  panel.events.dispatchEvent(key());
  expect(panel.send).toHaveBeenCalledWith(
    expect.objectContaining({ deadman: true }),
  );
  panel.dispose();
});

it("sends a zero heartbeat when leaving the Map tab with a key held", () => {
  vi.useFakeTimers();
  const panel = mount();
  panel.render();
  panel.events.dispatchEvent(key());
  expect(panel.send).toHaveBeenLastCalledWith(
    expect.objectContaining({ deadman: true }),
  );

  panel.dispose();
  expect(panel.send).toHaveBeenLastCalledWith({
    type: "teleop_heartbeat",
    vx: 0,
    vy: 0,
    wz: 0,
    deadman: false,
  });
  panel.send.mockClear();
  panel.events.dispatchEvent(key());
  vi.advanceTimersByTime(300);
  expect(panel.send).not.toHaveBeenCalled();
});

it("warns after 500 ms without Auto lock and clears when lock returns", () => {
  vi.useFakeTimers();
  const panel = mount({ ...state, drive_mode: "auto" });
  const warning = (tree: React.ReactNode) =>
    find(tree, (element) => element.props.children === "Robot is not in Auto");
  expect(() => warning(panel.render())).toThrow();
  vi.advanceTimersByTime(499);
  expect(() => warning(panel.render())).toThrow();
  vi.advanceTimersByTime(1);
  expect(warning(panel.render()).props.role).toBe("alert");
  panel.render({ ...state, drive_mode: "auto", auto_locked: true });
  expect(() => warning(panel.render())).toThrow();
  panel.dispose();
});

it("picks, discards and confirms goals only in Auto and keeps Stop available", () => {
  const panel = mount();
  const map = (tree: React.ReactNode) =>
    find(tree, (element) => element.type === MapLocationCard);
  expect(map(panel.render()).props.onPickGoal).toBeUndefined();
  let tree = panel.render({ ...state, drive_mode: "auto", auto_locked: true });
  const goal = { x: 2, y: 3, yaw: 0.5 };
  (map(tree).props.onPickGoal as (goal: typeof state.home) => void)(goal);
  tree = panel.render();
  click(button(tree, "Discard goal"));
  expect(() => button(panel.render(), "Confirm goal")).toThrow();
  (map(tree).props.onPickGoal as (goal: typeof state.home) => void)(goal);
  click(button(panel.render(), "Confirm goal"));
  expect(panel.send.mock.calls.map((args) => args[0])).toContainEqual({
    type: "navigate_goal",
    ...goal,
  });
  click(button(panel.render(), "Stop"));
  expect(panel.send.mock.calls.map((args) => args[0])).toContainEqual({
    type: "soft_stop",
  });
  expect(panel.send.mock.calls.map((args) => args[0])).toContainEqual({
    type: "drive_disarm",
  });
  expect(panel.send.mock.calls.map((args) => args[0])).toContainEqual({
    type: "cancel_navigation",
  });
  panel.dispose();
});

it("reports a rejected mode request and keeps the gateway mode", async () => {
  const send = vi.fn<(command: DriveCommand) => Promise<string | null>>(() =>
    Promise.resolve("Cannot enter Auto"),
  );
  const panel = mount(state, send);
  click(button(panel.render(), "Auto"));
  panel.render();
  await Promise.resolve();
  await Promise.resolve();
  await Promise.resolve();
  const tree = panel.render();
  expect(button(tree, "Manual").props["aria-pressed"]).toBe(true);
  expect(button(tree, "Auto").props.disabled).toBe(false);
  expect(
    find(tree, (element) => element.props.children === "Cannot enter Auto")
      .props.role,
  ).toBe("alert");
  panel.dispose();
});
