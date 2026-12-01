import { afterEach, describe, expect, it, vi } from "vitest";
import {
  attachHoldToDrive,
  driveMessage,
  driveStopMessage,
  parseDriveState,
  stopCommands,
  teleopHeartbeat,
  type DriveCommand,
} from "./robotDrive";

const linkedState = {
  version: 2,
  auto_locked: false,
  drive_mode: "manual",
  linked: true,
  armed: true,
  lease_age_ms: 40,
  stop_reason: "",
  rtt_ms_p95: 25,
  loss: 0,
  state_age_s: 0.05,
  boot_id: 1,
  returning_home: false,
  home: { x: 1, y: 2, yaw: 0.5 },
};

const zero = { type: "teleop_heartbeat", vx: 0, vy: 0, wz: 0, deadman: false };

it("explains recognized firmware stop reasons", () => {
  expect(driveStopMessage("battery_low")).toBe(
    "Battery low — Auto and return home are off; charge, then re-arm",
  );
  expect(driveStopMessage("lease_stop")).toBeUndefined();
  expect(driveStopMessage(undefined)).toBeUndefined();
});

describe("drive gateway contract", () => {
  it.each([
    "drive_arm",
    "drive_disarm",
    "soft_stop",
    "cancel_navigation",
    "return_home",
    "cancel_return_home",
    "set_home",
  ] as const)("serializes %s", (type) => {
    expect(JSON.stringify(driveMessage({ type }, "drive-1"))).toBe(
      JSON.stringify({ type, requestId: "drive-1" }),
    );
  });

  it("serializes mode requests", () => {
    expect(
      driveMessage({ type: "set_drive_mode", mode: "auto" }, "mode-1"),
    ).toEqual({ type: "set_drive_mode", mode: "auto", requestId: "mode-1" });
  });

  it.each([
    { version: 1 },
    { auto_locked: undefined },
    { auto_locked: "true" },
    { drive_mode: undefined },
    { drive_mode: "automatic" },
  ])("rejects malformed v2 state %j", (fields) => {
    expect(parseDriveState({ ...linkedState, ...fields })).toBeNull();
  });

  it("drops a malformed home pose instead of rejecting the state", () => {
    expect(
      parseDriveState({ ...linkedState, home: { x: "1", y: 2, yaw: 0 } })?.home,
    ).toBeNull();
  });

  it("serializes map goals and the ordered Stop commands", () => {
    expect(
      JSON.stringify(
        driveMessage(
          { type: "navigate_goal", x: -1.25, y: 2.5, yaw: 0.75 },
          "drive-2",
        ),
      ),
    ).toBe(
      '{"type":"navigate_goal","requestId":"drive-2","x":-1.25,"y":2.5,"yaw":0.75}',
    );
    expect(stopCommands).toEqual([
      { type: "soft_stop" },
      { type: "drive_disarm" },
      { type: "cancel_navigation" },
    ]);
  });

  it("caps the total translation and serializes the deadman flag", () => {
    const diagonal = 0.35 / Math.SQRT2;
    expect(
      JSON.stringify(driveMessage(teleopHeartbeat(["w", "a", "q"]), "drive-3")),
    ).toBe(
      JSON.stringify({
        type: "teleop_heartbeat",
        requestId: "drive-3",
        vx: diagonal,
        vy: diagonal,
        wz: 1.2,
        deadman: true,
      }),
    );
    expect(driveMessage(teleopHeartbeat([]), "drive-4")).toEqual({
      ...zero,
      requestId: "drive-4",
    });
  });

  it("accepts the fixed drive state and fails closed on absent or invalid data", () => {
    expect(parseDriveState(linkedState)).toEqual(linkedState);
    expect(parseDriveState(null)).toBeNull();
    expect(parseDriveState({ ...linkedState, armed: "true" })).toBeNull();
  });
});

function keyEvent(type: string, key: string, repeat = false) {
  return Object.assign(new Event(type, { cancelable: true }), {
    key,
    repeat,
    altKey: false,
    ctrlKey: false,
    metaKey: false,
  });
}

describe("hold to drive", () => {
  afterEach(() => vi.useRealTimers());

  it.each(["keyup", "blur", "pad release", "cleanup"] as const)(
    "sends one zero heartbeat on %s and stops the timer",
    (release) => {
      vi.useFakeTimers();
      const events = new EventTarget();
      const send = vi.fn<(command: DriveCommand) => void>();
      const controls = attachHoldToDrive(events, () => true, send);
      if (release === "pad release") controls.press("s");
      else events.dispatchEvent(keyEvent("keydown", "s"));
      vi.advanceTimersByTime(99);
      expect(send).toHaveBeenCalledTimes(1);
      vi.advanceTimersByTime(1);
      expect(send).toHaveBeenCalledTimes(2);
      expect(send).toHaveBeenLastCalledWith({
        type: "teleop_heartbeat",
        vx: -0.35,
        vy: 0,
        wz: 0,
        deadman: true,
      });
      if (release === "pad release") controls.release();
      else if (release === "cleanup") controls.dispose();
      else
        events.dispatchEvent(
          release === "blur" ? new Event("blur") : keyEvent("keyup", "s"),
        );
      events.dispatchEvent(new Event("blur"));
      events.dispatchEvent(keyEvent("keydown", "s", true));
      vi.advanceTimersByTime(300);
      expect(send).toHaveBeenCalledTimes(3);
      expect(send).toHaveBeenLastCalledWith(zero);
      controls.dispose();
    },
  );

  it("never begins sending while unfocused", () => {
    const events = new EventTarget();
    const send = vi.fn();
    const controls = attachHoldToDrive(events, () => false, send);
    events.dispatchEvent(keyEvent("keydown", "w"));
    controls.press("s");
    controls.dispose();
    expect(send).not.toHaveBeenCalled();
  });

  it("releases by physical key even if modifiers changed the reported key", () => {
    vi.useFakeTimers();
    const events = new EventTarget();
    const send = vi.fn();
    const controls = attachHoldToDrive(events, () => true, send);
    events.dispatchEvent(
      Object.assign(keyEvent("keydown", "w"), { code: "KeyW" }),
    );
    events.dispatchEvent(
      Object.assign(keyEvent("keyup", "Dead"), { code: "KeyW" }),
    );
    vi.advanceTimersByTime(300);
    expect(send).toHaveBeenCalledTimes(2);
    expect(send).toHaveBeenLastCalledWith(zero);
    controls.dispose();
  });
});
