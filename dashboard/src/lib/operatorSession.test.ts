import { expect, it } from "vitest";
import { applyOperatorState, parseOperatorSession } from "./operatorSession";

it("tracks a Dashboard lease through claim, ownership and handoff", () => {
  const session = parseOperatorSession({
    client_id: "dashboard:one",
    owns_control: false,
  });
  expect(session).toMatchObject({
    clientId: "dashboard:one",
    ownerClientId: null,
    ownerPresent: false,
    handoffPending: false,
    ownsControl: false,
  });

  const owned = applyOperatorState(session, {
    owner_client_id: "dashboard:one",
    owner_present: true,
    handoff_pending: false,
  });
  expect(owned?.ownsControl).toBe(true);

  const handoff = applyOperatorState(owned, {
    owner_client_id: "dashboard:one",
    owner_present: false,
    handoff_pending: true,
  });
  expect(handoff).toMatchObject({
    handoffPending: true,
    ownsControl: false,
  });
});

it("keeps invalid or unrelated session messages read-only", () => {
  expect(
    parseOperatorSession({ client_id: "", owns_control: true }),
  ).toBeNull();
  expect(
    parseOperatorSession({ client_id: "dashboard:one", owns_control: 1 }),
  ).toBeNull();
  expect(applyOperatorState(null, { owner_present: true })).toBeNull();
});
