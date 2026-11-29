import type { OperatorSessionState } from "../types/telemetry";

export function parseOperatorSession(
  value: unknown,
): OperatorSessionState | null {
  if (!value || typeof value !== "object" || Array.isArray(value)) return null;
  const payload = value as { client_id?: unknown; owns_control?: unknown };
  if (
    typeof payload.client_id !== "string" ||
    payload.client_id.length === 0 ||
    typeof payload.owns_control !== "boolean"
  ) {
    return null;
  }
  return {
    clientId: payload.client_id,
    ownerClientId: payload.owns_control ? payload.client_id : null,
    ownerPresent: payload.owns_control,
    handoffPending: false,
    ownsControl: payload.owns_control,
  };
}

export function applyOperatorState(
  session: OperatorSessionState | null,
  value: unknown,
): OperatorSessionState | null {
  if (!session || !value || typeof value !== "object" || Array.isArray(value)) {
    return session;
  }
  const owner = value as {
    owner_client_id?: unknown;
    owner_present?: unknown;
    handoff_pending?: unknown;
  };
  if (
    typeof owner.owner_present !== "boolean" ||
    typeof owner.handoff_pending !== "boolean" ||
    (owner.owner_client_id !== null &&
      typeof owner.owner_client_id !== "string")
  ) {
    return session;
  }
  const ownerClientId =
    typeof owner.owner_client_id === "string" ? owner.owner_client_id : null;
  const ownerPresent = owner.owner_present && !owner.handoff_pending;
  return {
    ...session,
    ownerClientId,
    ownerPresent,
    handoffPending: owner.handoff_pending,
    ownsControl: ownerPresent && ownerClientId === session.clientId,
  };
}
