export function createRadarApi({
  token,
  fetcher = globalThis.fetch.bind(globalThis),
  timeoutMs = 2500,
} = {}) {
  let latestActionId = 0;
  let activeStartController = null;
  let stateSession = null;
  let lastStateGeneration = null;

  async function request(path, data, outerSignal) {
    const controller = new AbortController();
    let timedOut = false;
    const cancel = () => controller.abort();
    if (outerSignal) {
      if (outerSignal.aborted) controller.abort();
      else outerSignal.addEventListener("abort", cancel, { once: true });
    }
    const timer = setTimeout(() => {
      timedOut = true;
      controller.abort();
    }, timeoutMs);
    try {
      const response = await fetcher(path, {
        method: data ? "POST" : "GET",
        cache: "no-store",
        headers: data
          ? {
              "Content-Type": "application/json",
              "X-Radar-Token": token,
            }
          : {},
        body: data ? JSON.stringify(data) : undefined,
        signal: controller.signal,
      });
      const result = await response.json();
      if (!response.ok) {
        const error = new Error(
          result.error || "Unable to complete the request.",
        );
        error.status = response.status;
        throw error;
      }
      return result;
    } catch (error) {
      if (timedOut) {
        throw new Error(
          data?.action === "stop"
            ? "STOP timed out; the board has not confirmed motor state. Check status before taking further action."
            : "The radar bridge did not respond before the timeout. Check the connection, then try again.",
        );
      }
      if (outerSignal?.aborted) {
        throw new Error("Request superseded by a newer action.");
      }
      throw error instanceof Error
        ? error
        : new Error("Unable to complete the radar request.");
    } finally {
      clearTimeout(timer);
      outerSignal?.removeEventListener("abort", cancel);
    }
  }

  function command(action, expectedGeneration) {
    if (action !== "start" && action !== "stop") {
      throw new Error("Unsupported motor command.");
    }
    const id = ++latestActionId;
    if (action === "stop") activeStartController?.abort();
    const controller = new AbortController();
    const body = { action };
    if (action === "start") body.expected_generation = expectedGeneration;
    if (action === "start") activeStartController = controller;
    const promise = request("/api/command", body, controller.signal)
      .then((data) => ({
        id,
        data,
        current: id === latestActionId,
      }))
      .catch((error) => ({
        id,
        error,
        current: id === latestActionId,
      }))
      .finally(() => {
        if (activeStartController === controller) activeStartController = null;
      });
    return { id, promise };
  }

  function invalidateActions() {
    latestActionId += 1;
    activeStartController?.abort();
    activeStartController = null;
  }

  function acceptState(snapshot) {
    if (
      !snapshot ||
      typeof snapshot.session_id !== "string" ||
      !Number.isInteger(snapshot.command_generation)
    ) {
      return { accepted: false, newSession: false };
    }
    const newSession = snapshot.session_id !== stateSession;
    if (newSession) {
      invalidateActions();
      stateSession = snapshot.session_id;
      lastStateGeneration = snapshot.command_generation;
      return { accepted: true, newSession: true };
    }
    if (
      lastStateGeneration !== null &&
      snapshot.command_generation < lastStateGeneration
    ) {
      return { accepted: false, newSession: false };
    }
    lastStateGeneration = snapshot.command_generation;
    return { accepted: true, newSession: false };
  }

  return {
    request,
    command,
    acceptState,
    isCurrentAction: (id) => id === latestActionId,
  };
}
