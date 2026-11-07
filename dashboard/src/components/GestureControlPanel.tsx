import { useCallback, useEffect, useRef, useState } from "react";
import {
  FilesetResolver,
  HandLandmarker,
  type NormalizedLandmark,
} from "@mediapipe/tasks-vision";
import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
} from "../types/telemetry";
import {
  classifyHands,
  GestureCommandClient,
  GestureStabilizer,
  type GestureControlMode,
  type GestureObservation,
  type MotionGesture,
} from "../services/gestureControl";
import { Icon } from "./Icon";
import { Panel } from "./ui";
import { describeControlSelection } from "../lib/operatorStatus";
import { gestureLeaseLabel, robotDriveLabel } from "../lib/manualControlStatus";

type ResourceState = "starting" | "ready" | "error";

const EMPTY_OBSERVATION: GestureObservation = {
  state: "no-hand",
  fingerCount: 0,
  command: 0,
};

function readinessMessage(
  source: DataSource,
  connection: ConnectionState,
  telemetry: RobotTelemetry | null,
  fresh: boolean,
  cameraState: ResourceState,
  modelState: ResourceState,
): string {
  if (source !== "esp32")
    return "Use the local Vite dashboard for camera drive.";
  if (cameraState !== "ready") return "Camera preview must be ready first.";
  if (modelState !== "ready") return "Hand model is still loading.";
  if (connection !== "connected" || !fresh || !telemetry)
    return "Waiting for fresh robot telemetry.";
  if (telemetry.gesture?.available !== true)
    return "Configure the robot Wi-Fi SSID and check the firmware service.";
  if (telemetry.driveCalibrationReady !== true)
    return "Drive calibration is locked in firmware.";
  if (
    telemetry.hardware.motorDriver !== true ||
    telemetry.hardware.motorDriverIoOk !== true
  )
    return "Motor driver is not ready.";
  if (telemetry.hardware.heartbeatAlive !== true)
    return "Firmware heartbeat is not ready.";
  if (telemetry.hardware.ps4Connected === true)
    return "PS4 controller has priority. Disconnect it to arm camera control.";
  return "Ready for an explicit arm action.";
}

function drawHands(
  canvas: HTMLCanvasElement | null,
  video: HTMLVideoElement,
  hands: NormalizedLandmark[][],
): void {
  if (!canvas || video.videoWidth === 0 || video.videoHeight === 0) return;
  if (canvas.width !== video.videoWidth) canvas.width = video.videoWidth;
  if (canvas.height !== video.videoHeight) canvas.height = video.videoHeight;
  const context = canvas.getContext("2d");
  if (!context) return;
  context.clearRect(0, 0, canvas.width, canvas.height);
  context.lineWidth = Math.max(2, canvas.width / 220);
  context.lineCap = "round";
  context.strokeStyle = "rgba(171, 247, 76, 0.9)";
  context.fillStyle = "#e0ff9f";
  for (const landmarks of hands) {
    context.beginPath();
    for (const connection of HandLandmarker.HAND_CONNECTIONS) {
      const start = landmarks[connection.start];
      const end = landmarks[connection.end];
      if (!start || !end) continue;
      context.moveTo(start.x * canvas.width, start.y * canvas.height);
      context.lineTo(end.x * canvas.width, end.y * canvas.height);
    }
    context.stroke();
    for (const point of landmarks) {
      context.beginPath();
      context.arc(
        point.x * canvas.width,
        point.y * canvas.height,
        Math.max(2, canvas.width / 180),
        0,
        Math.PI * 2,
      );
      context.fill();
    }
  }
}

function clearOverlay(
  canvas: HTMLCanvasElement | null,
  video: HTMLVideoElement | null,
): void {
  if (video) drawHands(canvas, video, []);
}

function commandLabel(command: MotionGesture): string {
  if (command === 1) return "Forward";
  if (command === 2) return "Reverse";
  return "Stop";
}

function detectionLabel(observation: GestureObservation): string {
  if (observation.state === "no-hand") return "No hand · stop";
  if (observation.state === "multiple-hands") return "Multiple hands · stop";
  const noun = observation.fingerCount === 1 ? "finger" : "fingers";
  return String(observation.fingerCount) + " raised " + noun;
}

export function GestureControlPanel({
  source,
  connection,
  telemetry,
}: {
  source: DataSource;
  connection: ConnectionState;
  telemetry: RobotTelemetry | null;
}) {
  const localControl = source === "esp32" && window.location.port !== "8765";
  const videoRef = useRef<HTMLVideoElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const clientRef = useRef<GestureCommandClient | null>(null);
  const stabilizerRef = useRef(new GestureStabilizer());
  const armedRef = useRef(false);
  const armConfirmedRef = useRef(false);
  const leaseMayBeActiveRef = useRef(false);
  const controlModeRef = useRef<GestureControlMode>("ps4");
  const ps4ResetSentRef = useRef(false);
  const modeRequestIdRef = useRef(0);
  const readyRef = useRef(false);
  const disarmRef = useRef<(message?: string) => void>(() => undefined);
  const mountedRef = useRef(false);
  const [cameraState, setCameraState] = useState<ResourceState>(
    localControl ? "starting" : "error",
  );
  const [modelState, setModelState] = useState<ResourceState>(
    localControl ? "starting" : "error",
  );
  const [controlMode, setControlMode] = useState<GestureControlMode>("ps4");
  const [modeBusy, setModeBusy] = useState(false);
  const [armed, setArmed] = useState(false);
  const [firmwareConfirmed, setFirmwareConfirmed] = useState(false);
  const [networkError, setNetworkError] = useState<string | null>(null);
  const [sessionNotice, setSessionNotice] = useState<string | null>(null);
  const [observation, setObservation] =
    useState<GestureObservation>(EMPTY_OBSERVATION);
  const [command, setCommand] = useState<MotionGesture>(0);
  const [now, setNow] = useState(Date.now());

  const fresh =
    connection === "connected" &&
    telemetry !== null &&
    now - telemetry.receivedAt <= 1_100;
  const robotReady =
    localControl &&
    fresh &&
    telemetry?.gesture?.available === true &&
    telemetry.driveCalibrationReady === true &&
    telemetry.hardware.motorDriver === true &&
    telemetry.hardware.motorDriverIoOk === true &&
    telemetry.hardware.heartbeatAlive === true &&
    telemetry.hardware.ps4Connected !== true;
  const armMessage = readinessMessage(
    localControl ? "esp32" : "ros2",
    connection,
    telemetry,
    fresh,
    cameraState,
    modelState,
  );
  const canSelectCamera =
    robotReady && cameraState === "ready" && modelState === "ready";
  const cameraModeDisabled =
    !localControl || modeBusy || controlMode === "camera" || !canSelectCamera;
  const cameraDisabledReason = !localControl
    ? armMessage
    : modeBusy
      ? "Wait for the current control mode switch to finish."
      : controlMode === "camera"
        ? "Camera mode is already selected. Return to PS4 before selecting it again."
        : !canSelectCamera
          ? armMessage
          : null;
  const readinessChecks = [
    localControl,
    cameraState === "ready",
    modelState === "ready",
    fresh,
    telemetry?.gesture?.available === true,
    telemetry?.driveCalibrationReady === true,
    telemetry?.hardware.motorDriver === true,
    telemetry?.hardware.motorDriverIoOk === true,
    telemetry?.hardware.heartbeatAlive === true,
    telemetry?.hardware.ps4Connected === false,
  ];
  const readyCheckCount = readinessChecks.filter(Boolean).length;
  const controlSelectionLabel = describeControlSelection({
    localControl,
    controlMode,
    fresh,
    ps4Connected: telemetry?.hardware.ps4Connected,
    armed,
    firmwareConfirmed,
  });
  readyRef.current = robotReady;

  const disarm = useCallback((message?: string) => {
    const returnToPs4 =
      controlModeRef.current === "camera" || leaseMayBeActiveRef.current;
    armedRef.current = false;
    armConfirmedRef.current = false;
    setArmed(false);
    setFirmwareConfirmed(false);
    controlModeRef.current = "ps4";
    setControlMode("ps4");
    stabilizerRef.current.reset();
    setCommand(0);
    leaseMayBeActiveRef.current = false;
    if (returnToPs4) {
      const requestId = ++modeRequestIdRef.current;
      setModeBusy(true);
      void clientRef.current
        ?.mode("ps4")
        .catch((error) => {
          setNetworkError(
            error instanceof Error
              ? error.message
              : "Unable to select PS4 mode.",
          );
        })
        .finally(() => {
          if (requestId === modeRequestIdRef.current) setModeBusy(false);
        });
    }
    if (message) setSessionNotice(message);
  }, []);
  disarmRef.current = disarm;

  if (!clientRef.current) {
    clientRef.current = new GestureCommandClient(
      (input, init) => window.fetch(input, init),
      (error) => {
        armedRef.current = false;
        armConfirmedRef.current = false;
        leaseMayBeActiveRef.current = false;
        setArmed(false);
        setFirmwareConfirmed(false);
        controlModeRef.current = "ps4";
        setControlMode("ps4");
        setModeBusy(false);
        stabilizerRef.current.reset();
        setCommand(0);
        setNetworkError(error.message);
        setSessionNotice("Command link failed. Gesture control is disarmed.");
      },
    );
  }

  useEffect(() => {
    const timer = globalThis.setInterval(() => setNow(Date.now()), 250);
    return () => globalThis.clearInterval(timer);
  }, []);

  useEffect(() => {
    if (
      !localControl ||
      connection !== "connected" ||
      telemetry?.receivedAt == null ||
      ps4ResetSentRef.current
    ) {
      return;
    }
    ps4ResetSentRef.current = true;
    const requestId = ++modeRequestIdRef.current;
    controlModeRef.current = "ps4";
    setControlMode("ps4");
    setModeBusy(true);
    void clientRef.current
      ?.mode("ps4")
      .catch((error) => {
        setNetworkError(
          error instanceof Error ? error.message : "Unable to select PS4 mode.",
        );
      })
      .finally(() => {
        if (requestId === modeRequestIdRef.current) setModeBusy(false);
      });
  }, [localControl, connection, telemetry?.receivedAt]);

  useEffect(() => {
    if (armed && !robotReady) {
      disarm("Robot telemetry or safety interlock changed. Drive stopped.");
    }
  }, [armed, robotReady, disarm]);

  useEffect(() => {
    if (!localControl) return;

    let disposed = false;
    let cameraFailed = false;
    let stream: MediaStream | null = null;
    let landmarker: HandLandmarker | null = null;
    let animationFrame = 0;
    let lastDetectionAt = 0;
    let lastTimestamp = 0;
    let lastVideoTime = -1;
    let lastFreshFrameAt = 0;
    const videoElement = videoRef.current;
    const canvasElement = canvasRef.current;

    const stopTracks = () => {
      stream?.getTracks().forEach((track) => track.stop());
      stream = null;
    };

    const failCamera = (message: string) => {
      if (disposed || cameraFailed) return;
      cameraFailed = true;
      cancelAnimationFrame(animationFrame);
      setCameraState("error");
      setNetworkError(message);
      disarmRef.current(message + " Gesture drive is disarmed.");
      landmarker?.close();
      landmarker = null;
      videoElement?.pause();
      stopTracks();
    };

    const processFrame = (frameTime: number) => {
      if (disposed || document.hidden) return;
      const video = videoRef.current;
      if (landmarker && video) {
        const hasFrame = video.readyState >= HTMLMediaElement.HAVE_CURRENT_DATA;
        let frameAdvanced = false;
        if (hasFrame) {
          frameAdvanced = video.currentTime !== lastVideoTime;
        }
        if (frameAdvanced) {
          lastVideoTime = video.currentTime;
          lastFreshFrameAt = frameTime;
        } else if (lastFreshFrameAt === 0) {
          lastFreshFrameAt = frameTime;
        }
        if (frameTime - lastFreshFrameAt >= 300) {
          failCamera("Camera frames stopped updating.");
          return;
        }
        if (hasFrame && frameAdvanced && frameTime - lastDetectionAt >= 85) {
          lastDetectionAt = frameTime;
          try {
            lastTimestamp = Math.max(Math.round(frameTime), lastTimestamp + 1);
            const result = landmarker.detectForVideo(video, lastTimestamp);
            drawHands(canvasRef.current, video, result.landmarks);
            const next = classifyHands(result.landmarks);
            setObservation(next);
            const stableCommand = stabilizerRef.current.update(next.command);
            setCommand(stableCommand);
            if (armedRef.current && armConfirmedRef.current) {
              if (!readyRef.current) {
                disarmRef.current(
                  "Robot telemetry is stale or a safety interlock changed.",
                );
              } else {
                clientRef.current?.command(stableCommand);
              }
            }
          } catch (error) {
            landmarker?.close();
            landmarker = null;
            clearOverlay(canvasRef.current, video);
            setModelState("error");
            setNetworkError(
              error instanceof Error ? error.message : "Hand detection failed.",
            );
            disarmRef.current("Hand detection stopped. Gesture drive is off.");
            return;
          }
        }
      }
      animationFrame = requestAnimationFrame(processFrame);
    };

    const onVisibilityChange = () => {
      if (document.hidden) {
        cancelAnimationFrame(animationFrame);
        disarmRef.current("Dashboard hidden. Gesture drive is disarmed.");
      } else if (landmarker && !disposed) {
        animationFrame = requestAnimationFrame(processFrame);
      }
    };

    const initialize = async () => {
      try {
        if (!navigator.mediaDevices?.getUserMedia) {
          throw new Error(
            "Camera access requires localhost and browser permission.",
          );
        }
        stream = await navigator.mediaDevices.getUserMedia({
          audio: false,
          video: {
            facingMode: "user",
            width: { ideal: 640 },
            height: { ideal: 480 },
            frameRate: { ideal: 15, max: 24 },
          },
        });
        if (disposed) {
          stopTracks();
          return;
        }
        const video = videoRef.current;
        if (!video) throw new Error("Camera preview is unavailable.");
        video.srcObject = stream;
        stream.getVideoTracks().forEach((track) => {
          track.addEventListener("ended", () => {
            failCamera("Camera stopped or was disconnected.");
          });
          track.addEventListener("mute", () => {
            failCamera("Camera feed paused.");
          });
        });
        await video.play();
        lastVideoTime = video.currentTime;
        lastFreshFrameAt = performance.now();
        if (disposed) {
          stopTracks();
          return;
        }
        setCameraState("ready");

        setModelState("starting");
        const files = await FilesetResolver.forVisionTasks(
          "/mediapipe/wasm",
          false,
        );
        landmarker = await HandLandmarker.createFromOptions(files, {
          baseOptions: { modelAssetPath: "/mediapipe/hand_landmarker.task" },
          runningMode: "VIDEO",
          numHands: 2,
          minHandDetectionConfidence: 0.55,
          minHandPresenceConfidence: 0.5,
          minTrackingConfidence: 0.5,
        });
        if (disposed) {
          landmarker.close();
          landmarker = null;
          stopTracks();
          return;
        }
        setModelState("ready");
        setNetworkError(null);
        animationFrame = requestAnimationFrame(processFrame);
      } catch (error) {
        if (disposed) return;
        const message =
          error instanceof Error
            ? error.message
            : "Camera or hand model failed.";
        setNetworkError(message);
        if (!stream) setCameraState("error");
        else setModelState("error");
        clearOverlay(canvasElement, videoElement);
        disarmRef.current("Camera or model failed. Gesture drive is off.");
        stopTracks();
      }
    };

    mountedRef.current = true;
    document.addEventListener("visibilitychange", onVisibilityChange);
    void initialize();
    return () => {
      disposed = true;
      mountedRef.current = false;
      cancelAnimationFrame(animationFrame);
      document.removeEventListener("visibilitychange", onVisibilityChange);
      disarmRef.current();
      stopTracks();
      if (videoElement) {
        videoElement.pause();
        videoElement.srcObject = null;
      }
      landmarker?.close();
      clearOverlay(canvasElement, videoElement);
    };
  }, [localControl]);

  const selectMode = async (mode: GestureControlMode) => {
    if (!localControl || !clientRef.current) return;
    if (mode === "camera" && (modeBusy || !canSelectCamera)) return;
    if (mode === "ps4" && controlMode === "ps4" && !modeBusy) return;

    const requestId = ++modeRequestIdRef.current;
    setModeBusy(true);
    setNetworkError(null);
    setSessionNotice(null);
    if (mode === "ps4") {
      armedRef.current = false;
      armConfirmedRef.current = false;
      leaseMayBeActiveRef.current = false;
      setArmed(false);
      setFirmwareConfirmed(false);
      controlModeRef.current = "ps4";
      setControlMode("ps4");
    } else {
      controlModeRef.current = "camera";
      leaseMayBeActiveRef.current = true;
    }
    try {
      await clientRef.current.mode(mode);
      if (!mountedRef.current || document.hidden) {
        await clientRef.current.mode("ps4");
        return;
      }
      if (mode === "ps4") {
        setSessionNotice("PS4 mode selected. Gesture drive is disarmed.");
        return;
      }

      await clientRef.current.arm();
      if (!readyRef.current || document.hidden) {
        await clientRef.current.mode("ps4");
        controlModeRef.current = "ps4";
        leaseMayBeActiveRef.current = false;
        setControlMode("ps4");
        return;
      }
      controlModeRef.current = "camera";
      armedRef.current = true;
      armConfirmedRef.current = true;
      leaseMayBeActiveRef.current = true;
      setControlMode("camera");
      setArmed(true);
      setFirmwareConfirmed(true);
      setSessionNotice("Camera mode armed. One or two fingers move the robot.");
    } catch (error) {
      controlModeRef.current = "ps4";
      armedRef.current = false;
      armConfirmedRef.current = false;
      leaseMayBeActiveRef.current = false;
      setControlMode("ps4");
      setArmed(false);
      setFirmwareConfirmed(false);
      if (
        error instanceof Error &&
        (error.message === "Mode request was replaced" ||
          error.message === "Mode change cancelled camera arm")
      ) {
        return;
      }
      setNetworkError(
        error instanceof Error
          ? error.message
          : "Robot refused the requested control mode.",
      );
    } finally {
      if (requestId === modeRequestIdRef.current) setModeBusy(false);
    }
  };

  const setupStatus = !localControl
    ? "Local Vite only"
    : cameraState === "error"
      ? "Camera unavailable"
      : cameraState !== "ready"
        ? "Starting camera"
        : modelState === "error"
          ? "Model unavailable"
          : modelState !== "ready"
            ? "Loading hand model"
            : modeBusy
              ? "Switching control mode"
              : controlMode === "camera" && armed
                ? firmwareConfirmed
                  ? "Gesture drive armed"
                  : "Confirming firmware arm"
                : controlMode === "camera"
                  ? "Camera mode · disarmed"
                  : "PS4 mode · gesture drive off";
  return (
    <div className="gesture-layout">
      <ol className="control-sequence" aria-label="Manual control sequence">
        <li className={canSelectCamera ? "is-ready" : "needs-attention"}>
          <span>1</span>
          <div>
            <strong>Check readiness</strong>
            <small>
              {localControl
                ? `${readyCheckCount} of ${readinessChecks.length} checks ready`
                : "Local Vite session required"}
            </small>
          </div>
        </li>
        <li className={controlMode === "camera" ? "is-active" : ""}>
          <span>2</span>
          <div>
            <strong>Select Camera</strong>
            <small>
              {controlMode === "camera"
                ? "Camera mode selected"
                : canSelectCamera
                  ? "Ready when you select it"
                  : "Blocked until checks pass"}
            </small>
          </div>
        </li>
        <li className={armed && firmwareConfirmed ? "is-active" : ""}>
          <span>3</span>
          <div>
            <strong>Monitor or return</strong>
            <small>{controlSelectionLabel}</small>
          </div>
        </li>
      </ol>
      <div className="gesture-rail">
        <Panel
          title="Drive interlock"
          subtitle="PS4 is default. Select Camera to arm after interlocks are ready."
          icon="server"
          className="gesture-interlock-panel"
        >
          <div className="gesture-checks">
            <div
              className={
                cameraState === "ready"
                  ? "is-ready"
                  : localControl && cameraState === "error"
                    ? "is-error"
                    : ""
              }
            >
              <i /> <span>Laptop camera</span>
              <strong>
                {cameraState === "ready"
                  ? "READY"
                  : !localControl
                    ? "N/A"
                    : cameraState === "error"
                      ? "ERROR"
                      : "WAIT"}
              </strong>
            </div>
            <div
              className={
                modelState === "ready"
                  ? "is-ready"
                  : localControl && modelState === "error"
                    ? "is-error"
                    : ""
              }
            >
              <i /> <span>Hand model</span>
              <strong>
                {modelState === "ready"
                  ? "LOCAL"
                  : !localControl
                    ? "N/A"
                    : modelState === "error"
                      ? "ERROR"
                      : "WAIT"}
              </strong>
            </div>
            <div
              className={
                fresh
                  ? "is-ready"
                  : connection === "disconnected"
                    ? "is-error"
                    : connection === "stale"
                      ? "is-warning"
                      : ""
              }
            >
              <i /> <span>Robot telemetry</span>
              <strong>
                {fresh
                  ? "FRESH"
                  : connection === "stale"
                    ? "STALE"
                    : connection === "disconnected"
                      ? "OFFLINE"
                      : "WAIT"}
              </strong>
            </div>
            <div
              className={
                telemetry?.hardware.motorDriverIoOk === true
                  ? "is-ready"
                  : telemetry?.hardware.motorDriverIoOk === false
                    ? "is-error"
                    : ""
              }
            >
              <i /> <span>Motor driver I/O</span>
              <strong>
                {telemetry?.hardware.motorDriverIoOk === true
                  ? "READY"
                  : telemetry?.hardware.motorDriverIoOk === false
                    ? "FAULT"
                    : "WAIT"}
              </strong>
            </div>
            <div
              className={
                telemetry?.hardware.ps4Connected === false
                  ? "is-ready"
                  : telemetry?.hardware.ps4Connected === true
                    ? "is-warning"
                    : ""
              }
            >
              <i /> <span>PS4 priority</span>
              <strong>
                {telemetry?.hardware.ps4Connected === true
                  ? "ACTIVE"
                  : telemetry?.hardware.ps4Connected === false
                    ? "CLEAR"
                    : "WAIT"}
              </strong>
            </div>
          </div>

          <span className="gesture-mode-label">Control mode</span>
          <div
            className="gesture-mode-switch"
            role="group"
            aria-label="Robot control mode"
          >
            <button
              type="button"
              className={controlMode === "ps4" ? "is-selected" : ""}
              aria-pressed={controlMode === "ps4"}
              disabled={!localControl || (controlMode === "ps4" && !modeBusy)}
              onClick={() => void selectMode("ps4")}
            >
              <strong>PS4</strong>
              <small>
                {controlMode === "camera" ? "SAFE RETURN" : "DEFAULT"}
              </small>
            </button>
            <button
              type="button"
              className={controlMode === "camera" ? "is-selected" : ""}
              aria-pressed={controlMode === "camera"}
              disabled={cameraModeDisabled}
              aria-describedby="camera-mode-reason"
              onClick={() => void selectMode("camera")}
            >
              <strong>CAMERA</strong>
              <small>{modeBusy ? "SWITCHING" : "1 / 2 FINGERS"}</small>
            </button>
          </div>
          <p
            className={`gesture-hint ${cameraDisabledReason ? "is-blocked" : "is-ready"}`}
            id="camera-mode-reason"
          >
            {cameraDisabledReason ??
              "All safety checks are ready. Select Camera to send the explicit arm request."}
          </p>
          <p className="gesture-return-note">
            Selecting PS4 stops gesture commands and releases the camera control
            lease.
          </p>
          {controlMode === "camera" && !armed && !modeBusy && (
            <p className="gesture-hint">
              Camera mode is selected. Hold one or two fingers in view to drive.
            </p>
          )}
          {sessionNotice && (
            <p
              className={`gesture-session-note ${networkError !== null || cameraState === "error" || modelState === "error" ? "is-warning" : ""}`}
              role="status"
            >
              {sessionNotice}
            </p>
          )}
          {networkError && (
            <p className="gesture-error" role="alert">
              {networkError}
            </p>
          )}
        </Panel>
      </div>
      <Panel
        title="Gesture camera"
        subtitle="Local hand detection · frames stay on this laptop"
        icon="control"
        className="gesture-camera-panel"
        action={
          <span className={"gesture-state-chip" + (armed ? " is-armed" : "")}>
            <i /> {setupStatus}
          </span>
        }
      >
        <div className="gesture-camera-stage">
          <video
            ref={videoRef}
            className="gesture-video"
            autoPlay
            playsInline
            muted
            aria-label="Laptop camera preview"
          />
          <canvas
            ref={canvasRef}
            className="gesture-landmarks"
            aria-hidden="true"
          />
          <div className="camera-topline">
            <span className="camera-feed-tag">
              <i /> CAMERA / LOCAL
              {cameraState === "ready" ? " · PREVIEW ON" : ""}
            </span>
            <span className="camera-drive-status">
              {gestureLeaseLabel(armed, firmwareConfirmed).toUpperCase()}
              {" · "}
              {robotDriveLabel(telemetry, fresh).toUpperCase()}
            </span>
          </div>
          {cameraState !== "ready" && (
            <div className="camera-overlay-message">
              <span className="camera-overlay-icon">
                <Icon name={cameraState === "error" ? "alert" : "sensors"} />
              </span>
              <strong>
                {cameraState === "error"
                  ? localControl
                    ? "Camera unavailable"
                    : "Local control unavailable"
                  : "Starting camera preview"}
              </strong>
              <small>
                {cameraState === "error"
                  ? localControl
                    ? "Allow camera access, then reload Manual Control."
                    : "ROS gateway sessions are read-only. Use the local dashboard for gesture control."
                  : "Allow browser access to the laptop camera."}
              </small>
            </div>
          )}
          <div className="camera-command-overlay">
            <span>DETECTED</span>
            <strong>
              {observation.state === "no-hand"
                ? "—"
                : observation.state === "multiple-hands"
                  ? "×"
                  : observation.fingerCount}
            </strong>
            <small>{detectionLabel(observation)}</small>
          </div>
          <div className="camera-frame-footer">
            <span>{commandLabel(command).toUpperCase()}</span>
            <span>
              {command === 1 ? "+" : command === 2 ? "−" : "0"} · firmware speed
              cap
            </span>
          </div>
        </div>
        <div className="gesture-camera-foot">
          <span>1 finger · forward</span>
          <span>2 fingers · reverse</span>
          <span>0, 3+ or multiple hands · stop</span>
        </div>
      </Panel>

      <Panel
        title="Gesture map"
        subtitle="Motion starts after two stable frames. Stop is immediate."
        icon="activity"
        className="gesture-map-panel"
      >
        <div className="gesture-map-row">
          <span className="gesture-count-badge">1</span>
          <span>One raised finger</span>
          <strong>FORWARD</strong>
        </div>
        <div className="gesture-map-row">
          <span className="gesture-count-badge">2</span>
          <span>Two raised fingers</span>
          <strong>REVERSE</strong>
        </div>
        <div className="gesture-map-row is-stop">
          <span className="gesture-count-badge">0</span>
          <span>No hand or other count</span>
          <strong>STOP</strong>
        </div>
        <div className="gesture-speed-limit">
          <span>Firmware speed cap</span>
          <strong>
            {telemetry?.gesture?.speedLimitMps !== null &&
            telemetry?.gesture?.speedLimitMps !== undefined
              ? telemetry.gesture.speedLimitMps.toFixed(3) + " m/s"
              : "50% PS4 max"}
          </strong>
        </div>
      </Panel>
    </div>
  );
}
