import { useEffect, useRef, useState } from "react";
import { Icon } from "../components/Icon";
import { isRadarReadyMessage } from "./lidarHandshake";

export const LIDAR_RADAR_URL = __LIDAR_RADAR_URL__;
const radarPort = new URL(LIDAR_RADAR_URL).port || "80";
const radarPortArgument =
  radarPort === "8768" ? "" : ` --http-port ${radarPort}`;
const radarOrigin = new URL(LIDAR_RADAR_URL).origin;

function RadarStartInstructions() {
  return (
    <p>
      On Windows, open PowerShell in the mecanum-autonomous-robot folder and run{" "}
      <code>{`& '.\\Start Radar.ps1'${radarPortArgument}`}</code>. On
      Ubuntu/WSL, from the project folder run{" "}
      <code>
        {`PYTHONPATH=ros2_ws/src/vehicle_lidar python3 -m vehicle_lidar.radar${radarPortArgument}`}
      </code>
      . The active Python needs pyserial. If the radar bridge was already
      running, close it and restart it once to load the current control build.
      Then press Reload radar.
    </p>
  );
}

/** Keep the original radar document alive after the first visit, including its heartbeat. */
export function LidarPage({
  active,
  visited,
}: {
  active: boolean;
  visited: boolean;
}) {
  const [revision, setRevision] = useState(0);
  const [readyRevision, setReadyRevision] = useState<number | null>(null);
  const [failedRevision, setFailedRevision] = useState<number | null>(null);
  const radarFrame = useRef<HTMLIFrameElement>(null);
  const ready = readyRevision === revision;
  const failed = !ready && failedRevision === revision;
  const retry = () => setRevision((value) => value + 1);

  useEffect(() => {
    if (!visited) return;
    const frameWindow = radarFrame.current?.contentWindow ?? null;
    let disposed = false;
    const timeout = window.setTimeout(() => {
      if (!disposed) setFailedRevision(revision);
    }, 8000);
    const handleMessage = (event: MessageEvent) => {
      if (
        disposed ||
        radarFrame.current?.contentWindow !== frameWindow ||
        !isRadarReadyMessage(event, radarOrigin, frameWindow)
      ) {
        return;
      }
      window.clearTimeout(timeout);
      setReadyRevision(revision);
    };
    window.addEventListener("message", handleMessage);
    // Covers a child that initialized before the effect subscribed.
    frameWindow?.postMessage({ type: "lds02rr-radar:probe" }, radarOrigin);
    return () => {
      disposed = true;
      window.clearTimeout(timeout);
      window.removeEventListener("message", handleMessage);
    };
  }, [revision, visited]);

  if (!visited) return null;

  return (
    <section className="lidar-page" hidden={!active} aria-label="LiDAR radar">
      <div className="lidar-toolbar">
        <div>
          <strong>Radar LDS02RR · D3 PWM / D4 RX (GPIO6 / GPIO7)</strong>
          <p>Refresh the USB port, Connect, then explicitly Start scan.</p>
        </div>
        <div className="lidar-actions">
          <button type="button" className="button" onClick={retry}>
            Reload radar
          </button>
          <a
            className="button"
            href={LIDAR_RADAR_URL}
            target="_blank"
            rel="noopener noreferrer"
          >
            Open in new tab <Icon name="arrow" size={14} />
          </a>
        </div>
      </div>
      <details className="lidar-help">
        <summary>
          Radar blank, stale or not connected? How to run the USB bridge
        </summary>
        <div>
          <RadarStartInstructions />
          <p>
            The radar bridge at <a href={LIDAR_RADAR_URL}>{LIDAR_RADAR_URL}</a>{" "}
            runs on the same machine as this browser. Only this bridge may hold
            the USB port: close any serial monitor and do not start another USB
            bridge. The Wi-Fi/ROS status in the header does not reflect the
            LiDAR connection.
          </p>
        </div>
      </details>
      <p className="lidar-session-note">
        This tab keeps its connection while you switch dashboard pages. Press
        Stop motor in the radar before reloading, closing the page or
        unplugging; Freeze only pauses the display. LiDAR status lives inside
        the radar — the header Wi-Fi status does not confirm USB or motor.
      </p>
      <div className={`lidar-radar-shell ${ready ? "is-ready" : "is-pending"}`}>
        {!ready && (
          <div
            className={`lidar-radar-placeholder ${failed ? "is-unavailable" : ""}`}
            role={failed ? "alert" : "status"}
          >
            <Icon name={failed ? "alert" : "lidar"} size={26} />
            <h3>
              {failed ? "Radar interface did not load" : "Opening LiDAR radar…"}
            </h3>
            <p>
              {failed
                ? "The radar bridge did not respond. Check the backend on this machine at "
                : "Waiting for the radar interface at "}
              <a
                href={LIDAR_RADAR_URL}
                target="_blank"
                rel="noopener noreferrer"
              >
                {LIDAR_RADAR_URL}
              </a>
              .
            </p>
            {failed ? (
              <>
                <RadarStartInstructions />
                <div className="lidar-actions">
                  <button type="button" className="button" onClick={retry}>
                    Retry radar
                  </button>
                </div>
              </>
            ) : (
              <p>
                Waits up to 8 seconds. USB and motor control happen only inside
                the radar once it has loaded.
              </p>
            )}
          </div>
        )}
        <iframe
          key={revision}
          ref={radarFrame}
          className="lidar-radar-frame"
          title="LDS02RR radar — USB and TB6612 motor control"
          src={LIDAR_RADAR_URL}
          loading="eager"
          referrerPolicy="no-referrer"
          aria-hidden={!ready}
          tabIndex={ready ? 0 : -1}
          onLoad={(event) =>
            event.currentTarget.contentWindow?.postMessage(
              { type: "lds02rr-radar:probe" },
              radarOrigin,
            )
          }
        />
      </div>
    </section>
  );
}
