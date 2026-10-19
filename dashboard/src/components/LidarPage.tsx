import { useEffect, useRef, useState } from "react";
import { Icon } from "./Icon";
import { isRadarReadyMessage } from "./lidarHandshake";

export const LIDAR_RADAR_URL = __LIDAR_RADAR_URL__;
const radarPort = new URL(LIDAR_RADAR_URL).port || "80";
const radarPortArgument =
  radarPort === "8768" ? "" : ` --http-port ${radarPort}`;
const radarOrigin = new URL(LIDAR_RADAR_URL).origin;

function RadarStartInstructions() {
  return (
    <p>
      Trên Windows, mở PowerShell tại thư mục mecanum-autonomous-robot rồi chạy{" "}
      <code>{`& '.\\Start Radar.ps1'${radarPortArgument}`}</code>. Trên
      Ubuntu/WSL, từ thư mục dự án chạy{" "}
      <code>
        {`PYTHONPATH=ros2_ws/src/vehicle_lidar python3 -m vehicle_lidar.radar${radarPortArgument}`}
      </code>
      . Cần pyserial trong Python đang dùng. Nếu cầu radar đã mở từ trước, hãy
      đóng và khởi động lại một lần để tải phiên bản điều khiển mới. Sau đó bấm
      Tải lại radar.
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
          <strong>Radar LDS02RR · M4 / A1 (GPIO2)</strong>
          <p>
            Giao diện radar · Làm mới cổng USB, Kết nối, rồi chủ động bấm Bắt
            đầu quét.
          </p>
        </div>
        <div className="lidar-actions">
          <button type="button" onClick={retry}>
            Tải lại radar
          </button>
          <a href={LIDAR_RADAR_URL} target="_blank" rel="noopener noreferrer">
            Mở riêng <Icon name="arrow" size={15} />
          </a>
        </div>
      </div>
      <details className="lidar-help">
        <summary>
          Radar trống, dữ liệu cũ hoặc chưa kết nối? Xem cách chạy cầu USB
        </summary>
        <div>
          <RadarStartInstructions />
          <p>
            Cầu radar tại <a href={LIDAR_RADAR_URL}>{LIDAR_RADAR_URL}</a> chạy
            trên cùng máy với trình duyệt. Chỉ cầu này được giữ USB; đóng serial
            monitor và không chạy thêm USB bridge. Trạng thái Wi-Fi/ROS ở đầu
            trang không quyết định kết nối LiDAR.
          </p>
        </div>
      </details>
      <p className="lidar-session-note">
        Tab này giữ kết nối khi chuyển trang trong dashboard. Bấm Dừng motor
        trong radar trước khi tải lại, đóng trang hoặc tháo dây; Đóng băng hình
        chỉ dừng hiển thị. LiDAR có trạng thái riêng trong radar; trạng thái
        Wi-Fi ở đầu dashboard không xác nhận USB hoặc motor.
      </p>
      <div className={`lidar-radar-shell ${ready ? "is-ready" : "is-pending"}`}>
        {!ready && (
          <div
            className={`lidar-radar-placeholder ${failed ? "is-unavailable" : ""}`}
            role={failed ? "alert" : "status"}
          >
            <Icon name={failed ? "alert" : "lidar"} size={28} />
            <h3>
              {failed
                ? "Chưa tải được giao diện radar"
                : "Đang mở radar LiDAR…"}
            </h3>
            <p>
              {failed
                ? "Cầu radar chưa phản hồi. Kiểm tra backend trên cùng máy tại "
                : "Đang chờ giao diện radar sẵn sàng tại "}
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
                  <button type="button" onClick={retry}>
                    Thử tải lại radar
                  </button>
                </div>
              </>
            ) : (
              <p>
                Chờ tối đa 8 giây. Kết nối USB và motor chỉ thực hiện trong
                radar sau khi tải xong.
              </p>
            )}
          </div>
        )}
        <iframe
          key={revision}
          ref={radarFrame}
          className="lidar-radar-frame"
          title="LDS02RR radar — điều khiển USB và motor M4"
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
