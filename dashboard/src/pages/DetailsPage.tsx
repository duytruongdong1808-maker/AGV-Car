import {
  CommandCard,
  EncoderCard,
  HardwareResourcesCard,
  ImuCard,
  MotionCard,
  MotorDutyCard,
  PoseDetailCard,
  SpeedTrendCard,
  TelemetryCard,
} from "../components/cards";
import type { PageProps } from "./types";

export function DetailsPage({
  source,
  telemetry,
  hardware,
  connection,
  history,
}: PageProps) {
  const hardwareTelemetry = hardware ?? telemetry;
  return (
    <div className="page details-page">
      <section className="details-group">
        <h2>Motion</h2>
        <div className="details-grid">
          <MotionCard source={source} telemetry={telemetry} />
          <TelemetryCard source={source} telemetry={telemetry} />
          {source === "esp32" && <CommandCard telemetry={telemetry} />}
          <SpeedTrendCard
            source={source}
            history={history}
            connection={connection}
            telemetry={telemetry}
          />
          <PoseDetailCard source={source} telemetry={telemetry} />
        </div>
      </section>
      <section className="details-group">
        <h2>Hardware</h2>
        <div className="details-grid">
          <ImuCard telemetry={hardwareTelemetry} />
          <MotorDutyCard telemetry={hardwareTelemetry} />
          <EncoderCard telemetry={hardwareTelemetry} />
          <HardwareResourcesCard
            source={hardwareTelemetry?.source ?? source}
            telemetry={hardwareTelemetry}
          />
        </div>
      </section>
    </div>
  );
}
