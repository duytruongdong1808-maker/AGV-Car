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
  connection,
  history,
}: PageProps) {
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
          <ImuCard telemetry={telemetry} />
          <MotorDutyCard telemetry={telemetry} />
          <EncoderCard telemetry={telemetry} />
          <HardwareResourcesCard source={source} telemetry={telemetry} />
        </div>
      </section>
    </div>
  );
}
