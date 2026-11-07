import {
  DiagnosticsCard,
  EncoderCard,
  HardwareResourcesCard,
  ImuCard,
  MotorDutyCard,
  StatusCards,
} from "../components/cards";
import type { PageProps } from "./types";

export function HardwarePage({
  source,
  telemetry,
  connection,
  endpoint,
}: PageProps) {
  return (
    <div className="page hardware-page">
      <StatusCards
        source={source}
        telemetry={telemetry}
        connection={connection}
        endpoint={endpoint}
      />
      <div className="hardware-grid">
        <DiagnosticsCard
          source={source}
          telemetry={telemetry}
          connection={connection}
        />
        <ImuCard telemetry={telemetry} />
        <MotorDutyCard telemetry={telemetry} />
        <EncoderCard telemetry={telemetry} />
      </div>
      <HardwareResourcesCard source={source} telemetry={telemetry} />
    </div>
  );
}
