import type { EffectiveTheme } from "../app/useTheme";
import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
  TrendSample,
} from "../types/telemetry";

/** Shared live inputs every telemetry-driven page receives. */
export interface PageProps {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
  endpoint: string;
  history: TrendSample[];
  theme: EffectiveTheme;
}
