// Nautronics C2 (K-K) extension entry point.
//
// Panel ids in a layout are "<displayName>.<panel name>", i.e.
// "Nautronics C2.C2 Map" - keep the names below stable, the layouts in
// ../layouts depend on them.
import type { ExtensionContext } from "@foxglove/extension";

import { initDetectionPanel } from "./panels/DetectionPanel";
import { initEventLogPanel } from "./panels/EventLogPanel";
import { initMapPanel } from "./panels/map/MapPanel";
import { initMissionControlPanel } from "./panels/MissionControlPanel";
import { initTelemetryPanel } from "./panels/TelemetryPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "C2 Map", initPanel: initMapPanel });
  extensionContext.registerPanel({ name: "C2 Mission Control", initPanel: initMissionControlPanel });
  extensionContext.registerPanel({ name: "C2 Detection", initPanel: initDetectionPanel });
  extensionContext.registerPanel({ name: "C2 Event Log", initPanel: initEventLogPanel });
  extensionContext.registerPanel({ name: "C2 Telemetry", initPanel: initTelemetryPanel });
}
