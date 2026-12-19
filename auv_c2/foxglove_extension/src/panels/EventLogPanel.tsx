// Olay kaydı: timestamped mission events, including the automatic square
// entry notifications (Kare Giriş Bildirimi bonus).
import type { PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useEffect, useRef } from "react";
import { createRoot } from "react-dom/client";

import { mmss } from "../shared/format";
import { TOPIC } from "../shared/topics";
import { EventType, type MissionEventLog, type MissionStatus } from "../shared/types";
import { C, NoData, rootStyle, SimBanner } from "../shared/ui";
import { msg, useLatestMessages } from "../shared/usePanel";

export const EVENT_COLOR: Record<number, string> = {
  [EventType.MISSION_STARTED]: C.green,
  [EventType.MISSION_ABORTED]: C.red,
  [EventType.SQUARE_ENTERED]: C.yellow,
  [EventType.SQUARE_EXITED]: C.dim,
  [EventType.SURFACED]: C.cyan,
  [EventType.DIVED]: C.dim,
  [EventType.TARGET_DETECTED]: C.orange,
  [EventType.FINISH_REACHED]: C.green,
  [EventType.TIME_LIMIT]: C.red,
  [EventType.WARNING]: C.yellow,
};

function EventLogPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const { latest } = useLatestMessages(context, [TOPIC.eventLog, TOPIC.status]);
  const log = msg<MissionEventLog>(latest, TOPIC.eventLog);
  const status = msg<MissionStatus>(latest, TOPIC.status);
  const bottom = useRef<HTMLDivElement>(null);
  const count = log?.events.length ?? 0;

  useEffect(() => {
    bottom.current?.scrollIntoView({ block: "end" });
  }, [count]);

  return (
    <div style={rootStyle}>
      <SimBanner simulation={status?.simulation} />
      <div style={{ padding: "6px 8px", fontWeight: 700, letterSpacing: 0.6 }}>OLAY KAYDI</div>
      {log == undefined || count === 0 ? (
        <NoData text={`${TOPIC.eventLog} bekleniyor…`} />
      ) : (
        <div style={{ fontFamily: "ui-monospace, Menlo, Consolas, monospace", fontSize: 12, padding: "0 8px 8px" }}>
          {log.events.map((ev, i) => (
            <div key={i} style={{ display: "flex", gap: 8, padding: "1px 0" }}>
              <span style={{ color: C.dim, width: 44, flexShrink: 0 }}>{mmss(ev.mission_time_s)}</span>
              <span style={{ color: EVENT_COLOR[ev.type] ?? C.text }}>{ev.text}</span>
            </div>
          ))}
          <div ref={bottom} />
        </div>
      )}
    </div>
  );
}

export function initEventLogPanel(context: PanelExtensionContext): () => void {
  context.setDefaultPanelTitle("K-K Olay Kaydı");
  const root = createRoot(context.panelElement);
  root.render(<EventLogPanel context={context} />);
  return () => {
    root.unmount();
  };
}
