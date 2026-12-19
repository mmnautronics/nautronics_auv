// Canlı Bilgi Ekranı (spec 7.2.3 / 7.3.1): vehicle-estimated position,
// altitude above the seabed, heading (kerteriz), depth, speed.
import type { PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useRef } from "react";
import { createRoot } from "react-dom/client";

import { formatLatLon } from "../shared/geo";
import { num } from "../shared/format";
import { TOPIC } from "../shared/topics";
import type { MissionStatus, VehicleTelemetry } from "../shared/types";
import { Badge, C, Card, NoData, rootStyle, SimBanner } from "../shared/ui";
import { msg, useLatestMessages, useTicker } from "../shared/usePanel";

const STALE_MS = 2000;

function Compass({ heading }: { heading: number }): ReactElement {
  const ok = Number.isFinite(heading);
  return (
    <svg width={64} height={64} viewBox="-32 -32 64 64">
      <circle r={29} fill="none" stroke={C.border} strokeWidth={2} />
      {["N", "E", "S", "W"].map((d, i) => (
        <text
          key={d}
          x={Math.sin((i * Math.PI) / 2) * 21}
          y={-Math.cos((i * Math.PI) / 2) * 21 + 4}
          fill={d === "N" ? C.red : C.dim}
          fontSize={10}
          textAnchor="middle"
        >
          {d}
        </text>
      ))}
      {ok && (
        <polygon
          points="0,-26 6,6 0,1 -6,6"
          fill={C.accent}
          transform={`rotate(${heading})`}
        />
      )}
    </svg>
  );
}

function Sparkline({ values }: { values: number[] }): ReactElement | null {
  const v = values.filter(Number.isFinite);
  if (v.length < 2) {
    return null;
  }
  const lo = Math.min(...v);
  const hi = Math.max(...v);
  const span = hi - lo || 1;
  const pts = v.map((y, i) => `${(i / (v.length - 1)) * 100},${20 - ((y - lo) / span) * 18 - 1}`);
  return (
    <svg width="100%" height={22} viewBox="0 0 100 22" preserveAspectRatio="none">
      <polyline points={pts.join(" ")} fill="none" stroke={C.accent} strokeWidth={1.2} />
    </svg>
  );
}

function Value(props: { label: string; value: string; sub?: string; right?: ReactElement | null; warn?: boolean }): ReactElement {
  return (
    <Card title={props.label}>
      <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between" }}>
        <div>
          <div style={{ fontSize: 24, fontWeight: 700, color: props.warn === true ? C.yellow : C.text }}>
            {props.value}
          </div>
          {props.sub != undefined && <div style={{ color: C.dim, fontSize: 11 }}>{props.sub}</div>}
        </div>
        {props.right}
      </div>
    </Card>
  );
}

function TelemetryPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const { latest } = useLatestMessages(context, [TOPIC.telemetry, TOPIC.status]);
  const now = useTicker(500);
  const tel = msg<VehicleTelemetry>(latest, TOPIC.telemetry);
  const status = msg<MissionStatus>(latest, TOPIC.status);
  const receivedAt = latest[TOPIC.telemetry]?.receivedAt ?? 0;
  const stale = tel == undefined || now - receivedAt > STALE_MS;

  // Altitude history for the sparkline: one sample per telemetry message.
  const history = useRef<{ t: number; v: number }[]>([]);
  if (tel && receivedAt !== history.current[history.current.length - 1]?.t) {
    history.current.push({ t: receivedAt, v: tel.altitude_valid ? tel.altitude_m : NaN });
    history.current = history.current.filter((s) => receivedAt - s.t < 60_000);
  }

  return (
    <div style={rootStyle}>
      <SimBanner simulation={status?.simulation} />
      <div style={{ display: "flex", justifyContent: "space-between", padding: "6px 8px 0" }}>
        <span style={{ fontWeight: 700, letterSpacing: 0.6 }}>CANLI TELEMETRİ</span>
        {stale ? <Badge color={C.red} solid>TELEMETRİ YOK</Badge> : <Badge color={C.green}>BAĞLI</Badge>}
      </div>
      {tel == undefined ? (
        <NoData text={`${TOPIC.telemetry} bekleniyor…`} />
      ) : (
        <div style={{ opacity: stale ? 0.5 : 1 }}>
          <Card title="Anlık konum (araç kestirimi, WGS84)">
            <div style={{ fontSize: 16, fontWeight: 700, fontFamily: "ui-monospace, Menlo, monospace" }}>
              {tel.position_valid ? formatLatLon(tel.latitude, tel.longitude) : "konum yok"}
            </div>
            <div style={{ color: C.dim, fontSize: 11 }}>
              {tel.position_valid ? `D ${num(tel.east_m, 1)} m · K ${num(tel.north_m, 1)} m (başlangıca göre) · ` : ""}
              Kaynak: {tel.position_source}
            </div>
          </Card>
          <Value
            label="İrtifa (deniz dibine yükseklik)"
            value={tel.altitude_valid ? num(tel.altitude_m, 2, " m") : "— m"}
            sub={tel.altitude_valid ? undefined : "altimetre verisi yok"}
            warn={!tel.altitude_valid}
            right={<div style={{ width: 90 }}><Sparkline values={history.current.map((s) => s.v)} /></div>}
          />
          <Value label="Kerteriz (yön)" value={num(tel.heading_deg, 0, "°")} right={<Compass heading={tel.heading_deg} />} />
          <div style={{ display: "flex" }}>
            <div style={{ flex: 1 }}>
              <Value label="Derinlik" value={num(tel.depth_m, 2, " m")} />
            </div>
            <div style={{ flex: 1 }}>
              <Value label="Hız" value={num(tel.speed_mps, 2, " m/s")} />
            </div>
          </div>
          <div style={{ color: C.dim, fontSize: 11, padding: "0 10px 8px" }}>
            Odometri yaşı: {num(tel.odom_age_s, 2, " s")} · Mesaj: {((now - receivedAt) / 1000).toFixed(1)} s önce
          </div>
        </div>
      )}
    </div>
  );
}

export function initTelemetryPanel(context: PanelExtensionContext): () => void {
  context.setDefaultPanelTitle("K-K Telemetri");
  const root = createRoot(context.panelElement);
  root.render(<TelemetryPanel context={context} />);
  return () => {
    root.unmount();
  };
}
