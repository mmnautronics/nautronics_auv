// Görevi Başlat / İptal Et (spec 7.2.3), mission timer and status checklist.
import type { PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useEffect, useState } from "react";
import { createRoot } from "react-dom/client";

import { mmss, num } from "../shared/format";
import { SERVICE, TOPIC } from "../shared/topics";
import { MissionState, type MissionStatus, type TriggerResponse } from "../shared/types";
import { Badge, buttonStyle, C, Card, NoData, rootStyle, SimBanner, smallButton } from "../shared/ui";
import { msg, useLatestMessages, useTicker } from "../shared/usePanel";

const STATE_COLOR: Record<number, string> = {
  [MissionState.IDLE]: C.dim,
  [MissionState.READY]: C.accent,
  [MissionState.RUNNING]: C.green,
  [MissionState.FINISHED]: C.cyan,
  [MissionState.ABORTED]: C.red,
};

// Limits for a GNSS receiver on the vehicle (spec 7.3.1).
const MAX_SURFACINGS = 5;
const MAX_SURFACE_TIME_S = 60;

function Check(props: { ok: boolean; label: string; detail?: string; warn?: boolean }): ReactElement {
  const color = props.warn === true ? C.yellow : props.ok ? C.green : C.dim;
  return (
    <div style={{ display: "flex", gap: 6, padding: "2px 0", color: props.ok || props.warn === true ? C.text : C.dim }}>
      <span style={{ color, width: 14 }}>{props.ok ? "✔" : props.warn === true ? "!" : "○"}</span>
      <span style={{ flex: 1 }}>{props.label}</span>
      {props.detail != undefined && <span style={{ color, fontFamily: "ui-monospace, monospace" }}>{props.detail}</span>}
    </div>
  );
}

function MissionControlPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const { latest } = useLatestMessages(context, [TOPIC.status]);
  const now = useTicker(500);
  const status = msg<MissionStatus>(latest, TOPIC.status);
  const receivedAt = latest[TOPIC.status]?.receivedAt ?? 0;
  const stale = status == undefined || now - receivedAt > 2500;
  const [busy, setBusy] = useState<string | undefined>();
  const [result, setResult] = useState<{ ok: boolean; text: string } | undefined>();
  const [armStart, setArmStart] = useState(false);
  const [armReset, setArmReset] = useState(false);

  useEffect(() => {
    if (!armStart && !armReset) {
      return undefined;
    }
    const id = setTimeout(() => {
      setArmStart(false);
      setArmReset(false);
    }, 5000);
    return () => {
      clearTimeout(id);
    };
  }, [armStart, armReset]);

  const canCall = context.callService != undefined;
  const call = async (service: string, label: string) => {
    if (!context.callService) {
      setResult({ ok: false, text: "Bu bağlantı servis çağrısını desteklemiyor (foxglove_bridge gerekli)" });
      return;
    }
    setBusy(label);
    try {
      const res = (await context.callService(service, {})) as TriggerResponse;
      setResult({ ok: res.success, text: `${label}: ${res.message}` });
    } catch (err) {
      setResult({ ok: false, text: `${label}: ${err instanceof Error ? err.message : String(err)}` });
    } finally {
      setBusy(undefined);
    }
  };

  const state = status?.state ?? -1;
  const running = state === MissionState.RUNNING;
  const limit = status?.time_limit_s ?? 600;
  const elapsed = status?.elapsed_s ?? 0;
  const startEnabled = canCall && !stale && state === MissionState.READY && status?.position_valid === true && busy == undefined;

  return (
    <div style={rootStyle}>
      <SimBanner simulation={status?.simulation} />
      <Card
        title="Görev süresi"
        right={
          status ? (
            <Badge color={STATE_COLOR[state] ?? C.dim} solid={running}>
              {status.state_text}
            </Badge>
          ) : undefined
        }
      >
        <div
          style={{
            fontSize: 30,
            fontWeight: 800,
            fontFamily: "ui-monospace, Menlo, monospace",
            color: running && elapsed > limit ? C.red : C.text,
          }}
        >
          {mmss(elapsed)} <span style={{ color: C.dim, fontSize: 18 }}>/ {mmss(limit)}</span>
        </div>
        {stale && <div style={{ color: C.red, fontWeight: 700 }}>Araçtan durum gelmiyor ({TOPIC.status})</div>}
      </Card>

      <div style={{ padding: "0 6px" }}>
        {armStart ? (
          <button
            style={buttonStyle(C.green, !startEnabled)}
            disabled={!startEnabled}
            onClick={() => {
              setArmStart(false);
              void call(SERVICE.start, "Başlat");
            }}
          >
            ONAYLA: GÖREVİ BAŞLAT
          </button>
        ) : (
          <button style={buttonStyle(C.green, !startEnabled)} disabled={!startEnabled} onClick={() => setArmStart(true)}>
            Görevi Başlat
          </button>
        )}
        <button
          style={buttonStyle(C.red, !canCall || busy != undefined)}
          disabled={!canCall || busy != undefined}
          onClick={() => void call(SERVICE.abort, "İptal")}
          title="Görevi hemen durdurur: rc_output kapatılır, araç disarm edilir"
        >
          Görevi İptal Et
        </button>
        <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", minHeight: 24 }}>
          <span style={{ color: result?.ok === false ? C.red : C.dim, fontSize: 12 }}>
            {busy != undefined ? `${busy}…` : result?.text ?? ""}
          </span>
          <button
            style={{ ...smallButton, opacity: running ? 0.4 : 1 }}
            disabled={running || !canCall}
            onClick={() => {
              if (armReset) {
                setArmReset(false);
                void call(SERVICE.reset, "Sıfırla");
              } else {
                setArmReset(true);
              }
            }}
            title="İz, olay kaydı ve tespiti temizler (yeni maç). Görev sürerken kapalı."
          >
            {armReset ? "Onayla: sıfırla" : "Sıfırla"}
          </button>
        </div>
      </div>

      {status == undefined ? (
        <NoData text={`${TOPIC.status} bekleniyor…`} />
      ) : (
        <Card title="Görev durumu">
          <Check ok={status.plan_loaded} label={`Görev planı araçta${status.plan_loaded ? ` (#${status.plan_id})` : ""}`} />
          <Check ok={status.position_valid} label="Konum kestirimi" detail={status.datum_source || undefined} warn={!status.position_valid} />
          {status.square_names.map((name, i) => (
            <div key={name}>
              <Check
                ok={status.square_entered[i] === true}
                label={`${name} — giriş`}
                detail={status.square_entered[i] === true ? mmss(status.square_entry_time_s[i]) : undefined}
              />
              <Check ok={status.square_surfaced[i] === true} label={`${name} — yüzeye çıkış`} />
            </div>
          ))}
          <Check
            ok={status.target_detected}
            label="Obje tespiti"
            detail={status.target_detected ? status.target_square || "kare dışı" : undefined}
            warn={status.target_detected && status.target_square === ""}
          />
          <Check
            ok={status.finish_reached}
            label="Varış noktası"
            detail={Number.isFinite(status.distance_to_finish_m) ? num(status.distance_to_finish_m, 1, " m") : undefined}
          />
          <Check ok={status.trail_frozen} label="Seyir izi donduruldu (son nokta işaretli)" />
          <div style={{ borderTop: `1px solid ${C.border}`, marginTop: 4, paddingTop: 4 }}>
            <Check
              ok={status.surfaced}
              label={status.surfaced ? "Yüzeyde" : "Su altında"}
              detail={status.current_square || undefined}
            />
            <Check
              ok={false}
              warn={status.surface_count > MAX_SURFACINGS || status.surface_time_s > MAX_SURFACE_TIME_S}
              label="Yüzeye çıkış (sayı / toplam süre)"
              detail={`${status.surface_count} / ${num(status.surface_time_s, 0, " s")}`}
            />
          </div>
        </Card>
      )}
      {!canCall && (
        <div style={{ color: C.yellow, padding: "0 10px 8px", fontSize: 12 }}>
          Butonlar için Lichtblick/Foxglove'u foxglove_bridge'e (ws://araç:8765) bağlayın.
        </div>
      )}
    </div>
  );
}

export function initMissionControlPanel(context: PanelExtensionContext): () => void {
  context.setDefaultPanelTitle("K-K Görev Kontrol");
  const root = createRoot(context.panelElement);
  root.render(<MissionControlPanel context={context} />);
  return () => {
    root.unmount();
  };
}
