// Plan editor drawer of the Map panel: route points by typed coordinates
// (spec 7.2.3 "koordinat yazarak"), squares, start and finish, JSON in/out.
import { ReactElement, useEffect, useState } from "react";

import { parseCoordinate, parseLatLonPair } from "../../shared/geo";
import {
  draftFromJson,
  draftToJson,
  type PlanDraft,
  type Pt,
  routeFromSquares,
  setSquare,
  validateDraft,
} from "../../shared/plan";
import { C, inputStyle, smallButton } from "../../shared/ui";

const fmt = (v: number | undefined): string => (v != undefined && Number.isFinite(v) ? v.toFixed(7) : "");

/** Text field for one coordinate; accepts decimal, DMM, DMS and "lat, lon" pastes. */
function CoordInput(props: {
  value: number | undefined;
  onChange: (v: number) => void;
  onPair?: (lat: number, lon: number) => void;
  disabled?: boolean;
  placeholder: string;
}): ReactElement {
  const [text, setText] = useState(fmt(props.value));
  const [bad, setBad] = useState(false);
  useEffect(() => {
    setText(fmt(props.value));
    setBad(false);
  }, [props.value]);
  const commit = () => {
    const pair = parseLatLonPair(text);
    if (pair && props.onPair) {
      props.onPair(pair.lat, pair.lon);
      return;
    }
    const v = parseCoordinate(text);
    if (Number.isFinite(v)) {
      props.onChange(v);
      setBad(false);
    } else {
      setBad(text.trim() !== "");
    }
  };
  return (
    <input
      style={{ ...inputStyle, width: "100%", borderColor: bad ? C.red : C.border }}
      value={text}
      placeholder={props.placeholder}
      disabled={props.disabled}
      onChange={(e) => setText(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter") {
          commit();
        }
      }}
    />
  );
}

function PointRow(props: {
  label: string;
  value: Pt | undefined;
  onChange: (p: Pt) => void;
  disabled: boolean;
  defaultName: string;
}): ReactElement {
  const p = props.value;
  const set = (lat: number, lon: number) => props.onChange({ name: p?.name ?? props.defaultName, lat, lon });
  return (
    <div style={{ display: "grid", gridTemplateColumns: "74px 1fr 1fr", gap: 4, alignItems: "center", margin: "2px 0" }}>
      <span style={{ color: C.dim }}>{props.label}</span>
      <CoordInput value={p?.lat} placeholder="enlem" disabled={props.disabled} onChange={(v) => set(v, p?.lon ?? NaN)} onPair={set} />
      <CoordInput value={p?.lon} placeholder="boylam" disabled={props.disabled} onChange={(v) => set(p?.lat ?? NaN, v)} onPair={set} />
    </div>
  );
}

const section = { color: C.dim, fontSize: 11, letterSpacing: 0.6, margin: "10px 0 4px", textTransform: "uppercase" as const };

export function PlanEditor(props: {
  draft: PlanDraft;
  setDraft: (d: PlanDraft) => void;
  disabled: boolean;
  onClose: () => void;
  onLoadVehicle?: () => void;
}): ReactElement {
  const { draft, setDraft, disabled } = props;
  const [newLat, setNewLat] = useState<number>(NaN);
  const [newLon, setNewLon] = useState<number>(NaN);
  const [newName, setNewName] = useState("");
  const [json, setJson] = useState<string | undefined>();
  const [jsonError, setJsonError] = useState<string | undefined>();
  const { errors, warnings } = validateDraft(draft);

  const updateWp = (i: number, w: Pt) => setDraft({ ...draft, waypoints: draft.waypoints.map((o, j) => (j === i ? w : o)) });
  const move = (i: number, by: number) => {
    const wps = [...draft.waypoints];
    const j = i + by;
    if (j < 0 || j >= wps.length) {
      return;
    }
    [wps[i], wps[j]] = [wps[j]!, wps[i]!];
    setDraft({ ...draft, waypoints: wps });
  };
  const addWp = () => {
    if (!Number.isFinite(newLat) || !Number.isFinite(newLon)) {
      return;
    }
    const name = newName.trim() || `WP${draft.waypoints.length + 1}`;
    setDraft({ ...draft, waypoints: [...draft.waypoints, { name, lat: newLat, lon: newLon }] });
    setNewLat(NaN);
    setNewLon(NaN);
    setNewName("");
  };

  return (
    <div
      style={{
        position: "absolute",
        top: 0,
        left: 0,
        bottom: 0,
        width: 360,
        maxWidth: "85%",
        zIndex: 1000,
        overflowY: "auto",
        background: "rgba(16, 28, 40, 0.97)",
        borderRight: `1px solid ${C.border}`,
        padding: 10,
        color: C.text,
        fontSize: 12,
      }}
      onMouseDown={(e) => e.stopPropagation()}
      onDoubleClick={(e) => e.stopPropagation()}
      onWheel={(e) => e.stopPropagation()}
    >
      <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center" }}>
        <b>GÖREV PLANI</b>
        <button style={smallButton} onClick={props.onClose}>
          Kapat ✕
        </button>
      </div>
      {disabled && <div style={{ color: C.yellow, marginTop: 6 }}>Görev sürüyor: plan kilitli (şartname 7.2.2).</div>}
      <div style={{ color: C.dim, marginTop: 4 }}>
        Koordinat: ondalık derece (40.7230412), derece-dakika (40 43.38 N) veya DMS (40°43'22.9"N). Enlem alanına
        "enlem, boylam" yapıştırılabilir.
      </div>

      <div style={section}>Başlangıç / Varış</div>
      <PointRow label="Başlangıç" value={draft.start} disabled={disabled} defaultName="Başlangıç" onChange={(p) => setDraft({ ...draft, start: p })} />
      <PointRow label="Varış" value={draft.finish} disabled={disabled} defaultName="Varış" onChange={(p) => setDraft({ ...draft, finish: p })} />
      <div style={{ display: "grid", gridTemplateColumns: "74px 1fr", gap: 4, alignItems: "center" }}>
        <span style={{ color: C.dim }}>Yarıçap (m)</span>
        <input
          type="number"
          style={inputStyle}
          value={draft.finish_radius_m}
          disabled={disabled}
          min={0.5}
          step={0.5}
          onChange={(e) => setDraft({ ...draft, finish_radius_m: Number(e.target.value) })}
        />
      </div>

      <div style={section}>Kareler (merkez)</div>
      {["Kare 1", "Kare 2"].map((name) => {
        const sq = draft.squares.find((s) => s.name === name);
        const update = (patch: Partial<typeof sq>) =>
          sq && setDraft({ ...draft, squares: draft.squares.map((s) => (s.name === name ? { ...s, ...patch } : s)) });
        return (
          <div key={name} style={{ marginBottom: 4 }}>
            <PointRow
              label={name}
              value={sq}
              disabled={disabled}
              defaultName={name}
              onChange={(p) => setDraft(setSquare(draft, name, p.lat, p.lon))}
            />
            {sq && (
              <div style={{ display: "grid", gridTemplateColumns: "74px 1fr 1fr", gap: 4, alignItems: "center" }}>
                <span style={{ color: C.dim, fontSize: 11 }}>kenar m / dönüş°</span>
                <input type="number" style={inputStyle} value={sq.size_m} min={1} step={0.5} disabled={disabled} onChange={(e) => update({ size_m: Number(e.target.value) })} />
                <input type="number" style={inputStyle} value={sq.rotation_deg} step={1} disabled={disabled} onChange={(e) => update({ rotation_deg: Number(e.target.value) })} />
              </div>
            )}
          </div>
        );
      })}

      <div style={section}>Rota (waypoint)</div>
      {draft.waypoints.map((w, i) => (
        <div key={i} style={{ display: "grid", gridTemplateColumns: "20px 70px 1fr 1fr 58px", gap: 3, alignItems: "center", margin: "2px 0" }}>
          <span style={{ color: C.accent, fontWeight: 700 }}>{i + 1}</span>
          <input style={inputStyle} value={w.name} disabled={disabled} onChange={(e) => updateWp(i, { ...w, name: e.target.value })} />
          <CoordInput value={w.lat} placeholder="enlem" disabled={disabled} onChange={(v) => updateWp(i, { ...w, lat: v })} onPair={(lat, lon) => updateWp(i, { ...w, lat, lon })} />
          <CoordInput value={w.lon} placeholder="boylam" disabled={disabled} onChange={(v) => updateWp(i, { ...w, lon: v })} />
          <span style={{ display: "flex", gap: 2 }}>
            <button style={{ ...smallButton, padding: "1px 4px" }} disabled={disabled} onClick={() => move(i, -1)} title="yukarı">
              ↑
            </button>
            <button style={{ ...smallButton, padding: "1px 4px" }} disabled={disabled} onClick={() => move(i, 1)} title="aşağı">
              ↓
            </button>
            <button
              style={{ ...smallButton, padding: "1px 4px", color: C.red }}
              disabled={disabled}
              onClick={() => setDraft({ ...draft, waypoints: draft.waypoints.filter((_, j) => j !== i) })}
              title="sil"
            >
              ✕
            </button>
          </span>
        </div>
      ))}
      <div style={{ display: "grid", gridTemplateColumns: "20px 70px 1fr 1fr 58px", gap: 3, alignItems: "center", marginTop: 4 }}>
        <span>+</span>
        <input style={inputStyle} placeholder="ad" value={newName} disabled={disabled} onChange={(e) => setNewName(e.target.value)} />
        <CoordInput value={Number.isFinite(newLat) ? newLat : undefined} placeholder="enlem" disabled={disabled} onChange={setNewLat} onPair={(a, b) => { setNewLat(a); setNewLon(b); }} />
        <CoordInput value={Number.isFinite(newLon) ? newLon : undefined} placeholder="boylam" disabled={disabled} onChange={setNewLon} />
        <button style={smallButton} disabled={disabled || !Number.isFinite(newLat) || !Number.isFinite(newLon)} onClick={addWp}>
          Ekle
        </button>
      </div>
      <div style={{ display: "flex", flexWrap: "wrap", gap: 4, marginTop: 6 }}>
        <button style={smallButton} disabled={disabled} onClick={() => setDraft(routeFromSquares(draft))}>
          Rota: Kare 1 → Kare 2 → Varış
        </button>
        <button style={smallButton} disabled={disabled} onClick={() => setDraft(routeFromSquares(draft, true))}>
          Kare 2 → Kare 1 → Varış
        </button>
        <button style={smallButton} disabled={disabled} onClick={() => setDraft({ ...draft, waypoints: [] })}>
          Rotayı temizle
        </button>
      </div>

      <div style={section}>Kontrol</div>
      {errors.map((e) => (
        <div key={e} style={{ color: C.red }}>✕ {e}</div>
      ))}
      {warnings.map((w) => (
        <div key={w} style={{ color: C.yellow }}>! {w}</div>
      ))}
      {errors.length === 0 && warnings.length === 0 && <div style={{ color: C.green }}>✔ Plan geçerli</div>}

      <div style={section}>Dosya</div>
      <div style={{ display: "flex", flexWrap: "wrap", gap: 4 }}>
        {props.onLoadVehicle && (
          <button style={smallButton} onClick={props.onLoadVehicle}>
            Araçtaki planı al
          </button>
        )}
        <button
          style={smallButton}
          onClick={() => {
            setJson(draftToJson(draft));
            setJsonError(undefined);
          }}
        >
          JSON dışa aktar
        </button>
        <button
          style={smallButton}
          disabled={disabled}
          onClick={() => {
            setJson("");
            setJsonError(undefined);
          }}
        >
          JSON içe aktar
        </button>
      </div>
      {json != undefined && (
        <div style={{ marginTop: 4 }}>
          <textarea
            style={{ ...inputStyle, width: "100%", height: 140, boxSizing: "border-box" }}
            value={json}
            placeholder='{"start": {"name": "Başlangıç", "lat": .., "lon": ..}, "finish": .., "squares": [..], "waypoints": [..]}'
            onChange={(e) => setJson(e.target.value)}
            onFocus={(e) => e.target.select()}
          />
          {jsonError && <div style={{ color: C.red }}>{jsonError}</div>}
          <div style={{ display: "flex", gap: 4 }}>
            <button
              style={smallButton}
              disabled={disabled || json.trim() === ""}
              onClick={() => {
                try {
                  setDraft(draftFromJson(json));
                  setJson(undefined);
                } catch (err) {
                  setJsonError(err instanceof Error ? err.message : String(err));
                }
              }}
            >
              Uygula
            </button>
            <button style={smallButton} onClick={() => setJson(undefined)}>
              Kapat
            </button>
          </div>
        </div>
      )}
    </div>
  );
}
