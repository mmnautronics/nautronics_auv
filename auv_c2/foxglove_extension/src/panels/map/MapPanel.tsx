// Harita + Mesafe Cetveli + Rota Noktaları (spec 7.2.3), live trail with the
// finish mark (7.3.1), detected-object icon with its square, surfacing marks
// and the automatic square-entry notifications (Kare Giriş Bildirimi bonus).
//
// Works offline: without a tile URL the map shows a metric grid around the
// start point; tiles can come from a local tile server or a georeferenced
// image of the venue (panel settings).
import type { PanelExtensionContext, SettingsTreeAction } from "@foxglove/extension";
import L from "leaflet";
import "leaflet/dist/leaflet.css";
import { ReactElement, useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState } from "react";
import { createRoot } from "react-dom/client";

import { mmss } from "../../shared/format";
import {
  bearingDeg,
  formatDistance,
  formatLatLon,
  haversineM,
  type LatLon,
  LocalFrame,
  squareCorners,
} from "../../shared/geo";
import {
  draftToRequest,
  emptyDraft,
  type PlanDraft,
  planToDraft,
  sameAsVehicle,
  setSquare,
  validateDraft,
} from "../../shared/plan";
import { SERVICE, TOPIC } from "../../shared/topics";
import {
  EventType,
  type GeoTrail,
  type MissionEventLog,
  type MissionPlan,
  MissionState,
  type MissionStatus,
  type TargetDetection,
  type UploadResponse,
  type VehicleTelemetry,
} from "../../shared/types";
import { Badge, C, rootStyle, SimBanner, smallButton } from "../../shared/ui";
import { msg, useLatestMessages, useTicker } from "../../shared/usePanel";
import {
  finalPointIcon,
  finishIcon,
  rulerIcon,
  squareCenterIcon,
  startIcon,
  surfaceIcon,
  targetIcon,
  vehicleIcon,
  waypointIcon,
} from "./icons";
import { PlanEditor } from "./PlanEditor";
import { injectStyle, MAP_CSS } from "./styles";

type Mode = "pan" | "waypoint" | "ruler" | "Kare 1" | "Kare 2" | "start" | "finish";

type MapSettings = {
  tileUrl: string;
  tileAttribution: string;
  maxNativeZoom: number;
  overlayUrl: string;
  overlayBounds: string;
  grid: boolean;
  followVehicle: boolean;
};

type SavedState = {
  draft?: PlanDraft;
  settings?: Partial<MapSettings>;
  view?: { lat: number; lon: number; zoom: number };
};

const DEFAULT_SETTINGS: MapSettings = {
  tileUrl: "",
  tileAttribution: "",
  maxNativeZoom: 19,
  overlayUrl: "",
  overlayBounds: "",
  grid: true,
  followVehicle: false,
};

const MODE_HINT: Record<Mode, string> = {
  pan: "",
  waypoint: "Haritaya tıklayarak rota noktası ekleyin (sürükleyerek taşıyın). ESC: bitir",
  ruler: "Cetvel: iki noktaya tıklayın (iz sonu, varış, waypoint ve tespit noktalarına yapışır). ESC: bitir",
  "Kare 1": "Kare 1'in merkezine tıklayın",
  "Kare 2": "Kare 2'nin merkezine tıklayın",
  start: "Başlangıç noktasına tıklayın",
  finish: "Varış noktasına tıklayın (hakem girer)",
};

const toLL = (p: LatLon): L.LatLngTuple => [p.lat, p.lon];
const finite = (p: { lat: number; lon: number } | undefined): p is LatLon =>
  p != undefined && Number.isFinite(p.lat) && Number.isFinite(p.lon);

type Groups = Record<"grid" | "overlay" | "plan" | "trail" | "marks" | "target" | "ruler" | "vehicle", L.LayerGroup>;

function MapPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const initial = useMemo(() => (context.initialState ?? {}) as SavedState, [context]);
  const [draft, setDraft] = useState<PlanDraft>(initial.draft ?? emptyDraft());
  const [settings, setSettings] = useState<MapSettings>({ ...DEFAULT_SETTINGS, ...initial.settings });
  const [mode, setMode] = useState<Mode>("pan");
  const [editorOpen, setEditorOpen] = useState(false);
  const [ruler, setRuler] = useState<{ a?: LatLon; b?: LatLon }>({});
  const [upload, setUpload] = useState<{ ok: boolean; text: string } | undefined>();
  const [uploading, setUploading] = useState(false);
  const adopted = useRef(initial.draft != undefined);
  const view = useRef(initial.view);
  const centered = useRef(initial.view != undefined);
  const mapRef = useRef<L.Map>();

  const { latest } = useLatestMessages(context, [
    TOPIC.telemetry,
    TOPIC.status,
    TOPIC.trail,
    TOPIC.eventLog,
    TOPIC.plan,
    TOPIC.detection,
  ]);
  const now = useTicker(1000);
  const tel = msg<VehicleTelemetry>(latest, TOPIC.telemetry);
  const telStale = tel == undefined || now - (latest[TOPIC.telemetry]?.receivedAt ?? 0) > 2000;
  const status = msg<MissionStatus>(latest, TOPIC.status);
  const trail = msg<GeoTrail>(latest, TOPIC.trail);
  const log = msg<MissionEventLog>(latest, TOPIC.eventLog);
  const vehiclePlan = msg<MissionPlan>(latest, TOPIC.plan);
  const rawDet = msg<TargetDetection>(latest, TOPIC.detection);
  const det = rawDet && rawDet.class_name !== "" ? rawDet : undefined;
  const running = status?.state === MissionState.RUNNING;
  const editable = !running;

  // ------------------------------------------------------------ persistence
  const save = useCallback(() => {
    context.saveState({ draft, settings, view: view.current } satisfies SavedState);
  }, [context, draft, settings]);
  const saveRef = useRef(save);
  saveRef.current = save;
  useEffect(save, [save]);

  // Take over the vehicle's plan the first time one is seen, if nothing was drafted.
  useEffect(() => {
    if (vehiclePlan && !adopted.current && vehiclePlan.squares.length > 0) {
      adopted.current = true;
      setDraft(planToDraft(vehiclePlan));
      const map = mapRef.current;
      if (map && !centered.current) {
        centered.current = true;
        const pts = [vehiclePlan.start, vehiclePlan.finish, ...vehiclePlan.squares, ...vehiclePlan.waypoints]
          .map((w) => ({ lat: w.latitude, lon: w.longitude }))
          .filter(finite);
        if (pts.length > 1) {
          map.fitBounds(L.latLngBounds(pts.map(toLL)).pad(0.2), { maxZoom: 21 });
        }
      }
    }
  }, [vehiclePlan]);

  // ------------------------------------------------------------ settings editor
  useEffect(() => {
    context.updatePanelSettingsEditor({
      actionHandler: (action: SettingsTreeAction) => {
        if (action.action !== "update") {
          return;
        }
        const key = action.payload.path[1] as keyof MapSettings | undefined;
        if (key) {
          setSettings((s) => ({ ...s, [key]: action.payload.value }));
        }
      },
      nodes: {
        map: {
          label: "Harita",
          fields: {
            tileUrl: {
              label: "Karo URL şablonu",
              input: "string",
              value: settings.tileUrl,
              placeholder: "boş = karosuz (çevrimdışı ızgara)",
              help: "Örn. yerel sunucu: http://localhost:8080/{z}/{x}/{y}.png",
            },
            tileAttribution: { label: "Karo atfı (lisans)", input: "string", value: settings.tileAttribution },
            maxNativeZoom: { label: "Karo en yüksek zoom", input: "number", value: settings.maxNativeZoom, min: 1, max: 24, step: 1 },
            overlayUrl: { label: "Saha görüntüsü URL", input: "string", value: settings.overlayUrl, help: "Georefere görüntü (drone/uydu)" },
            overlayBounds: {
              label: "Görüntü köşeleri",
              input: "string",
              value: settings.overlayBounds,
              placeholder: "güneybatı enlem,boylam,kuzeydoğu enlem,boylam",
            },
            grid: { label: "Metrik ızgara (10 m)", input: "boolean", value: settings.grid },
            followVehicle: { label: "Aracı takip et", input: "boolean", value: settings.followVehicle },
          },
        },
      },
    });
  }, [context, settings]);

  // ------------------------------------------------------------ map setup
  const containerRef = useRef<HTMLDivElement>(null);
  const groups = useRef<Groups>();
  const vehicleMarker = useRef<L.Marker>();
  const clickRef = useRef<(ll: LatLon, px: L.Point) => void>(() => undefined);

  useLayoutEffect(() => {
    injectStyle("nautronics-c2-map", MAP_CSS);
    const el = containerRef.current;
    if (!el) {
      return undefined;
    }
    const map = L.map(el, { maxZoom: 24, minZoom: 2, zoomSnap: 0.5, doubleClickZoom: false });
    const v = initial.view;
    const start = initial.draft?.start;
    if (v) {
      map.setView([v.lat, v.lon], v.zoom);
    } else if (finite(start)) {
      map.setView(toLL(start), 19);
      centered.current = true;
    } else {
      map.setView([39.0, 35.0], 5);
    }
    L.control.scale({ metric: true, imperial: false, position: "bottomleft", maxWidth: 180 }).addTo(map);
    const g = {} as Groups;
    for (const name of ["overlay", "grid", "plan", "trail", "marks", "target", "ruler", "vehicle"] as const) {
      g[name] = L.layerGroup().addTo(map);
    }
    groups.current = g;
    mapRef.current = map;
    map.on("click", (e: L.LeafletMouseEvent) => {
      clickRef.current({ lat: e.latlng.lat, lon: e.latlng.lng }, e.containerPoint);
    });
    map.on("moveend", () => {
      const c = map.getCenter();
      view.current = { lat: c.lat, lon: c.lng, zoom: map.getZoom() };
      saveRef.current();
    });
    const ro = new ResizeObserver(() => map.invalidateSize());
    ro.observe(el);
    return () => {
      ro.disconnect();
      map.remove();
      mapRef.current = undefined;
    };
  }, [initial]);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") {
        setMode("pan");
      }
    };
    window.addEventListener("keydown", onKey);
    return () => {
      window.removeEventListener("keydown", onKey);
    };
  }, []);

  // Tiles (online or a local tile server) -------------------------------
  const tileLayer = useRef<L.TileLayer>();
  useEffect(() => {
    const map = mapRef.current;
    if (!map) {
      return;
    }
    tileLayer.current?.remove();
    tileLayer.current = undefined;
    if (settings.tileUrl.trim() !== "") {
      tileLayer.current = L.tileLayer(settings.tileUrl.trim(), {
        maxZoom: 24,
        maxNativeZoom: settings.maxNativeZoom,
        attribution: settings.tileAttribution,
      }).addTo(map);
      tileLayer.current.bringToBack();
    }
  }, [settings.tileUrl, settings.tileAttribution, settings.maxNativeZoom]);

  // Georeferenced image of the venue (offline background) ---------------
  useEffect(() => {
    const g = groups.current;
    if (!g) {
      return;
    }
    g.overlay.clearLayers();
    const b = settings.overlayBounds.split(",").map((s) => Number(s.trim()));
    if (settings.overlayUrl.trim() !== "" && b.length === 4 && b.every(Number.isFinite)) {
      L.imageOverlay(settings.overlayUrl.trim(), [
        [b[0]!, b[1]!],
        [b[2]!, b[3]!],
      ]).addTo(g.overlay);
    }
  }, [settings.overlayUrl, settings.overlayBounds]);

  // Metric grid around the start point (orientation without tiles) -------
  const origin = draft.start ?? (vehiclePlan ? { lat: vehiclePlan.start.latitude, lon: vehiclePlan.start.longitude } : undefined);
  useEffect(() => {
    const g = groups.current;
    if (!g) {
      return;
    }
    g.grid.clearLayers();
    if (!settings.grid || !finite(origin)) {
      return;
    }
    const f = new LocalFrame(origin.lat, origin.lon);
    const R = 200;
    for (let d = -R; d <= R; d += 10) {
      const major = d % 50 === 0;
      const style = { color: major ? "#5f8bb0" : "#3d6385", weight: major ? 1 : 0.5, opacity: major ? 0.5 : 0.35, interactive: false };
      const v1 = f.toLatLon({ e: d, n: -R });
      const v2 = f.toLatLon({ e: d, n: R });
      const h1 = f.toLatLon({ e: -R, n: d });
      const h2 = f.toLatLon({ e: R, n: d });
      L.polyline([toLL(v1), toLL(v2)], style).addTo(g.grid);
      L.polyline([toLL(h1), toLL(h2)], style).addTo(g.grid);
    }
  }, [settings.grid, origin?.lat, origin?.lon]); // eslint-disable-line react-hooks/exhaustive-deps

  // Plan: squares, route, start, finish -------------------------------
  const finishLL: LatLon | undefined = vehiclePlan && running
    ? { lat: vehiclePlan.finish.latitude, lon: vehiclePlan.finish.longitude }
    : draft.finish;
  useEffect(() => {
    const g = groups.current;
    if (!g) {
      return;
    }
    g.plan.clearLayers();
    const drag = editorOpen && editable;
    for (const sq of draft.squares) {
      if (!finite(sq)) {
        continue;
      }
      const corners = squareCorners(sq, sq.size_m, sq.rotation_deg);
      const hit = det?.square === sq.name;
      L.polygon(corners.map(toLL), {
        color: hit ? C.orange : C.cyan,
        weight: 2,
        dashArray: "6 4",
        fillColor: hit ? C.orange : C.cyan,
        fillOpacity: 0.08,
        interactive: false,
      }).addTo(g.plan);
      for (const c of corners) {
        L.circleMarker(toLL(c), { radius: 4, color: "#111", weight: 1, fillColor: C.yellow, fillOpacity: 1, interactive: false }).addTo(g.plan);
      }
      const m = L.marker(toLL(sq), { icon: squareCenterIcon(), draggable: drag, keyboard: false })
        .bindTooltip(`${sq.name.toUpperCase()} (${sq.size_m}×${sq.size_m} m)`, {
          permanent: true,
          direction: "top",
          offset: [0, -8],
          className: "c2-label c2-square",
        })
        .addTo(g.plan);
      m.on("dragend", () => {
        const p = m.getLatLng();
        setDraft((d) => setSquare(d, sq.name, p.lat, p.lng));
      });
    }
    const route = draft.waypoints.filter(finite);
    if (route.length > 1) {
      L.polyline(route.map(toLL), { color: "#ffffff", weight: 2, opacity: 0.7, dashArray: "4 6", interactive: false }).addTo(g.plan);
    }
    draft.waypoints.forEach((w, i) => {
      if (!finite(w)) {
        return;
      }
      const m = L.marker(toLL(w), { icon: waypointIcon(i + 1, drag), draggable: drag, keyboard: false })
        .bindTooltip(`${i + 1}. ${w.name}<br>${formatLatLon(w.lat, w.lon)}`, { direction: "right", offset: [10, 0], className: "c2-label" })
        .addTo(g.plan);
      m.on("dragend", () => {
        const p = m.getLatLng();
        setDraft((d) => ({ ...d, waypoints: d.waypoints.map((o, j) => (j === i ? { ...o, lat: p.lat, lon: p.lng } : o)) }));
      });
    });
    if (finite(draft.start)) {
      const m = L.marker(toLL(draft.start), { icon: startIcon(), draggable: drag, keyboard: false })
        .bindTooltip("BAŞLANGIÇ", { permanent: true, direction: "bottom", offset: [0, 8], className: "c2-label" })
        .addTo(g.plan);
      m.on("dragend", () => {
        const p = m.getLatLng();
        setDraft((d) => ({ ...d, start: { name: d.start?.name ?? "Başlangıç", lat: p.lat, lon: p.lng } }));
      });
    }
    if (finite(finishLL)) {
      const radius = (running ? vehiclePlan?.finish_radius_m : draft.finish_radius_m) ?? 4;
      L.circle(toLL(finishLL), { radius, color: C.green, weight: 2, fillColor: C.green, fillOpacity: 0.08, interactive: false }).addTo(g.plan);
      const m = L.marker(toLL(finishLL), { icon: finishIcon(), draggable: drag, keyboard: false })
        .bindTooltip(`VARIŞ (${radius} m)`, { permanent: true, direction: "bottom", offset: [0, 8], className: "c2-label" })
        .addTo(g.plan);
      m.on("dragend", () => {
        const p = m.getLatLng();
        setDraft((d) => ({ ...d, finish: { name: d.finish?.name ?? "Varış", lat: p.lat, lon: p.lng } }));
      });
    }
  }, [draft, editorOpen, editable, det?.square, running, vehiclePlan, finishLL?.lat, finishLL?.lon]); // eslint-disable-line react-hooks/exhaustive-deps

  // Trail (seyir izi) and its frozen last point ---------------------------
  const trailPoints = useMemo<LatLon[]>(() => {
    if (!trail) {
      return [];
    }
    const out: LatLon[] = [];
    for (let i = 0; i < trail.latitudes.length; i++) {
      const p = { lat: trail.latitudes[i]!, lon: trail.longitudes[i]! };
      if (finite(p)) {
        out.push(p);
      }
    }
    return out;
  }, [trail]);
  const lastPoint = trail?.frozen === true ? trailPoints[trailPoints.length - 1] : undefined;
  const lastToFinish = lastPoint && finite(finishLL) ? haversineM(lastPoint, finishLL) : NaN;

  useEffect(() => {
    const g = groups.current;
    if (!g) {
      return;
    }
    g.trail.clearLayers();
    if (trailPoints.length > 1) {
      L.polyline(trailPoints.map(toLL), { color: C.yellow, weight: 3, dashArray: "8 5", interactive: false }).addTo(g.trail);
    }
    if (lastPoint) {
      const t = trail?.mission_times_s[trail.mission_times_s.length - 1];
      L.marker(toLL(lastPoint), { icon: finalPointIcon(), keyboard: false, zIndexOffset: 500 })
        .bindTooltip(
          `SON NOKTA ${mmss(t)}<br>${formatLatLon(lastPoint.lat, lastPoint.lon)}` +
            (Number.isFinite(lastToFinish) ? `<br>Varışa uzaklık: ${formatDistance(lastToFinish)}` : ""),
          { permanent: true, direction: "right", offset: [10, 0], className: "c2-label c2-final" },
        )
        .addTo(g.trail);
    }
  }, [trailPoints, lastPoint, lastToFinish, trail]);

  // Surfacing marks (from the event log) ----------------------------------
  const squareEntries = useMemo(
    () => (log?.events ?? []).filter((e) => e.type === EventType.SQUARE_ENTERED),
    [log],
  );
  useEffect(() => {
    const g = groups.current;
    if (!g) {
      return;
    }
    g.marks.clearLayers();
    let n = 0;
    for (const ev of log?.events ?? []) {
      if (ev.type !== EventType.SURFACED || !finite({ lat: ev.latitude, lon: ev.longitude })) {
        continue;
      }
      n += 1;
      L.marker([ev.latitude, ev.longitude], { icon: surfaceIcon(n), keyboard: false })
        .bindTooltip(`Y${n} ${mmss(ev.mission_time_s)}${ev.square ? ` · ${ev.square}` : ""}`, {
          permanent: true,
          direction: "left",
          offset: [-10, 0],
          className: "c2-label",
        })
        .addTo(g.marks);
    }
  }, [log]);

  // Detected object ------------------------------------------------------
  useEffect(() => {
    const g = groups.current;
    if (!g) {
      return;
    }
    g.target.clearLayers();
    if (!det || !finite({ lat: det.latitude, lon: det.longitude })) {
      return;
    }
    L.marker([det.latitude, det.longitude], { icon: targetIcon(), keyboard: false, zIndexOffset: 1000 })
      .bindTooltip(
        `TESPİT: ${det.class_name.toUpperCase()} (${det.square !== "" ? det.square.toUpperCase() : "KARE DIŞI"})<br>` +
          `${formatLatLon(det.latitude, det.longitude)} · ${mmss(det.mission_time_s)}`,
        { permanent: true, direction: "right", offset: [14, 0], className: "c2-label c2-target" },
      )
      .addTo(g.target);
  }, [det]);

  // Vehicle ----------------------------------------------------------------
  useEffect(() => {
    const g = groups.current;
    const map = mapRef.current;
    if (!g || !map) {
      return;
    }
    if (!tel?.position_valid || !finite({ lat: tel.latitude, lon: tel.longitude })) {
      g.vehicle.clearLayers();
      vehicleMarker.current = undefined;
      return;
    }
    const ll: L.LatLngTuple = [tel.latitude, tel.longitude];
    if (!vehicleMarker.current) {
      vehicleMarker.current = L.marker(ll, { icon: vehicleIcon(tel.heading_deg, telStale), keyboard: false, zIndexOffset: 800 })
        .bindTooltip("ARAÇ", { permanent: true, direction: "bottom", offset: [0, 12], className: "c2-label" })
        .addTo(g.vehicle);
    } else {
      vehicleMarker.current.setLatLng(ll);
      vehicleMarker.current.setIcon(vehicleIcon(tel.heading_deg, telStale));
    }
    if (!centered.current) {
      centered.current = true;
      map.setView(ll, 20);
    } else if (settings.followVehicle && !map.getBounds().pad(-0.2).contains(ll)) {
      map.panTo(ll);
    }
  }, [tel, telStale, settings.followVehicle]);

  // Ruler -------------------------------------------------------------------
  const rulerDistance = ruler.a && ruler.b ? haversineM(ruler.a, ruler.b) : NaN;
  useEffect(() => {
    const g = groups.current;
    if (!g) {
      return;
    }
    g.ruler.clearLayers();
    for (const p of [ruler.a, ruler.b]) {
      if (p) {
        L.marker(toLL(p), { icon: rulerIcon(), keyboard: false, interactive: false }).addTo(g.ruler);
      }
    }
    if (ruler.a && ruler.b) {
      L.polyline([toLL(ruler.a), toLL(ruler.b)], { color: C.yellow, weight: 2, interactive: false }).addTo(g.ruler);
      const mid: L.LatLngTuple = [(ruler.a.lat + ruler.b.lat) / 2, (ruler.a.lon + ruler.b.lon) / 2];
      L.tooltip({ permanent: true, direction: "top", className: "c2-label c2-ruler" })
        .setLatLng(mid)
        .setContent(`${formatDistance(rulerDistance)} · ${bearingDeg(ruler.a, ruler.b).toFixed(0)}°`)
        .addTo(g.ruler);
    }
  }, [ruler, rulerDistance]);

  // Clicks -------------------------------------------------------------------
  const snapTargets = (): LatLon[] => {
    const out: LatLon[] = [];
    if (lastPoint) {
      out.push(lastPoint);
    }
    if (finite(finishLL)) {
      out.push(finishLL);
    }
    if (finite(draft.start)) {
      out.push(draft.start);
    }
    out.push(...draft.waypoints.filter(finite), ...draft.squares.filter(finite));
    if (det && finite({ lat: det.latitude, lon: det.longitude })) {
      out.push({ lat: det.latitude, lon: det.longitude });
    }
    if (tel?.position_valid === true) {
      out.push({ lat: tel.latitude, lon: tel.longitude });
    }
    return out;
  };
  clickRef.current = (ll, px) => {
    const map = mapRef.current;
    if (mode === "ruler") {
      let p = ll;
      if (map) {
        let best = 14;
        for (const t of snapTargets()) {
          const d = map.latLngToContainerPoint(toLL(t)).distanceTo(px);
          if (d < best) {
            best = d;
            p = t;
          }
        }
      }
      setRuler((r) => (!r.a || r.b ? { a: p } : { a: r.a, b: p }));
      return;
    }
    if (!editable) {
      return;
    }
    if (mode === "waypoint") {
      setDraft((d) => ({ ...d, waypoints: [...d.waypoints, { name: `WP${d.waypoints.length + 1}`, ...ll }] }));
    } else if (mode === "Kare 1" || mode === "Kare 2") {
      setDraft((d) => setSquare(d, mode, ll.lat, ll.lon));
      setMode("pan");
    } else if (mode === "start") {
      setDraft((d) => ({ ...d, start: { name: "Başlangıç", ...ll } }));
      setMode("pan");
    } else if (mode === "finish") {
      setDraft((d) => ({ ...d, finish: { name: "Varış", ...ll } }));
      setMode("pan");
    }
  };

  // Actions -------------------------------------------------------------------
  const doUpload = async () => {
    const { errors } = validateDraft(draft);
    if (errors.length > 0) {
      setUpload({ ok: false, text: errors.join("; ") });
      return;
    }
    if (!context.callService) {
      setUpload({ ok: false, text: "Servis çağrısı yok: foxglove_bridge'e bağlanın" });
      return;
    }
    setUploading(true);
    try {
      const res = (await context.callService(SERVICE.upload, draftToRequest(draft))) as UploadResponse;
      setUpload({ ok: res.success, text: res.message });
    } catch (err) {
      setUpload({ ok: false, text: err instanceof Error ? err.message : String(err) });
    } finally {
      setUploading(false);
    }
  };

  const fit = () => {
    const map = mapRef.current;
    if (!map) {
      return;
    }
    const pts = [...snapTargets(), ...trailPoints];
    if (pts.length === 1) {
      map.setView(toLL(pts[0]!), 20);
    } else if (pts.length > 1) {
      map.fitBounds(L.latLngBounds(pts.map(toLL)).pad(0.15), { maxZoom: 21 });
    }
  };

  const synced = sameAsVehicle(draft, vehiclePlan);
  const elapsed = status?.elapsed_s ?? 0;
  const toolBtn = (active: boolean, disabled = false): React.CSSProperties => ({
    ...smallButton,
    width: "100%",
    padding: "6px 8px",
    marginBottom: 4,
    background: active ? C.accent : "rgba(20,34,48,0.92)",
    color: active ? "#0b1117" : disabled ? C.dim : C.text,
    fontWeight: 600,
    cursor: disabled ? "not-allowed" : "pointer",
  });
  const toggleMode = (m: Mode) => setMode((cur) => (cur === m ? "pan" : m));

  return (
    <div className={`c2map${mode !== "pan" ? " mode-crosshair" : ""}`} style={{ ...rootStyle, overflow: "hidden", display: "flex", flexDirection: "column" }}>
      <SimBanner simulation={status?.simulation} />
      <div style={{ position: "relative", flex: 1, minHeight: 0 }}>
        <div ref={containerRef} style={{ position: "absolute", inset: 0 }} />

        {/* Square entry notifications (Kare Giriş Bildirimi) */}
        <div style={{ position: "absolute", top: 8, left: "50%", transform: "translateX(-50%)", zIndex: 900, display: "flex", flexDirection: "column", gap: 4, alignItems: "center", pointerEvents: "none" }}>
          {squareEntries.map((ev, i) => {
            const fresh = running && elapsed - ev.mission_time_s < 15;
            return (
              <div
                key={i}
                style={{
                  background: "rgba(10,20,30,0.92)",
                  border: `2px solid ${fresh ? C.green : C.border}`,
                  borderRadius: 6,
                  padding: fresh ? "6px 14px" : "3px 10px",
                  fontWeight: 700,
                  fontSize: fresh ? 15 : 12,
                  color: C.text,
                  animation: fresh ? "c2pulse 1s infinite" : undefined,
                }}
              >
                <span style={{ color: C.green }}>●</span> {ev.text}
              </div>
            );
          })}
        </div>

        {/* Toolbar */}
        <div style={{ position: "absolute", top: 8, right: 8, width: 168, zIndex: 900 }} onMouseDown={(e) => e.stopPropagation()} onDoubleClick={(e) => e.stopPropagation()}>
          <button style={toolBtn(mode === "waypoint", !editable)} disabled={!editable} onClick={() => toggleMode("waypoint")}>
            Waypoint Tanımla
          </button>
          <button style={toolBtn(mode === "ruler")} onClick={() => toggleMode("ruler")}>
            Mesafe Cetveli
          </button>
          <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: 4 }}>
            {(["Kare 1", "Kare 2", "start", "finish"] as const).map((m) => (
              <button key={m} style={{ ...toolBtn(mode === m, !editable), marginBottom: 0, fontSize: 11 }} disabled={!editable} onClick={() => toggleMode(m)}>
                {m === "start" ? "Başlangıç" : m === "finish" ? "Varış" : m}
              </button>
            ))}
          </div>
          <div style={{ height: 6 }} />
          <button style={toolBtn(editorOpen)} onClick={() => setEditorOpen((o) => !o)}>
            Planı Düzenle (koordinat)
          </button>
          <button
            style={{ ...toolBtn(false, !editable || uploading), background: !editable ? "#33465a" : synced ? "rgba(20,34,48,0.92)" : C.orange, color: !editable ? C.dim : synced ? C.text : "#0b1117" }}
            disabled={!editable || uploading}
            onClick={() => void doUpload()}
            title="Planı araca gönderir (görev başlamadan önce)"
          >
            {uploading ? "Yükleniyor…" : "Planı Araca Yükle"}
          </button>
          <div style={{ display: "flex", gap: 4 }}>
            <button style={{ ...toolBtn(false), flex: 1 }} onClick={fit}>
              Ortala
            </button>
            <button style={{ ...toolBtn(settings.followVehicle), flex: 1 }} onClick={() => setSettings((s) => ({ ...s, followVehicle: !s.followVehicle }))}>
              Takip
            </button>
          </div>
          <div style={{ background: "rgba(10,20,30,0.9)", border: `1px solid ${C.border}`, borderRadius: 4, padding: 6, fontSize: 12, color: C.text }}>
            <div>
              Cetvel: <b style={{ color: C.yellow }}>{Number.isFinite(rulerDistance) ? formatDistance(rulerDistance) : "-- m"}</b>
              {(ruler.a || ruler.b) && (
                <button style={{ ...smallButton, padding: "0 5px", marginLeft: 6 }} onClick={() => setRuler({})}>
                  ✕
                </button>
              )}
            </div>
            {lastPoint && (
              <div style={{ marginTop: 3 }}>
                Son nokta → varış: <b style={{ color: C.red }}>{formatDistance(lastToFinish)}</b>
              </div>
            )}
            <div style={{ marginTop: 3 }}>
              Araçtaki plan:{" "}
              {vehiclePlan ? (
                synced ? <Badge color={C.green}>#{vehiclePlan.plan_id} aynı</Badge> : <Badge color={C.orange}>farklı</Badge>
              ) : (
                <Badge color={C.dim}>yok</Badge>
              )}
            </div>
            {upload && <div style={{ marginTop: 3, color: upload.ok ? C.green : C.red }}>{upload.text}</div>}
          </div>
        </div>

        {/* Legend */}
        <div style={{ position: "absolute", left: 8, bottom: 36, zIndex: 900, background: "rgba(10,20,30,0.85)", border: `1px solid ${C.border}`, borderRadius: 4, padding: "4px 8px", fontSize: 11, color: C.text, lineHeight: 1.6, pointerEvents: "none" }}>
          <div><span style={{ color: C.yellow }}>- - -</span> Seyir izi</div>
          <div><span style={{ color: C.cyan }}>▭</span> İnceleme alanı (kare)</div>
          <div><span style={{ color: "#ff5a36" }}>⬤</span> Tespit edilen obje</div>
          <div><span style={{ color: C.cyan }}>●</span> Yüzeye çıkış</div>
          <div><span style={{ color: C.red }}>◆</span> Son nokta (varış)</div>
          <div><span style={{ color: C.green }}>◯</span> Varış ({draft.finish_radius_m} m)</div>
        </div>

        {mode !== "pan" && (
          <div style={{ position: "absolute", bottom: 8, left: "50%", transform: "translateX(-50%)", zIndex: 900, background: "rgba(10,20,30,0.92)", border: `1px solid ${C.accent}`, borderRadius: 4, padding: "4px 10px", color: C.text, fontSize: 12 }}>
            {MODE_HINT[mode]}
          </div>
        )}
        {!finite(origin) && !tel?.position_valid && (
          <div style={{ position: "absolute", bottom: 40, left: "50%", transform: "translateX(-50%)", zIndex: 900, color: C.dim, fontSize: 12 }}>
            Plan yok: "Planı Düzenle" ile başlangıç, kareler ve varış noktasını girin.
          </div>
        )}

        {editorOpen && (
          <PlanEditor
            draft={draft}
            setDraft={setDraft}
            disabled={!editable}
            onClose={() => setEditorOpen(false)}
            onLoadVehicle={vehiclePlan ? () => setDraft(planToDraft(vehiclePlan)) : undefined}
          />
        )}
      </div>
    </div>
  );
}

export function initMapPanel(context: PanelExtensionContext): () => void {
  context.setDefaultPanelTitle("K-K Harita");
  const root = createRoot(context.panelElement);
  root.render(<MapPanel context={context} />);
  return () => {
    root.unmount();
  };
}
