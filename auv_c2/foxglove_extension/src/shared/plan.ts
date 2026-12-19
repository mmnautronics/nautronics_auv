// Plan draft edited in the Map panel. Same JSON layout as auv_c2/plan.py
// (Plan.to_dict), so plan files can be shared between the UI and the vehicle.
import { haversineM, validLatLon } from "./geo";
import type { GeoWaypoint, MissionPlan } from "./types";

export type Pt = { name: string; lat: number; lon: number };
export type SquareDraft = Pt & { size_m: number; rotation_deg: number };
export type PlanDraft = {
  waypoints: Pt[];
  squares: SquareDraft[];
  start?: Pt;
  finish?: Pt;
  finish_radius_m: number;
};

export const MIN_SQUARE_SIZE_M = 4;
export const DEFAULT_FINISH_RADIUS_M = 4;
export const MIN_ROUTE_POINTS = 3;

export function emptyDraft(): PlanDraft {
  return { waypoints: [], squares: [], finish_radius_m: DEFAULT_FINISH_RADIUS_M };
}

export function squareByName(d: PlanDraft, name: string): SquareDraft | undefined {
  return d.squares.find((s) => s.name === name);
}

export function setSquare(d: PlanDraft, name: string, lat: number, lon: number): PlanDraft {
  const existing = squareByName(d, name);
  const sq: SquareDraft = existing
    ? { ...existing, lat, lon }
    : { name, lat, lon, size_m: MIN_SQUARE_SIZE_M, rotation_deg: 0 };
  const squares = existing ? d.squares.map((s) => (s.name === name ? sq : s)) : [...d.squares, sq];
  squares.sort((a, b) => a.name.localeCompare(b.name, "tr"));
  return { ...d, squares };
}

/** Route Kare A -> Kare B -> finish (the usual plan). */
export function routeFromSquares(d: PlanDraft, reverse = false): PlanDraft {
  const sq = reverse ? [...d.squares].reverse() : d.squares;
  const waypoints: Pt[] = sq.map((s) => ({ name: s.name, lat: s.lat, lon: s.lon }));
  if (d.finish) {
    waypoints.push({ ...d.finish, name: "Varış" });
  }
  return { ...d, waypoints };
}

export function validateDraft(d: PlanDraft): { errors: string[]; warnings: string[] } {
  const errors: string[] = [];
  const warnings: string[] = [];
  if (!d.start) {
    errors.push("başlangıç noktası yok");
  }
  if (!d.finish) {
    errors.push("varış noktası yok (hakem girer)");
  }
  const pts: [string, Pt | undefined][] = [
    ["başlangıç", d.start],
    ["varış", d.finish],
    ...d.waypoints.map((w, i): [string, Pt] => [w.name || `WP${i + 1}`, w]),
    ...d.squares.map((s): [string, Pt] => [s.name, s]),
  ];
  for (const [label, p] of pts) {
    if (p && !validLatLon(p.lat, p.lon)) {
      errors.push(`${label}: geçersiz koordinat`);
    }
  }
  if (d.squares.length !== 2) {
    errors.push(`2 kare gerekli (${d.squares.length} var)`);
  }
  for (const s of d.squares) {
    if (!(s.size_m > 0)) {
      errors.push(`${s.name}: kenar uzunluğu geçersiz`);
    } else if (s.size_m < MIN_SQUARE_SIZE_M) {
      warnings.push(`${s.name}: kenar ${s.size_m} m < 4 m (şartname)`);
    }
  }
  if (!(d.finish_radius_m > 0)) {
    errors.push("varış yarıçapı geçersiz");
  } else if (d.finish_radius_m !== DEFAULT_FINISH_RADIUS_M) {
    warnings.push(`varış yarıçapı ${d.finish_radius_m} m (şartname: 4 m)`);
  }
  if (d.waypoints.length < MIN_ROUTE_POINTS) {
    warnings.push(`rota ${d.waypoints.length} noktalı (en az ${MIN_ROUTE_POINTS})`);
  }
  if (errors.length === 0 && d.start) {
    for (const [label, p] of pts) {
      if (p && haversineM(d.start, p) > 2000) {
        errors.push(`${label}: başlangıca ${haversineM(d.start, p).toFixed(0)} m uzak, kontrol edin`);
      }
    }
  }
  return { errors, warnings };
}

const gw = (p: Pt): GeoWaypoint => ({ name: p.name, latitude: p.lat, longitude: p.lon });
const pt = (w: GeoWaypoint): Pt => ({ name: w.name, lat: w.latitude, lon: w.longitude });

/** Request of auv_interfaces/srv/UploadMission. */
export function draftToRequest(d: PlanDraft): { plan: MissionPlan } {
  return {
    plan: {
      header: { stamp: { sec: 0, nanosec: 0 }, frame_id: "" },
      plan_id: 0,
      waypoints: d.waypoints.map(gw),
      squares: d.squares.map((s) => ({
        name: s.name,
        latitude: s.lat,
        longitude: s.lon,
        size_m: s.size_m,
        rotation_deg: s.rotation_deg,
      })),
      start: gw(d.start ?? { name: "", lat: 0, lon: 0 }),
      finish: gw(d.finish ?? { name: "", lat: 0, lon: 0 }),
      finish_radius_m: d.finish_radius_m,
    },
  };
}

export function planToDraft(p: MissionPlan): PlanDraft {
  return {
    waypoints: p.waypoints.map(pt),
    squares: p.squares.map((s) => ({
      name: s.name,
      lat: s.latitude,
      lon: s.longitude,
      size_m: s.size_m,
      rotation_deg: s.rotation_deg,
    })),
    start: pt(p.start),
    finish: pt(p.finish),
    finish_radius_m: p.finish_radius_m,
  };
}

function samePt(a: Pt | undefined, b: Pt | undefined): boolean {
  if (!a || !b) {
    return a === b;
  }
  return a.name === b.name && Math.abs(a.lat - b.lat) < 1e-9 && Math.abs(a.lon - b.lon) < 1e-9;
}

export function sameAsVehicle(d: PlanDraft, p: MissionPlan | undefined): boolean {
  if (!p) {
    return false;
  }
  const v = planToDraft(p);
  return (
    samePt(d.start, v.start) &&
    samePt(d.finish, v.finish) &&
    Math.abs(d.finish_radius_m - v.finish_radius_m) < 1e-9 &&
    d.waypoints.length === v.waypoints.length &&
    d.waypoints.every((w, i) => samePt(w, v.waypoints[i])) &&
    d.squares.length === v.squares.length &&
    d.squares.every((s, i) => {
      const o = v.squares[i]!;
      return samePt(s, o) && s.size_m === o.size_m && s.rotation_deg === o.rotation_deg;
    })
  );
}

export function draftToJson(d: PlanDraft): string {
  return JSON.stringify(d, undefined, 2);
}

export function draftFromJson(text: string): PlanDraft {
  const o = JSON.parse(text) as Partial<PlanDraft>;
  const num = (v: unknown) => Number(v);
  const p = (x: Partial<Pt> | undefined, name: string): Pt | undefined =>
    x ? { name: String(x.name ?? name), lat: num(x.lat), lon: num(x.lon) } : undefined;
  return {
    waypoints: (o.waypoints ?? []).map((w, i) => p(w, `WP${i + 1}`)!),
    squares: (o.squares ?? []).map((s, i) => ({
      ...p(s, `Kare ${i + 1}`)!,
      size_m: s.size_m != undefined ? num(s.size_m) : MIN_SQUARE_SIZE_M,
      rotation_deg: s.rotation_deg != undefined ? num(s.rotation_deg) : 0,
    })),
    start: p(o.start, "Başlangıç"),
    finish: p(o.finish, "Varış"),
    finish_radius_m: o.finish_radius_m != undefined ? num(o.finish_radius_m) : DEFAULT_FINISH_RADIUS_M,
  };
}
