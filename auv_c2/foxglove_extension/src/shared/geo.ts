// Same formulas as auv_c2/geo.py (WGS84 local tangent plane, haversine).

const WGS84_A = 6378137.0;
const WGS84_F = 1 / 298.257223563;
const WGS84_E2 = WGS84_F * (2 - WGS84_F);
const EARTH_MEAN_RADIUS = 6371008.8;
const DEG = Math.PI / 180;

export type LatLon = { lat: number; lon: number };
export type EN = { e: number; n: number };

function scale(lat0: number): { m: number; nCos: number } {
  const s = Math.sin(lat0 * DEG);
  const w = Math.sqrt(1 - WGS84_E2 * s * s);
  const m = (WGS84_A * (1 - WGS84_E2)) / w ** 3;
  const n = WGS84_A / w;
  return { m, nCos: n * Math.cos(lat0 * DEG) };
}

export class LocalFrame {
  public constructor(
    public readonly lat0: number,
    public readonly lon0: number,
  ) {}

  public toEN(p: LatLon): EN {
    const { m, nCos } = scale(this.lat0);
    const dlon = ((((p.lon - this.lon0 + 540) % 360) + 360) % 360) - 180;
    return { e: dlon * DEG * nCos, n: (p.lat - this.lat0) * DEG * m };
  }

  public toLatLon(p: EN): LatLon {
    const { m, nCos } = scale(this.lat0);
    return { lat: this.lat0 + p.n / m / DEG, lon: this.lon0 + p.e / nCos / DEG };
  }
}

/** Great-circle distance in metres (the distance ruler). */
export function haversineM(a: LatLon, b: LatLon): number {
  const p1 = a.lat * DEG;
  const p2 = b.lat * DEG;
  const dp = p2 - p1;
  const dl = (b.lon - a.lon) * DEG;
  const h = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
  return 2 * EARTH_MEAN_RADIUS * Math.asin(Math.min(1, Math.sqrt(h)));
}

/** Initial bearing a -> b, compass degrees. */
export function bearingDeg(a: LatLon, b: LatLon): number {
  const p1 = a.lat * DEG;
  const p2 = b.lat * DEG;
  const dl = (b.lon - a.lon) * DEG;
  const y = Math.sin(dl) * Math.cos(p2);
  const x = Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl);
  return ((Math.atan2(y, x) / DEG) % 360 + 360) % 360;
}

/** Corners of a square (centre, side, rotation clockwise from north). */
export function squareCorners(c: LatLon, sizeM: number, rotationDeg: number): LatLon[] {
  const frame = new LocalFrame(c.lat, c.lon);
  const h = sizeM / 2;
  const a = -rotationDeg * DEG; // clockwise from north = negative CCW rotation
  const ca = Math.cos(a);
  const sa = Math.sin(a);
  return [
    [-h, -h],
    [h, -h],
    [h, h],
    [-h, h],
  ].map(([u, v]) => frame.toLatLon({ e: ca * u! - sa * v!, n: sa * u! + ca * v! }));
}

/** Point inside a square (border counts, like the spec and auv_c2/plan.py). */
export function inSquare(p: LatLon, c: LatLon, sizeM: number, rotationDeg: number): boolean {
  const en = new LocalFrame(c.lat, c.lon).toEN(p);
  const a = rotationDeg * DEG;
  const u = Math.cos(a) * en.e - Math.sin(a) * en.n;
  const v = Math.sin(a) * en.e + Math.cos(a) * en.n;
  const h = sizeM / 2 + 1e-9;
  return Math.abs(u) <= h && Math.abs(v) <= h;
}

export function validLatLon(lat: number, lon: number): boolean {
  return (
    Number.isFinite(lat) &&
    Number.isFinite(lon) &&
    Math.abs(lat) <= 90 &&
    Math.abs(lon) <= 180 &&
    !(lat === 0 && lon === 0)
  );
}

/**
 * Parse a coordinate typed by a person: decimal degrees ("40.723041"),
 * degrees + decimal minutes ("40 43.3825 N") or DMS ("40°43'22.95\"N").
 * Returns NaN when the text is not a coordinate.
 */
export function parseCoordinate(text: string): number {
  const t = text.trim().toUpperCase().replace(/,/g, ".");
  if (t.length === 0) {
    return NaN;
  }
  const hemi = /[NSEWKGDB]$/.exec(t)?.[0]; // K/G/D/B: Kuzey Güney Doğu Batı
  const negative = t.startsWith("-") || hemi === "S" || hemi === "W" || hemi === "G" || hemi === "B";
  const nums = t.match(/\d+(?:\.\d+)?/g)?.map(Number) ?? [];
  if (nums.length === 0 || nums.length > 3) {
    return NaN;
  }
  const [d = 0, m = 0, s = 0] = nums;
  if (m >= 60 || s >= 60) {
    return NaN;
  }
  const value = d + m / 60 + s / 3600;
  return negative ? -value : value;
}

export function formatLatLon(lat: number, lon: number, digits = 6): string {
  if (!Number.isFinite(lat) || !Number.isFinite(lon)) {
    return "—";
  }
  return `${Math.abs(lat).toFixed(digits)}° ${lat >= 0 ? "N" : "S"}, ${Math.abs(lon).toFixed(digits)}° ${lon >= 0 ? "E" : "W"}`;
}

export function formatDistance(m: number): string {
  if (!Number.isFinite(m)) {
    return "—";
  }
  return m < 1000 ? `${m.toFixed(2)} m` : `${(m / 1000).toFixed(3)} km`;
}

/** "40.7230412, 29.8270315" (decimal, dot) -> {lat, lon}; undefined otherwise. */
export function parseLatLonPair(text: string): LatLon | undefined {
  const m = /^\s*(-?\d+(?:\.\d+)?)\s*[,;\s]\s*(-?\d+(?:\.\d+)?)\s*$/.exec(text);
  if (!m) {
    return undefined;
  }
  const lat = Number(m[1]);
  const lon = Number(m[2]);
  return validLatLon(lat, lon) ? { lat, lon } : undefined;
}
