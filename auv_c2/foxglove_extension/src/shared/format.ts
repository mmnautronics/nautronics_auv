import type { RosTime } from "./types";

export function mmss(seconds: number | undefined): string {
  if (seconds == undefined || !Number.isFinite(seconds) || seconds < 0) {
    return "--:--";
  }
  const s = Math.floor(seconds);
  return `${String(Math.floor(s / 60)).padStart(2, "0")}:${String(s % 60).padStart(2, "0")}`;
}

export function stampSec(t: RosTime | undefined): number {
  if (!t) {
    return NaN;
  }
  return t.sec + (t.nsec ?? t.nanosec ?? 0) * 1e-9;
}

export function num(v: number | undefined, digits = 1, unit = ""): string {
  if (v == undefined || !Number.isFinite(v)) {
    return "—";
  }
  return `${v.toFixed(digits)}${unit}`;
}
