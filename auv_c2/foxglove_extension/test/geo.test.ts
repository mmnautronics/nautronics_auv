import assert from "node:assert/strict";
import { test } from "node:test";

import {
  bearingDeg,
  haversineM,
  inSquare,
  LocalFrame,
  parseCoordinate,
  parseLatLonPair,
  squareCorners,
  validLatLon,
} from "../src/shared/geo";

const POOL = { lat: 40.72304, lon: 29.82703 };

test("local frame round trip", () => {
  const f = new LocalFrame(POOL.lat, POOL.lon);
  const p = f.toLatLon({ e: 25, n: -12 });
  const en = f.toEN(p);
  assert.ok(Math.abs(en.e - 25) < 1e-6);
  assert.ok(Math.abs(en.n + 12) < 1e-6);
  // spherical haversine vs ellipsoidal tangent plane: < 0.5 % apart
  assert.ok(Math.abs(haversineM(POOL, p) / Math.hypot(25, 12) - 1) < 0.005);
});

test("bearing", () => {
  const f = new LocalFrame(POOL.lat, POOL.lon);
  assert.ok(Math.abs(bearingDeg(POOL, f.toLatLon({ e: 0, n: 10 })) - 0) < 0.01);
  assert.ok(Math.abs(bearingDeg(POOL, f.toLatLon({ e: 10, n: 0 })) - 90) < 0.01);
  assert.ok(Math.abs(bearingDeg(POOL, f.toLatLon({ e: -10, n: 0 })) - 270) < 0.01);
});

test("square corners and containment (rotation clockwise from north)", () => {
  const corners = squareCorners(POOL, 4, 0);
  assert.equal(corners.length, 4);
  for (const c of corners) {
    assert.ok(Math.abs(haversineM(POOL, c) / (Math.SQRT2 * 2) - 1) < 0.005);
  }
  const f = new LocalFrame(POOL.lat, POOL.lon);
  assert.ok(inSquare(f.toLatLon({ e: 1.9, n: 1.9 }), POOL, 4, 0));
  assert.ok(!inSquare(f.toLatLon({ e: 2.1, n: 0 }), POOL, 4, 0));
  // rotated 45 deg: (2.5, 0) is inside (half diagonal 2.83), (1.9, 1.9) is not
  assert.ok(inSquare(f.toLatLon({ e: 2.5, n: 0 }), POOL, 4, 45));
  assert.ok(!inSquare(f.toLatLon({ e: 1.9, n: 1.9 }), POOL, 4, 45));
});

test("typed coordinates", () => {
  const close = (a: number, b: number) => Math.abs(a - b) < 1e-7;
  assert.ok(close(parseCoordinate("40.723041"), 40.723041));
  assert.ok(close(parseCoordinate("40,723041"), 40.723041));
  assert.ok(close(parseCoordinate("40 43.3825 N"), 40 + 43.3825 / 60));
  assert.ok(close(parseCoordinate("40°43'22.95\"N"), 40 + 43 / 60 + 22.95 / 3600));
  assert.ok(close(parseCoordinate("29 49.6 B"), -(29 + 49.6 / 60)));
  assert.ok(close(parseCoordinate("-29.5"), -29.5));
  assert.ok(Number.isNaN(parseCoordinate("")));
  assert.ok(Number.isNaN(parseCoordinate("abc")));
  assert.ok(Number.isNaN(parseCoordinate("40 61 N")));
  assert.deepEqual(parseLatLonPair("40.72304, 29.82703"), POOL);
  assert.equal(parseLatLonPair("0, 0"), undefined);
  assert.ok(!validLatLon(91, 0));
});
