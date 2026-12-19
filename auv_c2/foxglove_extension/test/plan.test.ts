import assert from "node:assert/strict";
import { test } from "node:test";

import { LocalFrame } from "../src/shared/geo";
import {
  draftFromJson,
  draftToJson,
  draftToRequest,
  emptyDraft,
  type PlanDraft,
  planToDraft,
  routeFromSquares,
  sameAsVehicle,
  setSquare,
  validateDraft,
} from "../src/shared/plan";

const f = new LocalFrame(40.72304, 29.82703);
const at = (e: number, n: number) => f.toLatLon({ e, n });

function fullDraft(): PlanDraft {
  let d = emptyDraft();
  d = { ...d, start: { name: "Başlangıç", ...at(0, 0) }, finish: { name: "Varış", ...at(50, 5) } };
  d = setSquare(d, "Kare 2", at(35, -5).lat, at(35, -5).lon);
  d = setSquare(d, "Kare 1", at(20, 3).lat, at(20, 3).lon);
  return routeFromSquares(d);
}

test("empty draft is rejected", () => {
  const { errors } = validateDraft(emptyDraft());
  assert.ok(errors.length >= 3);
});

test("complete draft validates; squares sorted; route has 3 points", () => {
  const d = fullDraft();
  assert.deepEqual(
    d.squares.map((s) => s.name),
    ["Kare 1", "Kare 2"],
  );
  assert.equal(d.waypoints.length, 3);
  assert.equal(d.waypoints[2]!.name, "Varış");
  const { errors, warnings } = validateDraft(d);
  assert.deepEqual(errors, []);
  assert.deepEqual(warnings, []);
});

test("far away point is an error", () => {
  const d = fullDraft();
  d.waypoints.push({ name: "uzak", ...at(5000, 0) });
  assert.ok(validateDraft(d).errors.some((e) => e.startsWith("uzak")));
});

test("service request round trip and comparison with vehicle plan", () => {
  const d = fullDraft();
  const req = draftToRequest(d);
  assert.equal(req.plan.squares.length, 2);
  assert.equal(req.plan.finish_radius_m, 4);
  assert.ok(sameAsVehicle(d, req.plan));
  assert.deepEqual(planToDraft(req.plan), d);
  const moved = setSquare(d, "Kare 1", at(21, 3).lat, at(21, 3).lon);
  assert.ok(!sameAsVehicle(moved, req.plan));
  assert.ok(!sameAsVehicle(d, undefined));
});

test("json export/import", () => {
  const d = fullDraft();
  assert.deepEqual(draftFromJson(draftToJson(d)), d);
});
