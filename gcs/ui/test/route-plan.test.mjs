import assert from "node:assert/strict";
import { test } from "node:test";
import { moveWaypoint, parseWaypoints, routeLengthM, routeProblems, waypointsText } from "../src/route-plan.ts";

const wp = (lat, lon, alt = 12, hold = 0) => ({ lat_deg: lat, lon_deg: lon, alt_rel_m: alt, hold_s: hold });

test("pasted lines keep their altitude and hold, and fill in the default altitude", () => {
  const w = parseWaypoints("23.2917001, 77.2735003\n\n23.2918; 77.2736; 25\n23.2919 77.2737 20 5\n", 12);
  assert.deepEqual(w, [wp(23.2917001, 77.2735003), wp(23.2918, 77.2736, 25), wp(23.2919, 77.2737, 20, 5)]);
});

test("a line that is not a waypoint is named", () => {
  assert.throws(() => parseWaypoints("23.29, 77.27\nhello", 12), /line 2/);
  assert.throws(() => parseWaypoints("123.29, 77.27", 12), /line 1/);
  assert.throws(() => parseWaypoints("1, 2, 3, 4, 5", 12), /line 1/);
});

test("the text form reads back to the same waypoints", () => {
  const w = [wp(-35.3632511, 149.1652235, 15, 3), wp(-35.3635, 149.1655)];
  assert.deepEqual(parseWaypoints(waypointsText(w), 99), w);
});

test("waypoints rs_core would refuse are reported before sending", () => {
  assert.deepEqual(routeProblems([]), ["add at least one waypoint"]);
  assert.deepEqual(routeProblems([wp(23.29, 77.27), wp(0, 0), wp(23.29, 77.27, 1), wp(23.29, 77.27, 12, 601)]),
    ["waypoint 2: no valid position", "waypoint 3: altitude below 2 m", "waypoint 4: hold must be 0 to 600 s"]);
  assert.deepEqual(routeProblems([wp(23.29, 77.27, NaN)]), ["waypoint 1: altitude below 2 m"]);
  assert.deepEqual(routeProblems(Array.from({ length: 501 }, () => wp(23.29, 77.27))), ["at most 500 waypoints"]);
  assert.deepEqual(routeProblems([wp(23.29, 77.27)]), []);
});

test("route length counts the leg from the drone", () => {
  // 0.001 degree of latitude is about 111.3 m.
  const w = [wp(23.001, 77), wp(23.002, 77)];
  assert.ok(Math.abs(routeLengthM(w) - 111.3) < 0.5);
  assert.ok(Math.abs(routeLengthM(w, { lat: 23, lon: 77 }) - 222.6) < 1);
  assert.equal(routeLengthM([]), 0);
});

test("moving a waypoint swaps it with its neighbour and stops at the ends", () => {
  const w = [wp(1, 1), wp(2, 2), wp(3, 3)];
  assert.deepEqual(moveWaypoint(w, 2, -1).map((p) => p.lat_deg), [1, 3, 2]);
  assert.deepEqual(moveWaypoint(w, 0, 1).map((p) => p.lat_deg), [2, 1, 3]);
  assert.equal(moveWaypoint(w, 0, -1), w);
  assert.equal(moveWaypoint(w, 2, 1), w);
  assert.deepEqual(w.map((p) => p.lat_deg), [1, 2, 3]);
});
