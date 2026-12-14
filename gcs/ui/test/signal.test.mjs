import assert from "node:assert/strict";
import { test } from "node:test";
import { grade, mergeSamples, signalCells } from "../src/signal.ts";

const at = (x, y, over = {}) => ({ seq: 1, vehicle: "S1", lat_deg: y, lon_deg: x, rssi_dbm: -50, loss_pct: 0, rtt_ms: 10, link: true, ...over });
const project = (lat, lon) => [lon, lat];

test("grades follow the limits in both directions", () => {
  assert.deepEqual([-60, -65, -70, -80].map((v) => grade(v, "rssi")), ["good", "good", "weak", "bad"]);
  assert.deepEqual([0, 5, 30].map((v) => grade(v, "loss")), ["good", "weak", "bad"]);
});

test("samples in one cell are averaged, and a lost link is kept", () => {
  const cells = signalCells([at(1, 1, { rssi_dbm: -60 }), at(2, 2, { rssi_dbm: -80 }), at(21, 1), at(22, 1, { link: false, rssi_dbm: null })], "rssi", project, 10);
  assert.deepEqual(cells.map((c) => [c.x, c.y, c.grade]), [[0, 0, "weak"], [20, 0, "lost"]]);
  assert.match(cells[0].title, /-70 dBm \(2 samples\)/);
  assert.match(cells[1].title, /link lost here 1×/);
});

test("samples without the value are left out", () => {
  assert.equal(signalCells([at(1, 1, { rssi_dbm: null })], "rssi", project, 10).length, 0);
  assert.equal(signalCells([at(1, 1, { rtt_ms: -1 })], "rtt", project, 10).length, 0);
});

test("merging drops what the core forgot", () => {
  const held = [at(0, 0, { seq: 1 }), at(0, 0, { seq: 2 })];
  assert.deepEqual(mergeSamples(held, [at(0, 0, { seq: 3 })], 2).map((s) => s.seq), [2, 3]);
  assert.deepEqual(mergeSamples(held, [at(0, 0, { seq: 2 }), at(0, 0, { seq: 3 })], 1).map((s) => s.seq), [1, 2, 3]);
  assert.deepEqual(mergeSamples(held, [], 0), []);
});
