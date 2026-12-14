import assert from "node:assert/strict";
import { test } from "node:test";
import { formatValue, ParamEdits } from "../src/param-edit.ts";

function drone() {
  const e = new ParamEdits();
  e.load([{ name: "RTL_ALT", value: 1500 }, { name: "ATC_RAT_RLL_P", value: Math.fround(0.135) }, { name: "FENCE_ENABLE", value: 0 }]);
  return e;
}

test("32-bit values are shown without conversion noise", () => {
  assert.equal(formatValue(Math.fround(0.135)), "0.135");
  assert.equal(formatValue(1046014), "1046014");
});

test("typing the drone's own value or nothing is not a change", () => {
  const e = drone();
  assert.ok(e.stage("RTL_ALT", "2000"));
  assert.deepEqual(e.changes, [{ name: "RTL_ALT", value: 2000 }]);
  assert.ok(e.stage("RTL_ALT", "1500"));
  assert.ok(e.stage("ATC_RAT_RLL_P", "0.135"));
  assert.ok(e.stage("FENCE_ENABLE", " "));
  assert.deepEqual(e.changes, []);
  assert.equal(e.stage("RTL_ALT", "15m"), false);
});

test("a comparison stages only what may be copied to this drone", () => {
  const e = drone();
  const r = e.stageDiffs([
    { name: "RTL_ALT", current: 1500, wanted: 2000, unit_specific: false },
    { name: "COMPASS_OFS_X", current: 4, wanted: 9, unit_specific: true },
    { name: "NOPE", current: null, wanted: 1, unit_specific: false },
  ]);
  assert.deepEqual(r, { staged: 1, skipped: 2 });
  assert.deepEqual(e.changes, [{ name: "RTL_ALT", value: 2000 }]);
  assert.deepEqual(e.rows("", true).map((x) => x.name), ["COMPASS_OFS_X", "NOPE", "RTL_ALT"]);
});

test("a verified write leaves the list of changes; a different value does not", () => {
  const e = drone();
  e.stage("RTL_ALT", "2000");
  e.written("RTL_ALT", 1800);
  assert.equal(e.changes.length, 1);
  e.written("RTL_ALT", 2000);
  assert.equal(e.changes.length, 0);
  assert.equal(e.rows("rtl", false)[0].current, 2000);
});

test("search matches every word", () => {
  assert.deepEqual(drone().rows("rat p", false).map((r) => r.name), ["ATC_RAT_RLL_P"]);
});
