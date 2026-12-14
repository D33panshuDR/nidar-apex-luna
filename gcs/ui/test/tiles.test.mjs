import assert from "node:assert/strict";
import { test } from "node:test";
import { tilesFor, TileStore } from "../src/tiles.ts";

// 400 x 400 m around a point, 2 px per metre.
const view = (lat, lon, pxPerM = 2) => ({ north: lat + 0.0018, south: lat - 0.0018, west: lon - 0.002, east: lon + 0.002, pxPerM });

test("the tile of a known place is the one OpenStreetMap uses", () => {
  // The example in the OSM wiki's "Slippy map tilenames": zoom 18 in Tokyo.
  const tiles = tilesFor({ north: 35.6590699, south: 35.6590699, west: 139.7006793, east: 139.7006793, pxPerM: 2 });
  assert.deepEqual(tiles.map((t) => t.key), ["18/232798/103246"]);
});

test("tiles cover the view without gaps, at about screen resolution", () => {
  const v = view(23.2918, 77.2735);
  const tiles = tilesFor(v);
  assert.ok(tiles.length < 30);
  assert.ok(Math.max(...tiles.map((t) => t.north)) >= v.north && Math.min(...tiles.map((t) => t.south)) <= v.south);
  assert.ok(Math.min(...tiles.map((t) => t.west)) <= v.west && Math.max(...tiles.map((t) => t.east)) >= v.east);
  const px = (tiles[0].north - tiles[0].south) * 111195 * v.pxPerM;
  assert.ok(px > 180 && px < 365, `${px} px`);
});

test("zoom stops at the deepest level there is", () => {
  assert.ok(tilesFor(view(23.2918, 77.2735, 50))[0].key.startsWith("19/"));
});

function rig({ saved = new Map(), online = true } = {}) {
  const r = { now: 1e12, online, urls: [], closed: [], saved };
  r.store = new TileStore({
    disk: { get: async (k) => r.saved.get(k), put: async (k, t) => void r.saved.set(k, t) },
    load: async (url) => {
      r.urls.push(url);
      if (!r.online) throw new Error("no network");
      return new ArrayBuffer(1);
    },
    now: () => r.now, open: () => `blob:${r.urls.length}`, close: (h) => r.closed.push(h), changed: () => {}, warn: () => {},
  });
  r.settle = () => new Promise((done) => setTimeout(done, 5));
  return r;
}

test("a tile is downloaded once, shown, and saved", async () => {
  const r = rig();
  assert.equal(r.store.get("18/1/2"), null);
  assert.equal(r.store.get("18/1/2"), null);
  await r.settle();
  assert.equal(r.store.get("18/1/2"), "blob:1");
  assert.deepEqual(r.urls, ["https://tile.openstreetmap.org/18/1/2.png"]);
  assert.ok(r.saved.has("18/1/2"));
});

test("without internet a saved tile is still shown, however old", async () => {
  const r = rig({ saved: new Map([["18/1/2", { png: new ArrayBuffer(1), at: 0 }]]), online: false });
  r.store.get("18/1/2");
  await r.settle();
  assert.notEqual(r.store.get("18/1/2"), null);
  assert.equal(r.store.offline, true);
});

test("a fresh saved tile is not asked for again", async () => {
  const r = rig({ saved: new Map([["18/1/2", { png: new ArrayBuffer(1), at: 1e12 - 1000 }]]) });
  r.store.get("18/1/2");
  await r.settle();
  assert.notEqual(r.store.get("18/1/2"), null);
  assert.deepEqual(r.urls, []);
});

test("a failed download waits before the next try, and few run at once", async () => {
  const r = rig({ online: false });
  for (let i = 0; i < 20; i++) r.store.get(`18/${i}/0`);
  await r.settle();
  assert.equal(r.urls.length, 4);
  r.store.get("18/0/0");
  await r.settle();
  assert.equal(r.urls.length, 4);
  r.online = true;
  r.now += 60_000;
  r.store.get("18/0/0");
  await r.settle();
  assert.equal(r.urls.length, 5);
  assert.equal(r.store.offline, false);
});
