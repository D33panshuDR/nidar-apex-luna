// OpenStreetMap background tiles: which ones a view needs, and a store that keeps every tile it has loaded, so an area
// seen once with internet still has a map in the field without it. Follows the tile usage policy of
// operations.osmfoundation.org: only what is on screen, few requests at a time, kept for a week before asking again.

const URL_OF = (key: string) => `https://tile.openstreetmap.org/${key}.png`;
const MAX_ZOOM = 19;
const EARTH_PX_M = 156543.03392;  // metres per tile pixel at the equator, zoom 0
const MAX_LOADING = 4;
const FRESH_MS = 7 * 24 * 3600 * 1000;
const RETRY_MS = 30_000;
const IN_MEMORY = 400;
const ON_DISK = 20_000;  // about 400 MB

export interface TileView { north: number; south: number; west: number; east: number; pxPerM: number }
export interface Tile { key: string; north: number; south: number; west: number; east: number }

const lonOf = (x: number, z: number) => (x / 2 ** z) * 360 - 180;
const latOf = (y: number, z: number) => (Math.atan(Math.sinh(Math.PI * (1 - (2 * y) / 2 ** z))) * 180) / Math.PI;
const xOf = (lon: number, z: number) => ((lon + 180) / 360) * 2 ** z;
const yOf = (lat: number, z: number) => {
  const r = (lat * Math.PI) / 180;
  return ((1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2) * 2 ** z;
};

/** The tiles that cover a view, at the zoom whose pixels come closest to the screen's. */
export function tilesFor(v: TileView): Tile[] {
  const mid = (((v.north + v.south) / 2) * Math.PI) / 180;
  const z = Math.max(0, Math.min(MAX_ZOOM, Math.round(Math.log2(EARTH_PX_M * Math.cos(mid) * v.pxPerM))));
  const clamp = (i: number) => Math.max(0, Math.min(2 ** z - 1, Math.floor(i)));
  const out: Tile[] = [];
  for (let y = clamp(yOf(v.north, z)); y <= clamp(yOf(v.south, z)); y++) {
    for (let x = clamp(xOf(v.west, z)); x <= clamp(xOf(v.east, z)); x++) {
      out.push({ key: `${z}/${x}/${y}`, north: latOf(y, z), south: latOf(y + 1, z), west: lonOf(x, z), east: lonOf(x + 1, z) });
    }
  }
  return out;
}

export interface SavedTile { png: ArrayBuffer; at: number }
/** Where tiles survive a restart. */
export interface TileDisk {
  get(key: string): Promise<SavedTile | undefined>;
  put(key: string, tile: SavedTile): Promise<void>;
}

export interface TileDeps {
  disk: TileDisk;
  /** Loads a URL; rejects on any failure. */
  load: (url: string) => Promise<ArrayBuffer>;
  now: () => number;
  /** Makes an image address of a tile, and frees it again. */
  open: (png: ArrayBuffer) => string;
  close: (href: string) => void;
  /** A tile arrived or the state of the connection changed: draw again. */
  changed: () => void;
  warn: (msg: string) => void;
}

export class TileStore {
  /** The last download failed: only saved tiles are shown. */
  offline = false;
  private ready = new Map<string, string>();  // key -> image address, oldest use first
  private loading = new Set<string>();
  private retryAt = new Map<string, number>();

  private readonly deps: TileDeps;

  constructor(deps: TileDeps) {
    this.deps = deps;
  }

  /** The image address of a tile, or null while it is missing (it is then fetched, if few others are). */
  get(key: string): string | null {
    const href = this.ready.get(key);
    if (href !== undefined) {
      this.ready.delete(key);
      this.ready.set(key, href);
      return href;
    }
    if (!this.loading.has(key) && this.loading.size < MAX_LOADING && (this.retryAt.get(key) ?? 0) <= this.deps.now()) void this.fetch(key);
    return null;
  }

  private async fetch(key: string): Promise<void> {
    this.loading.add(key);
    try {
      const saved = await this.deps.disk.get(key).catch((e: unknown) => void this.deps.warn(`saved map tiles cannot be read: ${String(e)}`));
      if (saved) this.show(key, saved.png);
      if (saved && this.deps.now() - saved.at < FRESH_MS) return;
      try {
        const png = await this.deps.load(URL_OF(key));
        this.offline = false;
        this.retryAt.delete(key);
        this.show(key, png);
        await this.deps.disk.put(key, { png, at: this.deps.now() }).catch((e: unknown) => this.deps.warn(`map tile not saved: ${String(e)}`));
      } catch (e) {
        if (!this.offline) this.deps.warn(`map tiles cannot be downloaded: ${String(e)}`);
        this.offline = true;
        this.retryAt.set(key, this.deps.now() + RETRY_MS);
      }
    } finally {
      this.loading.delete(key);
      this.deps.changed();
    }
  }

  private show(key: string, png: ArrayBuffer): void {
    const old = this.ready.get(key);
    if (old !== undefined) this.deps.close(old);
    this.ready.delete(key);
    this.ready.set(key, this.deps.open(png));
    while (this.ready.size > IN_MEMORY) {
      const [k, href] = this.ready.entries().next().value!;
      this.ready.delete(k);
      this.deps.close(href);
    }
  }
}

/** Tiles in the webview's IndexedDB; the oldest go when there are too many. */
export function openTileDisk(): TileDisk {
  const done = <T>(r: IDBRequest<T>) => new Promise<T>((resolve, reject) => {
    r.onsuccess = () => resolve(r.result);
    r.onerror = () => reject(r.error);
  });
  let db: Promise<IDBDatabase> | null = null;
  const store = async (mode: IDBTransactionMode) => {
    db ??= (() => {
      const r = indexedDB.open("map-tiles", 1);
      r.onupgradeneeded = () => r.result.createObjectStore("tiles").createIndex("at", "at");
      return done(r);
    })();
    return (await db).transaction("tiles", mode).objectStore("tiles");
  };
  return {
    get: async (key) => done((await store("readonly")).get(key) as IDBRequest<SavedTile | undefined>),
    put: async (key, tile) => {
      const s = await store("readwrite");
      await done(s.put(tile, key));
      if ((await done(s.count())) <= ON_DISK) return;
      const oldest = await done(s.index("at").openKeyCursor());
      if (oldest) await done(s.delete(oldest.primaryKey));
    },
  };
}
