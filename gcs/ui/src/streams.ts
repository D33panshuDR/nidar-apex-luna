// Streams tab: one tile per drone with its live video and link stats.
//
// Receivers run only while this tab is visible (the Rust side binds the UDP port and starts a decoder per
// stream). The grid sizes itself to the number of drones, and the decoded picture shrinks with the tiles so that
// many streams cost the GCS about what a few large ones do. Clicking a tile shows that drone alone.
// Frames are drawn on a canvas from a Blob, so the strict CSP (no data:/blob: image URLs) stays unchanged.
import { Channel } from "@tauri-apps/api/core";
import { api, type StreamStats, type VehicleInfo } from "./api";

type RoleFilter = "all" | "scout" | "delivery";

/** Decoder settings per grid size: fewer pixels and frames when the tiles are small. */
export function outputFor(tiles: number, focused: boolean): { maxHeight: number; fps: number } {
  if (focused || tiles <= 1) return { maxHeight: 720, fps: 15 };
  if (tiles <= 4) return { maxHeight: 360, fps: 10 };
  if (tiles <= 9) return { maxHeight: 240, fps: 8 };
  return { maxHeight: 180, fps: 5 };
}

/** Columns for `n` tiles: as square as possible, wider than tall. */
export function columnsFor(n: number): number {
  return Math.max(1, Math.ceil(Math.sqrt(n)));
}

interface Tile {
  info: VehicleInfo;
  el: HTMLElement;
  canvas: HTMLCanvasElement;
  overlay: HTMLElement;
  badge: HTMLElement;
  stats: HTMLElement;
  open: boolean;
  opening: Promise<void> | null;
  port: number | null;
  pending: ArrayBuffer | null;   // newest frame waiting while the previous one decodes
  drawing: boolean;
  openError: string | null;
}

function el<K extends keyof HTMLElementTagNameMap>(tag: K, cls = "", text = ""): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text) e.textContent = text;
  return e;
}

export class StreamsView {
  private tiles = new Map<string, Tile>();
  private fleet: VehicleInfo[] = [];
  private visible = false;
  private focused: string | null = null;
  private filter: RoleFilter = "all";
  private statsTimer: number | null = null;
  private readonly grid: HTMLElement;
  private readonly summary: HTMLElement;

  constructor(root: HTMLElement, private readonly report: (msg: string) => void) {
    this.grid = root.querySelector("#streams-grid") as HTMLElement;
    this.summary = root.querySelector("#streams-summary") as HTMLElement;
    const sel = root.querySelector("#streams-filter") as HTMLSelectElement;
    sel.addEventListener("change", () => {
      this.filter = sel.value as RoleFilter;
      this.focused = null;
      this.layout();
    });
  }

  /** The fleet changed (sent by the core at 1 Hz): add and remove tiles, keep existing ones running. */
  setFleet(fleet: VehicleInfo[]): void {
    const key = (f: VehicleInfo[]) => f.map((v) => `${v.callsign}:${v.sysid}:${v.role}`).join(",");
    if (key(fleet) === key(this.fleet)) return;
    this.fleet = fleet;
    const names = new Set(fleet.map((v) => v.callsign));
    for (const [name, t] of this.tiles) {
      const now = fleet.find((v) => v.callsign === name);
      if (!names.has(name) || now?.sysid !== t.info.sysid) {
        void this.close(t);
        t.el.remove();
        this.tiles.delete(name);
      }
    }
    for (const v of fleet) {
      const t = this.tiles.get(v.callsign);
      if (t) t.info = v;
      else this.tiles.set(v.callsign, this.makeTile(v));
    }
    if (this.focused && !names.has(this.focused)) this.focused = null;
    this.layout();
  }

  show(): void {
    this.visible = true;
    this.layout();
    void this.refreshStats();
    this.statsTimer = window.setInterval(() => void this.refreshStats(), 1000);
  }

  hide(): void {
    this.visible = false;
    if (this.statsTimer !== null) window.clearInterval(this.statsTimer);
    this.statsTimer = null;
    for (const t of this.tiles.values()) void this.close(t);
  }

  private shown(): Tile[] {
    const all = this.fleet.map((v) => this.tiles.get(v.callsign)).filter((t): t is Tile => !!t)
      .filter((t) => this.filter === "all" || t.info.role === this.filter);
    return this.focused ? all.filter((t) => t.info.callsign === this.focused) : all;
  }

  /** Place the visible tiles in the grid and (re)open exactly their receivers at the right size. */
  private layout(): void {
    const shown = this.shown();
    const cols = columnsFor(shown.length);
    this.grid.style.gridTemplateColumns = `repeat(${cols}, minmax(0, 1fr))`;
    this.grid.style.gridTemplateRows = `repeat(${Math.max(1, Math.ceil(shown.length / cols))}, minmax(0, 1fr))`;
    this.grid.replaceChildren(...shown.map((t) => t.el));
    if (shown.length === 0) {
      this.grid.append(el("div", "streams-empty muted",
        this.fleet.length ? "No drones match the filter." : "No drones in the fleet yet. Add drones on the Operations tab."));
    }
    for (const t of this.tiles.values()) t.el.classList.toggle("focused", t.info.callsign === this.focused);
    if (!this.visible) return;
    const out = outputFor(shown.length, this.focused !== null);
    const keep = new Set(shown.map((t) => t.info.callsign));
    for (const t of this.tiles.values()) {
      if (keep.has(t.info.callsign)) void this.open(t, out.maxHeight, out.fps);
      else void this.close(t);
    }
  }

  private makeTile(v: VehicleInfo): Tile {
    const tileEl = el("div", "stream-tile");
    const head = el("div", "stream-head");
    const name = el("span", "stream-name", v.callsign);
    const role = el("span", "muted small", v.role);
    const badge = el("span", "stream-badge waiting", "waiting");
    head.append(name, role, el("span", "spacer"), badge);
    const view = el("div", "stream-view");
    const canvas = el("canvas");
    const overlay = el("div", "stream-overlay", "no signal");
    view.append(canvas, overlay);
    const stats = el("div", "stream-stats muted small", "");
    tileEl.append(head, view, stats);
    tileEl.title = "Click to show this drone alone; click again to go back to the grid";
    const t: Tile = { info: v, el: tileEl, canvas, overlay, badge, stats, open: false, opening: null, port: null,
      pending: null, drawing: false, openError: null };
    tileEl.addEventListener("click", () => {
      this.focused = this.focused === v.callsign ? null : v.callsign;
      this.layout();
    });
    return t;
  }

  private async open(t: Tile, maxHeight: number, fps: number): Promise<void> {
    if (t.opening) await t.opening;
    const want = `${maxHeight}@${fps}`;
    if (t.open && t.el.dataset.out === want) return;
    t.el.dataset.out = want;
    const ch = new Channel<ArrayBuffer>();
    ch.onmessage = (buf) => this.onFrame(t, buf);
    t.opening = api.streamOpen(t.info.callsign, t.info.sysid, maxHeight, fps, ch).then((port) => {
      t.open = true;
      t.port = port;
      t.openError = null;
    }).catch((e: unknown) => {
      t.open = false;
      t.openError = String(e);
      this.report(`${t.info.callsign} video: ${String(e)}`);
    }).finally(() => { t.opening = null; this.paintStats(t, null); });
    await t.opening;
  }

  private async close(t: Tile): Promise<void> {
    if (t.opening) await t.opening;
    if (!t.open) return;
    t.open = false;
    delete t.el.dataset.out;
    await api.streamClose(t.info.callsign).catch((e: unknown) => this.report(`${t.info.callsign} video: ${String(e)}`));
  }

  private onFrame(t: Tile, buf: ArrayBuffer): void {
    if (!t.open) return;
    if (t.drawing) {
      t.pending = buf; // drop older undrawn frames: show the newest picture, never a backlog
      return;
    }
    t.drawing = true;
    void createImageBitmap(new Blob([buf], { type: "image/jpeg" })).then((img) => {
      if (t.canvas.width !== img.width || t.canvas.height !== img.height) {
        t.canvas.width = img.width;
        t.canvas.height = img.height;
      }
      t.canvas.getContext("2d")?.drawImage(img, 0, 0);
      img.close();
      t.overlay.classList.add("hidden");
    }).catch(() => { /* a damaged frame: skip it */ }).finally(() => {
      t.drawing = false;
      const next = t.pending;
      t.pending = null;
      if (next) this.onFrame(t, next);
    });
  }

  private async refreshStats(): Promise<void> {
    if (!this.visible) return;
    let all: StreamStats[] = [];
    try {
      all = await api.streamStats();
    } catch (e) {
      this.report(`video stats: ${String(e)}`);
    }
    let kbps = 0;
    let live = 0;
    for (const t of this.tiles.values()) {
      const s = all.find((x) => x.callsign === t.info.callsign) ?? null;
      this.paintStats(t, s);
      if (s) kbps += s.rx_kbps;
      if (s?.state === "live") live += 1;
    }
    const shown = this.shown().length;
    this.summary.textContent = `${live} of ${shown} live · ${Math.round(kbps)} kbit/s received`;
  }

  private paintStats(t: Tile, s: StreamStats | null): void {
    const state = t.openError ? "error" : s?.state ?? (t.open ? "waiting" : "closed");
    t.badge.textContent = state;
    t.badge.className = `stream-badge ${state}`;
    const port = t.port ?? s?.port;
    if (t.openError) {
      t.stats.textContent = t.openError;
    } else if (s) {
      const parts = [`udp ${s.port}`, `${s.rx_kbps.toFixed(0)} kbit/s`, `${s.fps.toFixed(1)} fps`];
      if (s.source) parts.push(`from ${s.source}`);
      if (s.last_packet_age_s !== null && s.state !== "live") parts.push(`last packet ${s.last_packet_age_s.toFixed(1)} s ago`);
      if (s.error && s.state !== "live") parts.push(s.error);
      t.stats.textContent = parts.join(" · ");
    } else {
      t.stats.textContent = port ? `udp ${port}` : "";
    }
    if (state !== "live") {
      t.overlay.classList.remove("hidden");
      t.overlay.textContent = state === "stalled" ? "signal lost" : state === "error" ? "receiver error"
        : `no signal${port ? ` on udp ${port}` : ""}`;
    }
  }
}
