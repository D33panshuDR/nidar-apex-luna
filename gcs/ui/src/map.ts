// Local map: flat-earth ENU around a reference point, auto-fitted to the fleet until the operator zooms or drags it.
// The OpenStreetMap background is optional: everything else works on a field laptop with no internet.
import type { Geofence, Route, DeliveryTask, Target, Telemetry } from "./api";
import { tilesFor, type TileStore } from "./tiles";
import { signalCells, type SignalMetric, type SignalSample } from "./signal";

const R = 6378137;
const NEAR_M = 2000;  // a fence farther away than this belongs to another field
const SIGNAL_CELL_PX = 9;
const DRAG_PX = 4;  // less is a click
const MIN_RADIUS_M = 5;
const MAX_RADIUS_M = 20_000;  // beyond this the flat-earth plot is visibly off
const SVG = "http://www.w3.org/2000/svg";
// Vehicle identity colors. They avoid the status hues (green/amber/red in styles.css) so a drone's own color
// is never read as a warning. Keep in step with the tokens there.
const PALETTE = ["#7fb0ea", "#5ec6be", "#c4a2f0", "#e890b6", "#d6c278", "#a9cf86", "#ee9f72", "#b9c3cc"];
const INK = { faint: "#545c64", ringLabel: "#4a525a", accent: "#6f9fd8", task: "#a98be0" };

export interface LatLon { lat: number; lon: number }
/** A pending goto: `vehicle` is a callsign or a group label such as "group S1,D2". */
export interface MapTarget { vehicle: string; lat: number; lon: number }
/** Overlay: fused targets, drop points of active delivery tasks, and running/paused routes. */
export interface MapOverlay { targets: Target[]; tasks: DeliveryTask[]; routes: Route[] }

const TARGET_COLORS: Record<string, string> = {
  CANDIDATE: "#e5a33b", CONFIRMED: "#f0564a", TASKED: "#a98be0", DELIVERED: "#6fbf73", FAILED: "#7d858d", REJECTED: "#545c64",
};

/** Distance in metres between two nearby points. */
export function distanceM(lat0: number, lon0: number, lat1: number, lon1: number): number {
  const rad = Math.PI / 180;
  return Math.hypot((lat1 - lat0) * rad, (lon1 - lon0) * rad * Math.cos(lat0 * rad)) * R;
}

export class FleetMap {
  private ref: LatLon | null = null;
  private trails = new Map<string, Array<[number, number]>>();
  private colors = new Map<string, string>();
  private scale = 4; // px per metre
  private cx = 0;
  private cy = 0;
  showTrails = true;
  /** OpenStreetMap background, or null for none. */
  tiles: TileStore | null = null;
  /** The view the operator chose (centre and half-width in metres), or null to fit everything. */
  private view: { e: number; n: number; radius: number } | null = null;
  private radius = 30;
  private tileLayer = document.createElementNS(SVG, "g");
  private tileImages = new Map<string, SVGImageElement>();
  private redraw: () => void = () => {};
  /** Link samples to colour the map with, or null when the signal map is off. */
  signal: { samples: SignalSample[]; metric: SignalMetric } | null = null;
  /** Geofence in use. */
  fence: Geofence | null = null;
  /** Corners being edited (drawn instead of `fence`), or null. */
  fenceDraft: LatLon[] | null = null;
  /** Waypoints being planned for one drone (not sent yet), or null. */
  routeDraft: { vehicle: string; points: LatLon[] } | null = null;
  /** Smallest half-width of the fitted view in metres while editing. */
  private readonly editRadiusM = 150;

  constructor(
    private svg: SVGSVGElement,
    private onSelect: (callsign: string) => void,
    private onClickPoint: (p: LatLon) => void,
    private onSelectTarget: (id: number) => void = () => {},
    private onFenceCorner: (index: number) => void = () => {},
    /** Position under the cursor, or null when it leaves the map. */
    private onHover: (p: LatLon | null) => void = () => {},
    /** Whether the operator has moved the view away from the fitted one. */
    private onViewChanged: (manual: boolean) => void = () => {},
    /** A planned waypoint was clicked (index into `routeDraft.points`). */
    private onRouteWaypoint: (index: number) => void = () => {},
  ) {
    this.tileLayer.setAttribute("class", "tiles");
    let drag: { x: number; y: number; moved: boolean } | null = null;
    let dragged = false;  // the click that ends a drag is not a click on the map
    svg.addEventListener("pointerdown", (ev) => {
      dragged = false;
      if (ev.button === 0) drag = { x: ev.clientX, y: ev.clientY, moved: false };
    });
    svg.addEventListener("pointermove", (ev) => {
      this.onHover(this.at(ev));
      if (!drag || !this.ref) return;
      const dx = ev.clientX - drag.x, dy = ev.clientY - drag.y;
      if (!drag.moved && Math.hypot(dx, dy) < DRAG_PX) return;
      if (!drag.moved) svg.setPointerCapture(ev.pointerId);  // from here on, or a click would never reach a marker
      const { e, n } = this.centre();
      this.setView({ e: e - dx / this.scale, n: n + dy / this.scale, radius: this.radius });
      drag = { x: ev.clientX, y: ev.clientY, moved: true };
      dragged = true;
    });
    const end = () => { drag = null; };
    svg.addEventListener("pointerup", end);
    svg.addEventListener("pointercancel", end);
    svg.addEventListener("pointerleave", () => this.onHover(null));
    svg.addEventListener("wheel", (ev) => {
      ev.preventDefault();
      const r = svg.getBoundingClientRect();
      this.zoom(Math.exp(Math.max(-100, Math.min(100, ev.deltaY)) * 0.002), ev.clientX - r.left, ev.clientY - r.top);
    }, { passive: false });
    svg.addEventListener("click", (ev) => {
      if (dragged) { dragged = false; return; }
      const t = ev.target as Element;
      const corner = t.closest?.(".fence-corner");
      if (corner) {
        this.onFenceCorner(Number(corner.getAttribute("data-i")));
        return;
      }
      const wp = t.closest?.(".wp");
      if (wp && !this.fenceDraft) {
        this.onRouteWaypoint(Number(wp.getAttribute("data-i")));
        return;
      }
      const tgt = t.closest?.(".tgt");
      if (tgt && !this.fenceDraft) {
        this.onSelectTarget(Number(tgt.getAttribute("data-tid")));
        return;
      }
      const veh = t.closest?.(".veh");
      if (veh && !this.fenceDraft) {
        this.onSelect(veh.getAttribute("data-id") ?? "");
        return;
      }
      const p = this.at(ev);
      if (p) this.onClickPoint(p);
    });
  }

  private at(ev: MouseEvent): LatLon | null {
    if (!this.ref) return null;
    const r = this.svg.getBoundingClientRect();
    return this.fromEnu((ev.clientX - r.left - this.cx) / this.scale, -(ev.clientY - r.top - this.cy) / this.scale);
  }

  private centre(): { e: number; n: number } {
    return { e: ((this.svg.clientWidth || 600) / 2 - this.cx) / this.scale, n: (this.cy - (this.svg.clientHeight || 400) / 2) / this.scale };
  }

  private setView(v: { e: number; n: number; radius: number } | null): void {
    this.view = v;
    this.onViewChanged(v !== null);
    this.redraw();
  }

  /** Stop fitting: keep the current view, so points do not move while the operator clicks them. */
  holdView(): void {
    if (!this.view && this.ref) this.setView({ ...this.centre(), radius: this.radius });
  }

  /** Show everything again. */
  fit(): void { this.setView(null); }

  /** Make the view `factor` times as wide, keeping the point at (x, y) of the map (default: its middle) in place. */
  zoom(factor: number, x = (this.svg.clientWidth || 600) / 2, y = (this.svg.clientHeight || 400) / 2): void {
    if (!this.ref) return;
    const radius = Math.max(MIN_RADIUS_M, Math.min(MAX_RADIUS_M, this.radius * factor));
    const f = radius / this.radius;
    const e = (x - this.cx) / this.scale, n = (this.cy - y) / this.scale;
    const c = this.centre();
    this.setView({ e: e + (c.e - e) * f, n: n + (c.n - n) * f, radius });
  }

  color(id: string): string {
    if (!this.colors.has(id)) this.colors.set(id, PALETTE[this.colors.size % PALETTE.length]);
    return this.colors.get(id)!;
  }

  /** True when the fence in use is around here rather than at some other field. */
  fenceIsNear(): boolean {
    if (!this.fence?.polygon.length || !this.ref) return true;
    return Math.min(...this.fence.polygon.map((v) => Math.hypot(...this.toEnu(v.lat_deg, v.lon_deg)))) < NEAR_M;
  }

  private toEnu(lat: number, lon: number): [number, number] {
    const ref = this.ref!;
    const n = ((lat - ref.lat) * Math.PI / 180) * R;
    const e = ((lon - ref.lon) * Math.PI / 180) * R * Math.cos(ref.lat * Math.PI / 180);
    return [e, n];
  }

  private fromEnu(e: number, n: number): LatLon {
    const ref = this.ref!;
    return {
      lat: ref.lat + (n / R) * 180 / Math.PI,
      lon: ref.lon + (e / (R * Math.cos(ref.lat * Math.PI / 180))) * 180 / Math.PI,
    };
  }

  render(vehicles: Telemetry[], selected: string | null, target: MapTarget | null,
    overlay: MapOverlay = { targets: [], tasks: [], routes: [] }, selectedTarget: number | null = null): void {
    this.redraw = () => this.render(vehicles, selected, target, overlay, selectedTarget);
    const located = vehicles.filter((v) => v.home_set || (v.lat_deg !== 0 && v.lon_deg !== 0));
    if (!this.ref && located.length === 0 && overlay.targets.length > 0) {
      this.ref = { lat: overlay.targets[0].lat_deg, lon: overlay.targets[0].lon_deg };
    }
    if (!this.ref && located.length > 0) {
      const homes = located.map((v) => (v.home_set ? [v.home_lat_deg, v.home_lon_deg] : [v.lat_deg, v.lon_deg]));
      this.ref = {
        lat: homes.reduce((a, h) => a + h[0], 0) / homes.length,
        lon: homes.reduce((a, h) => a + h[1], 0) / homes.length,
      };
    }
    if (!this.ref && this.fenceDraft?.length) this.ref = this.fenceDraft[0];
    const w = this.svg.clientWidth || 600;
    const h = this.svg.clientHeight || 400;
    this.svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
    this.svg.replaceChildren(this.tileLayer);  // kept, so the images are not decoded again on every update
    if (!this.ref) {
      this.text(w / 2 - 90, h / 2, "waiting for vehicle positions…");
      return;
    }

    // Fit: every vehicle, home, target and route waypoint, at least +-30 m.
    let maxR = 30;
    const pts: Array<[number, number]> = [];
    for (const v of located) {
      if (v.lat_deg !== 0) pts.push(this.toEnu(v.lat_deg, v.lon_deg));
      if (v.home_set) pts.push(this.toEnu(v.home_lat_deg, v.home_lon_deg));
    }
    if (target) pts.push(this.toEnu(target.lat, target.lon));
    for (const t of overlay.targets) pts.push(this.toEnu(t.lat_deg, t.lon_deg));
    for (const r of overlay.routes) {
      if (r.state !== "ACTIVE" && r.state !== "PAUSED") continue;
      for (const w of r.waypoints) pts.push(this.toEnu(w.lat_deg, w.lon_deg));
    }
    for (const p of this.routeDraft?.points ?? []) pts.push(this.toEnu(p.lat, p.lon));
    // A fence kilometres away (wrong field) must not shrink the fleet to a dot: say where it is instead.
    const fence = (this.fenceDraft ?? this.fence?.polygon.map((v) => ({ lat: v.lat_deg, lon: v.lon_deg })) ?? [])
      .map((p) => this.toEnu(p.lat, p.lon));
    const fenceDist = fence.length ? Math.min(...fence.map(([e, n]) => Math.hypot(e, n))) : 0;
    const fenceNear = fenceDist < NEAR_M;
    if (fenceNear) pts.push(...fence);
    for (const s of this.signal?.samples ?? []) pts.push(this.toEnu(s.lat_deg, s.lon_deg));
    if (this.fenceDraft) maxR = this.editRadiusM;
    for (const [e, n] of pts) maxR = Math.max(maxR, Math.abs(e) * 1.15, Math.abs(n) * 1.15);
    if (this.view) maxR = this.view.radius;
    this.radius = maxR;
    this.scale = Math.min(w, h) / 2 / maxR;
    this.cx = w / 2 - (this.view?.e ?? 0) * this.scale;
    this.cy = h / 2 + (this.view?.n ?? 0) * this.scale;
    const X = (e: number) => this.cx + e * this.scale;
    const Y = (n: number) => this.cy - n * this.scale;

    this.renderTiles(w, h);

    // Range rings (nice steps) and axes; only the rings that can cross the view.
    const step = [1, 2, 5, 10, 20, 25, 50, 100, 200, 500, 1000, 2000].find((s) => maxR / s <= 5) ?? 5000;
    const reach = Math.hypot(w, h) / 2 / this.scale;
    const away = Math.hypot(this.view?.e ?? 0, this.view?.n ?? 0);
    for (let r = step * Math.max(1, Math.floor((away - reach) / step)); r <= away + reach; r += step) {
      this.el("circle", { class: "ring", cx: this.cx, cy: this.cy, r: r * this.scale });
      // Label each ring on the lower-right diagonal, away from the axes where vehicles cluster.
      const d = r * this.scale * Math.SQRT1_2;
      this.text(this.cx + d + 3, this.cy + d - 3, `${r} m`, INK.ringLabel);
    }
    this.el("line", { class: "axis", x1: 0, y1: this.cy, x2: w, y2: this.cy });
    this.el("line", { class: "axis", x1: this.cx, y1: 0, x2: this.cx, y2: h });
    this.text(this.cx + 4, 14, "N", INK.faint);

    // Geofence, behind everything else.
    if (fence.length && fenceNear) {
      const points = fence.map(([e, n]) => `${X(e)},${Y(n)}`).join(" ");
      this.el("polygon", { class: `fence${this.fenceDraft ? " draft" : ""}`, points });
      if (this.fenceDraft) {
        fence.forEach(([e, n], i) => {
          this.el("circle", { class: "fence-corner", "data-i": i, cx: X(e), cy: Y(n), r: 6 });
          this.text(X(e) + 9, Y(n) + 4, String(i + 1), INK.accent);
        });
      }
    } else if (fence.length) {
      this.el("text", { class: "fence-far", x: 12, y: h - 12 }).textContent =
        `the geofence is ${(fenceDist / 1000).toFixed(0)} km away: set it for this field`;
    }

    if (this.signal) {
      const project = (lat: number, lon: number): [number, number] => {
        const [e, n] = this.toEnu(lat, lon);
        return [X(e), Y(n)];
      };
      for (const c of signalCells(this.signal.samples, this.signal.metric, project, SIGNAL_CELL_PX)) {
        const r = this.el("rect", { class: `signal ${c.grade}`, x: c.x, y: c.y, width: SIGNAL_CELL_PX - 1, height: SIGNAL_CELL_PX - 1 });
        const title = document.createElementNS(SVG, "title");
        title.textContent = c.title;
        r.appendChild(title);
      }
    }

    // Routes (behind everything else): flown legs solid, the rest dashed, next waypoint ringed.
    for (const r of overlay.routes) {
      if (r.state !== "ACTIVE" && r.state !== "PAUSED") continue;
      const col = this.color(r.vehicle);
      const pts = r.waypoints.map((w) => { const [e, n] = this.toEnu(w.lat_deg, w.lon_deg); return [X(e), Y(n)] as const; });
      const path = (a: ReadonlyArray<readonly [number, number]>) => a.map(([x, y], i) => `${i ? "L" : "M"}${x},${y}`).join(" ");
      const done = pts.slice(0, r.current + 1);
      const todo = pts.slice(Math.max(0, r.current));
      if (done.length > 1) this.el("path", { class: "route done", d: path(done), stroke: col });
      if (todo.length > 1) this.el("path", { class: "route todo", d: path(todo), stroke: col });
      const next = pts[r.current];
      if (next) {
        this.el("circle", { class: "route-next", cx: next[0], cy: next[1], r: 6, stroke: col });
        this.text(next[0] + 8, next[1] + 4, `${r.vehicle} wp ${r.current + 1}/${pts.length}${r.state === "PAUSED" ? " paused" : ""}`, col);
      }
    }

    // Targets (behind the vehicles) and active delivery tasks (drone -> drop point).
    for (const t of overlay.targets) {
      const [e, n] = this.toEnu(t.lat_deg, t.lon_deg);
      const col = TARGET_COLORS[t.status] ?? "#e5a33b";
      const g = this.el("g", { class: `tgt${t.id === selectedTarget ? " sel" : ""}`, "data-tid": t.id });
      const ring = document.createElementNS(SVG, "circle");
      ring.setAttribute("cx", String(X(e)));
      ring.setAttribute("cy", String(Y(n)));
      ring.setAttribute("r", String(Math.max(5, t.sigma_m * this.scale)));
      ring.setAttribute("stroke", col);
      g.appendChild(ring);
      const dot = document.createElementNS(SVG, "circle");
      dot.setAttribute("cx", String(X(e)));
      dot.setAttribute("cy", String(Y(n)));
      dot.setAttribute("r", "3");
      dot.setAttribute("fill", col);
      g.appendChild(dot);
      this.text(X(e) + 8, Y(n) + 12, `T${t.id} ${t.status.toLowerCase()}`, col);
    }
    const byId = new Map(located.map((v) => [v.callsign, v]));
    for (const k of overlay.tasks) {
      if (k.is_final) continue;
      const [e, n] = this.toEnu(k.lat_deg, k.lon_deg);
      this.el("path", { class: "drop", d: `M${X(e) - 5},${Y(n) - 5} L${X(e) + 5},${Y(n) + 5} M${X(e) + 5},${Y(n) - 5} L${X(e) - 5},${Y(n) + 5}` });
      const v = byId.get(k.vehicle);
      if (v && v.lat_deg !== 0) {
        const [ve, vn] = this.toEnu(v.lat_deg, v.lon_deg);
        this.el("line", { class: "task-line", x1: X(ve), y1: Y(vn), x2: X(e), y2: Y(n) });
      }
      this.text(X(e) + 8, Y(n) - 6, `task ${k.task_id} ${k.vehicle} ${k.phase.toLowerCase()}`, INK.task);
    }

    for (const v of located) {
      const col = this.color(v.callsign);
      if (v.home_set) {
        const [e, n] = this.toEnu(v.home_lat_deg, v.home_lon_deg);
        this.el("rect", { class: "home", x: X(e) - 4, y: Y(n) - 4, width: 8, height: 8, stroke: col });
      }
      if (v.lat_deg === 0 && v.lon_deg === 0) continue;
      const [e, n] = this.toEnu(v.lat_deg, v.lon_deg);
      const trail = this.trails.get(v.callsign) ?? [];
      const last = trail[trail.length - 1];
      if (!last || Math.hypot(last[0] - e, last[1] - n) > 0.3) trail.push([e, n]);
      if (trail.length > 400) trail.shift();
      this.trails.set(v.callsign, trail);
      if (this.showTrails && trail.length > 1) {
        this.el("polyline", { class: "trail", stroke: col, points: trail.map(([a, b]) => `${X(a)},${Y(b)}`).join(" ") });
      }
      const g = this.el("g", {
        class: `veh${v.callsign === selected ? " sel" : ""}`,
        "data-id": v.callsign,
        transform: `translate(${X(e)},${Y(n)}) rotate(${v.heading_deg})`,
      });
      const fill = !v.connected ? INK.faint : v.armed ? col : "none";
      const tri = document.createElementNS(SVG, "polygon");
      tri.setAttribute("points", "0,-11 7,8 0,4 -7,8");
      tri.setAttribute("fill", fill);
      tri.setAttribute("stroke", col);
      tri.setAttribute("stroke-width", "1.5");
      g.appendChild(tri);
      const hit = document.createElementNS(SVG, "circle");
      hit.setAttribute("r", "14");
      hit.setAttribute("fill", "transparent");
      g.appendChild(hit);
      this.text(X(e) + 11, Y(n) - 6, `${v.callsign} ${v.alt_rel_m.toFixed(1)}m`, col);
    }

    // Planned route on top, so its points can be clicked: dashed from the drone, numbered in flying order.
    if (this.routeDraft) {
      const col = this.color(this.routeDraft.vehicle);
      const v = byId.get(this.routeDraft.vehicle);
      const from = v && v.lat_deg !== 0 ? [{ lat: v.lat_deg, lon: v.lon_deg }] : [];
      const pts = [...from, ...this.routeDraft.points].map((p) => { const [e, n] = this.toEnu(p.lat, p.lon); return [X(e), Y(n)]; });
      if (pts.length > 1) this.el("polyline", { class: "plan", stroke: col, points: pts.map(([x, y]) => `${x},${y}`).join(" ") });
      pts.slice(from.length).forEach(([x, y], i) => {
        const g = this.el("g", { class: "wp", "data-i": i, transform: `translate(${x},${y})` });
        const c = document.createElementNS(SVG, "circle");
        c.setAttribute("r", "8");
        c.setAttribute("stroke", col);
        g.appendChild(c);
        const t = document.createElementNS(SVG, "text");
        t.setAttribute("y", "3.5");
        t.textContent = String(i + 1);
        g.appendChild(t);
      });
    }

    if (target) {
      const [e, n] = this.toEnu(target.lat, target.lon);
      this.el("circle", { class: "target", cx: X(e), cy: Y(n), r: 9 });
      this.text(X(e) + 12, Y(n) + 14, `goto ${target.vehicle}`, INK.accent);
    }
  }

  private renderTiles(w: number, h: number): void {
    const keep = new Set<string>();
    this.svg.classList.toggle("on-tiles", this.tiles !== null);
    if (this.tiles) {
      const nw = this.fromEnu(-this.cx / this.scale, this.cy / this.scale);
      const se = this.fromEnu((w - this.cx) / this.scale, (this.cy - h) / this.scale);
      for (const t of tilesFor({ north: nw.lat, west: nw.lon, south: se.lat, east: se.lon, pxPerM: this.scale })) {
        const href = this.tiles.get(t.key);
        if (href === null) continue;
        keep.add(t.key);
        let img = this.tileImages.get(t.key);
        if (!img) {
          img = document.createElementNS(SVG, "image");
          img.setAttribute("preserveAspectRatio", "none");
          this.tileImages.set(t.key, img);
          this.tileLayer.appendChild(img);
        }
        const [e0, n0] = this.toEnu(t.north, t.west);
        const [e1, n1] = this.toEnu(t.south, t.east);
        if (img.getAttribute("href") !== href) img.setAttribute("href", href);
        const place = { x: this.cx + e0 * this.scale, y: this.cy - n0 * this.scale, width: (e1 - e0) * this.scale + 0.5, height: (n0 - n1) * this.scale + 0.5 };
        for (const [k, v] of Object.entries(place)) if (img.getAttribute(k) !== v.toFixed(1)) img.setAttribute(k, v.toFixed(1));
      }
    }
    for (const [key, img] of this.tileImages) {
      if (keep.has(key)) continue;
      img.remove();
      this.tileImages.delete(key);
    }
  }

  private el(tag: string, attrs: Record<string, string | number>): SVGElement {
    const e = document.createElementNS(SVG, tag);
    for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, String(v));
    this.svg.appendChild(e);
    return e;
  }

  private text(x: number, y: number, s: string, fill?: string): void {
    const t = this.el("text", { x, y }) as SVGTextElement;
    if (fill) t.setAttribute("fill", fill);
    t.textContent = s;
  }
}
