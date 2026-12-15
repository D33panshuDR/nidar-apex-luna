// Route planning: the waypoints the operator puts on the map for one drone before rs_core flies them.
// rs_core checks everything again (count, fields, geofence, armed in GUIDED) when the route starts; the checks
// here only let the operator fix a mistake before the confirmation dialog.
import type { RouteWaypoint } from "./api";

export const MAX_WAYPOINTS = 500;  // rs_core's RouteRunner limit
const MIN_ALT_M = 2;
const MAX_HOLD_S = 600;
const R = 6378137;

/** Reads one waypoint per line: `lat, lon[, alt_m[, hold_s]]`, also separated by spaces or semicolons.
 *  A missing altitude is `altM`, a missing hold 0. Throws an Error naming the first line it cannot read. */
export function parseWaypoints(text: string, altM: number): RouteWaypoint[] {
  const out: RouteWaypoint[] = [];
  for (const [i, line] of text.split("\n").entries()) {
    if (!line.trim()) continue;
    const nums = line.match(/-?\d+(\.\d+)?/g)?.map(Number) ?? [];
    if (nums.length < 2 || nums.length > 4 || Math.abs(nums[0]) > 90 || Math.abs(nums[1]) > 180) {
      throw new Error(`line ${i + 1}: expected "lat, lon[, alt[, hold]]", got "${line.trim().slice(0, 40)}"`);
    }
    out.push({ lat_deg: nums[0], lon_deg: nums[1], alt_rel_m: nums[2] ?? altM, hold_s: nums[3] ?? 0 });
  }
  return out;
}

/** The text `parseWaypoints` reads back. */
export const waypointsText = (w: RouteWaypoint[]): string =>
  w.map((p) => `${p.lat_deg.toFixed(7)}, ${p.lon_deg.toFixed(7)}, ${p.alt_rel_m}, ${p.hold_s}`).join("\n");

/** What would make rs_core refuse the route (waypoints counted from 1). Empty when it looks fine. */
export function routeProblems(w: RouteWaypoint[]): string[] {
  const out: string[] = [];
  if (w.length === 0) out.push("add at least one waypoint");
  if (w.length > MAX_WAYPOINTS) out.push(`at most ${MAX_WAYPOINTS} waypoints`);
  w.forEach((p, i) => {
    if (!Number.isFinite(p.lat_deg) || !Number.isFinite(p.lon_deg) || Math.abs(p.lat_deg) > 90 || Math.abs(p.lon_deg) > 180
      || (p.lat_deg === 0 && p.lon_deg === 0)) out.push(`waypoint ${i + 1}: no valid position`);
    if (!(p.alt_rel_m >= MIN_ALT_M)) out.push(`waypoint ${i + 1}: altitude below ${MIN_ALT_M} m`);
    if (!(p.hold_s >= 0 && p.hold_s <= MAX_HOLD_S)) out.push(`waypoint ${i + 1}: hold must be 0 to ${MAX_HOLD_S} s`);
  });
  return out;
}

/** Horizontal length in metres along the waypoints, starting at `start` (the drone) when given. */
export function routeLengthM(w: RouteWaypoint[], start?: { lat: number; lon: number }): number {
  const pts = [...(start ? [[start.lat, start.lon]] : []), ...w.map((p) => [p.lat_deg, p.lon_deg])];
  const rad = Math.PI / 180;
  let sum = 0;
  for (let i = 1; i < pts.length; i++) {
    const [a, b] = [pts[i - 1], pts[i]];
    sum += Math.hypot((b[0] - a[0]) * rad, (b[1] - a[1]) * rad * Math.cos(a[0] * rad)) * R;
  }
  return sum;
}

/** Moves waypoint `i` one place earlier (`by` = -1) or later (+1); returns a new list. */
export function moveWaypoint(w: RouteWaypoint[], i: number, by: -1 | 1): RouteWaypoint[] {
  const j = i + by;
  if (i < 0 || i >= w.length || j < 0 || j >= w.length) return w;
  const out = [...w];
  [out[i], out[j]] = [out[j], out[i]];
  return out;
}
