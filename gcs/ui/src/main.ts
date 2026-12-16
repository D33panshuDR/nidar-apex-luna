// RescueSwarm GCS operator UI. Rules this file follows:
//  * nothing ever blocks or disables the UI globally: every action is an async request with its own toast;
//  * HOLD ALL / RECALL ALL are always one click; interventions ask for confirmation only in the competition
//    profile (the core enforces the same rule);
//  * all text from the core or the vehicles goes in via textContent, never innerHTML.
import { listen } from "@tauri-apps/api/event";
import { api, type ModuleStatus, describeError, MODULE_HEALTH, type Ack, type Board, type ConnectionInfo, type DeliveryTask,
  type MissionInfo, ROUTE_END, type Route, type RouteWaypoint, type RsEvent, type Target, type Telemetry, type TelemetryBatch,
  type VehicleCmd, type VehicleInfo } from "./api";
import { FenceEditor } from "./fence";
import { distanceM, FleetMap, type MapTarget } from "./map";
import { ConsoleView } from "./console";
import { ParamsView } from "./params";
import { moveWaypoint, parseWaypoints, routeLengthM, routeProblems, waypointsText } from "./route-plan";
import { openTileDisk, TileStore } from "./tiles";
import { LIMITS, mergeSamples, type SignalMetric, type SignalSample } from "./signal";
import { StreamsView } from "./streams";

const $ = <T extends HTMLElement = HTMLElement>(sel: string) => document.querySelector(sel) as T;
function h<K extends keyof HTMLElementTagNameMap>(tag: K, props: Partial<HTMLElementTagNameMap[K]> & { cls?: string } = {},
  ...kids: Array<Node | string>): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  const { cls, ...rest } = props;
  if (cls) e.className = cls;
  Object.assign(e, rest);
  for (const k of kids) e.append(k);
  return e;
}

// Uncaught errors are reported to the backend log (visible in the terminal that started the UI).
window.addEventListener("error", (e) => void api.log("error", `${e.message} at ${e.filename}:${e.lineno}`));
window.addEventListener("unhandledrejection", (e) => void api.log("error", `unhandled rejection: ${String(e.reason)}`));

// ------------------------------------------------------------------------------------------ state
const vehicles = new Map<string, Telemetry>();
let order: string[] = [];
let selected: string | null = null;
let target: MapTarget | null = null;
let mission: MissionInfo | null = null;
let conn: ConnectionInfo = { state: "connecting", addr: "" };
let lastTelemetry = 0;
let paused = false;
const events: RsEvent[] = [];
const MAX_EVENTS = 800;
let board: Board = { targets: [], tasks: [], reports: [], modules: [], auto_dispatch: false };
let routes: Route[] = [];
let fleetInfo: VehicleInfo[] = [];
const groupSel = new Set<string>();
let groupArmed = false;     // the next map click sets the group goto point
let selectedTarget: number | null = null;
const MAP_HINT = $("#map-hint").textContent ?? "";

const map = new FleetMap($("#map") as unknown as SVGSVGElement, (id) => select(id), (p) => {
  if (fenceEditor.draft) {
    fenceEditor.add(p);
    return;
  }
  if (groupArmed) {
    groupArmed = false;
    void groupGoto(p.lat, p.lon);
    return;
  }
  if (selected && routeDrafts.has(selected)) {
    map.holdView();
    setPlan(selected, [...plan(selected), { lat_deg: p.lat, lon_deg: p.lon, alt_rel_m: planAlt(selected), hold_s: 0 }]);
    return;
  }
  if (!selected) {
    toast("Select a vehicle first, then click the map to set its goto target.", "bad");
    return;
  }
  target = { vehicle: selected, lat: p.lat, lon: p.lon };
  fillGoto();
  renderMap();
}, (tid) => { selectedTarget = tid; renderMission(); renderMap(); }, (i) => fenceEditor.remove(i),
(p) => { $("#map-coords").textContent = p ? `${p.lat.toFixed(7)}, ${p.lon.toFixed(7)}` : ""; },
(manual) => $("#map-fit").classList.toggle("hidden", !manual),
(i) => { if (selected) setPlan(selected, plan(selected).filter((_, j) => j !== i)); });

// ------------------------------------------------------------------------------------------ modal
function ask(message: string, input?: { value: string; placeholder?: string }): Promise<string | null> {
  return new Promise((resolve) => {
    const modal = $("#modal");
    const text = $("#modal-text");
    text.replaceChildren(h("div", { textContent: message }));
    let field: HTMLInputElement | null = null;
    if (input) {
      field = h("input", { value: input.value, placeholder: input.placeholder ?? "" });
      field.style.width = "100%";
      field.style.marginTop = "10px";
      text.append(field);
    }
    modal.classList.remove("hidden");
    (field ?? $("#modal-ok")).focus();
    const done = (v: string | null) => {
      modal.classList.add("hidden");
      $("#modal-ok").onclick = null;
      $("#modal-cancel").onclick = null;
      document.removeEventListener("keydown", onKey);
      resolve(v);
    };
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") done(null);
      if (e.key === "Enter") done(field ? field.value : "ok");
    };
    document.addEventListener("keydown", onKey);
    $("#modal-ok").onclick = () => done(field ? field.value : "ok");
    $("#modal-cancel").onclick = () => done(null);
  });
}

interface FormField { key: string; label: string; value?: string; options?: string[]; help?: string; type?: string }

// A small form in the shared modal; resolves to the entered values, or null on cancel.
function askForm(title: string, fields: FormField[], body?: Node): Promise<Record<string, string> | null> {
  return new Promise((resolve) => {
    const modal = $("#modal");
    const grid = h("div", { cls: "form-grid" });
    const inputs = new Map<string, HTMLInputElement | HTMLSelectElement>();
    for (const f of fields) {
      let el: HTMLInputElement | HTMLSelectElement;
      if (f.options) {
        el = h("select");
        for (const o of f.options) el.append(h("option", { value: o, textContent: o }));
        el.value = f.value ?? f.options[0] ?? "";
      } else {
        el = h("input", { value: f.value ?? "", type: f.type ?? "text" });
      }
      inputs.set(f.key, el);
      grid.append(h("label", { textContent: f.label }), el);
      if (f.help) grid.append(h("div", { cls: "help", textContent: f.help }));
    }
    $("#modal-text").replaceChildren(h("b", { textContent: title }), ...(body ? [body] : []), ...(fields.length ? [grid] : []));
    modal.classList.remove("hidden");
    inputs.values().next().value?.focus();
    const done = (ok: boolean) => {
      modal.classList.add("hidden");
      $("#modal-ok").onclick = null;
      $("#modal-cancel").onclick = null;
      document.removeEventListener("keydown", onKey);
      resolve(ok ? Object.fromEntries([...inputs].map(([k, el]) => [k, el.value.trim()])) : null);
    };
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") done(false);
      if (e.key === "Enter" && !(e.target instanceof HTMLSelectElement || e.target instanceof HTMLTextAreaElement)) done(true);
    };
    document.addEventListener("keydown", onKey);
    $("#modal-ok").onclick = () => done(true);
    $("#modal-cancel").onclick = () => done(false);
  });
}

const needsConfirm = () => mission?.profile === "competition";

// ------------------------------------------------------------------------------------------ toasts + outcomes
interface Pending { toast: HTMLElement; label: string; expected: number; ok: number; bad: string[]; timer: number }
const pending = new Map<string, Pending>();

function toast(text: string, kind: "ok" | "bad" | "pending" | "" = "", sub = ""): HTMLElement {
  const t = h("div", { cls: `toast ${kind}` }, h("div", { textContent: text }));
  if (sub) t.append(h("div", { cls: "sub", textContent: sub }));
  $("#toasts").append(t);
  if (kind !== "pending") setTimeout(() => t.remove(), kind === "bad" ? 9000 : 4500);
  while ($("#toasts").children.length > 6) $("#toasts").firstElementChild?.remove();
  return t;
}

function settle(t: HTMLElement, kind: "ok" | "bad", text: string, sub = "") {
  t.className = `toast ${kind}`;
  t.replaceChildren(h("div", { textContent: text }));
  if (sub) t.append(h("div", { cls: "sub", textContent: sub }));
  setTimeout(() => t.remove(), kind === "bad" ? 9000 : 4500);
}

// Sends one request; tracks the vehicle outcome (OperationResult events) by correlation id.
async function send(label: string, call: () => Promise<Ack>, trackOutcome = true, outcomeS = 45): Promise<void> {
  const t = toast(`${label}…`, "pending");
  try {
    const ack = await call();
    if (!ack.accepted) {
      settle(t, "bad", `${label}: rejected`, describeError(ack.error));
      return;
    }
    const expected = Math.max(1, ack.sub_command_ids?.length ?? 1);
    if (!trackOutcome || !ack.correlation_id) {
      settle(t, "ok", `${label}: accepted`);
      return;
    }
    t.replaceChildren(h("div", { textContent: `${label}: accepted, waiting for ${expected > 1 ? `${expected} vehicles` : "vehicle"}…` }));
    const timer = window.setTimeout(() => {
      const p = pending.get(ack.correlation_id);
      if (!p) return;
      pending.delete(ack.correlation_id);
      settle(t, "bad", `${label}: no outcome after ${outcomeS} s`, `${p.ok}/${p.expected} confirmed; check the event log`);
    }, outcomeS * 1000);
    pending.set(ack.correlation_id, { toast: t, label, expected, ok: 0, bad: [], timer });
  } catch (e) {
    settle(t, "bad", `${label}: failed`, String(e));
  }
}

function onOutcome(e: RsEvent) {
  const p = pending.get(e.correlation_id);
  if (!p) return;
  let d: { ok?: boolean; error?: string } = {};
  try { d = JSON.parse(e.details_json || "{}"); } catch { /* ignore */ }
  if (d.ok) p.ok += 1; else p.bad.push(`${e.vehicle}: ${d.error ?? e.message}`);
  if (p.ok + p.bad.length < p.expected) {
    p.toast.firstElementChild!.textContent = `${p.label}: ${p.ok + p.bad.length}/${p.expected} done…`;
    return;
  }
  clearTimeout(p.timer);
  pending.delete(e.correlation_id);
  if (p.bad.length === 0) settle(p.toast, "ok", `${p.label}: done`);
  else settle(p.toast, "bad", `${p.label}: ${p.bad.length} failed`, p.bad.join(" | "));
}

async function vehicleCmd(label: string, cmd: VehicleCmd, intervention: boolean) {
  let confirmed = true;
  if (intervention && needsConfirm()) {
    confirmed = (await ask(`Confirm: ${label}?`)) !== null;
    if (!confirmed) return;
  }
  await send(label, () => api.vehicle({ ...cmd, confirmed }));
}

// ------------------------------------------------------------------------------------------ top bar
function renderTop() {
  const c = $("#conn");
  c.textContent = conn.state === "connected" ? `core ${conn.addr}` : `${conn.state} ${conn.addr}`;
  c.className = `pill ${conn.state === "connected" ? "ok" : "bad"}`;
  c.title = conn.error ? `${conn.error}\nClick to change the rs_core address` : "Click to change the rs_core address";
  $("#profile").textContent = `profile ${mission?.profile ?? "?"}`;
  $("#profile").className = `pill ${mission?.profile === "competition" ? "warn" : "muted"}`;
  const ms = mission?.state ?? "?";
  $("#mission").textContent = `mission ${ms}${mission ? ` · up ${Math.round(mission.uptime_s)} s` : ""}`;
  $("#mission").className = `pill ${ms === "IDLE" ? "muted" : "warn"}`;
}

$("#conn").addEventListener("click", async () => {
  const addr = await ask("rs_core gRPC address (host:port)", { value: conn.addr || "127.0.0.1:50051" });
  if (addr) api.setCoreAddr(addr).catch((e) => toast(String(e), "bad"));
});

document.querySelectorAll<HTMLButtonElement>("[data-mission]").forEach((b) => {
  b.addEventListener("click", async () => {
    const kind = b.dataset.mission as "abort_hold" | "abort_land" | "recall";
    if (kind === "abort_land" && (await ask("LAND ALL: every vehicle lands where it is now. Continue?")) === null) return;
    const label = { abort_hold: "HOLD ALL", abort_land: "LAND ALL", recall: "RECALL ALL" }[kind];
    await send(label, () => api.mission(kind));
  });
});

// ------------------------------------------------------------------------------------------ fleet table
const rows = new Map<string, { tr: HTMLTableRowElement; cells: HTMLTableCellElement[] }>();

function tag(text: string, kind: string): HTMLSpanElement {
  return h("span", { cls: `tag ${kind}`, textContent: text });
}
const healthKind = (s: string) => (s === "OK" ? "ok" : s === "DEGRADED" ? "warn" : "bad");
const linkKind = (s: string) => (s === "IP_HEALTHY" ? "ok" : s === "NO_LINK" ? "bad" : "warn");

function ensureRow(v: Telemetry) {
  if (rows.has(v.callsign)) return;
  const tr = h("tr");
  tr.dataset.id = v.callsign;
  const cells = Array.from({ length: 12 }, () => h("td"));
  tr.append(...cells);
  const check = h("input", { type: "checkbox", title: "Include in group commands" });
  check.addEventListener("click", (e) => e.stopPropagation());
  check.addEventListener("change", () => {
    if (check.checked) groupSel.add(v.callsign); else groupSel.delete(v.callsign);
    renderGroup();
  });
  cells[0].append(check);
  const quick = cells[11];
  const mk = (label: string, title: string, fn: () => void) => {
    const b = h("button", { cls: "btn tiny", textContent: label, title });
    b.addEventListener("click", (e) => { e.stopPropagation(); fn(); });
    quick.append(b);
  };
  mk("Hold", "Hold position (BRAKE)", () => vehicleCmd(`${v.callsign} hold`, { kind: "hold", vehicle: v.callsign }, false));
  mk("RTL", "Return to launch", () => vehicleCmd(`${v.callsign} RTL`, { kind: "rtl", vehicle: v.callsign }, false));
  mk("Land", "Land here", () => vehicleCmd(`${v.callsign} land`, { kind: "land", vehicle: v.callsign }, false));
  tr.addEventListener("click", () => select(v.callsign));
  rows.set(v.callsign, { tr, cells });
  $("#fleet tbody").append(tr);
}

function renderTable() {
  for (const [id, r] of rows) {
    if (order.includes(id)) continue;  // removed from the fleet
    r.tr.remove();
    rows.delete(id);
    groupSel.delete(id);
  }
  for (const id of order) {
    const v = vehicles.get(id)!;
    ensureRow(v);
    const { tr, cells } = rows.get(id)!;
    tr.classList.toggle("selected", id === selected);
    const set = (i: number, n: Node | string) => cells[i + 1].replaceChildren(n);
    const name = h("b", { textContent: v.callsign });
    name.style.color = map.color(v.callsign);
    set(0, name);
    const blocked = v.connected && v.uplink_state === "BLOCKED";
    const link = tag(!v.connected ? "LOST" : blocked ? "RX ONLY" : v.link_state.replace("IP_", ""), !v.connected || blocked ? "bad" : linkKind(v.link_state));
    if (blocked) link.title = "Telemetry arrives but commands do not reach the drone. Open the drone and press Diagnose link.";
    set(1, link);
    set(2, v.mode);
    set(3, v.armed ? tag("ARMED", "warn") : "–");
    set(4, `${v.alt_rel_m.toFixed(1)} m`);
    set(5, `${v.groundspeed_mps.toFixed(1)}`);
    set(6, v.battery_pct < 0 ? "?" : tag(`${v.battery_pct}%`, v.battery_pct < 25 ? "bad" : v.battery_pct < 40 ? "warn" : "ok"));
    set(7, `${v.gps_fix}/${v.sats} ${v.hdop.toFixed(1)}`);
    set(8, tag(v.health, healthKind(v.health)));
    set(9, v.safety_action === "NONE" ? "–" : tag(v.safety_action, "bad"));
  }
}

// ------------------------------------------------------------------------------------------ group commands
function renderGroup() {
  const n = groupSel.size;
  $("#group-count").textContent = groupArmed ? "click the map…" : `${n} selected`;
  for (const id of ["#group-goto", "#group-rtl", "#group-hold"]) $<HTMLButtonElement>(id).disabled = n === 0;
  for (const [id, r] of rows) (r.cells[0].firstElementChild as HTMLInputElement).checked = groupSel.has(id);
  $<HTMLInputElement>("#group-all").checked = n > 0 && n === order.length;
}
const groupList = () => order.filter((id) => groupSel.has(id)).join(",");

async function groupGoto(lat: number, lon: number) {
  renderGroup();
  const list = groupList();
  target = { vehicle: `group ${list}`, lat, lon };
  renderMap();
  const f = await askForm(`Send ${list} to ${lat.toFixed(6)}, ${lon.toFixed(6)}`, [
    { key: "alt", label: "altitude (m)", value: "0", type: "number", help: "0 = each drone flies at its own band" },
    { key: "spacing", label: "spacing (m)", value: "5", type: "number", help: "drones are spread on a circle at least this far apart" },
  ]);
  if (!f) { target = null; renderMap(); return; }
  await send(`goto group ${list}`, () => api.gotoGroup({ vehicles: list, lat, lon, alt_m: Number(f.alt), spacing_m: Number(f.spacing),
    confirmed: true }));
}

$("#group-all").addEventListener("change", (e) => {
  groupSel.clear();
  if ((e.target as HTMLInputElement).checked) for (const id of order) groupSel.add(id);
  renderGroup();
});
$("#group-goto").addEventListener("click", () => {
  groupArmed = !groupArmed;
  renderGroup();
  if (groupArmed) toast(`Click the map to send ${groupList()} there.`);
});
$("#group-rtl").addEventListener("click", () =>
  void vehicleCmd(`RTL ${groupList()}`, { kind: "rtl", vehicle: groupList() }, false));
$("#group-hold").addEventListener("click", () =>
  void vehicleCmd(`hold ${groupList()}`, { kind: "hold", vehicle: groupList() }, false));

// ------------------------------------------------------------------------------------------ fleet admin
async function addDrone(prefill: { sysid?: number; remote?: string } = {}) {
  const used = new Set(fleetInfo.map((v) => v.sysid));
  const sysid = prefill.sysid ?? [...Array(254).keys()].map((i) => i + 1).find((i) => !used.has(i)) ?? 1;
  const f = await askForm("Add a drone", [
    { key: "callsign", label: "callsign", value: "", help: "1-16 characters: letters, digits, - or _" },
    { key: "role", label: "role", options: ["delivery", "scout"] },
    { key: "sysid", label: "MAVLink sysid", value: String(sysid), type: "number", help: "SYSID_THISMAV on the flight controller" },
    { key: "port", label: "GCS UDP port", value: String(14560 + sysid), type: "number",
      help: "the drone's mavlink-router / rs_air --gcs sends to this port on the GCS" },
    { key: "remote", label: "fixed remote", value: prefill.remote ?? "", help: "optional host:port; empty = learn from the first packet" },
    { key: "band", label: "band (m)", value: "20", type: "number", help: "cruise altitude; keep bands 3 m apart" },
    { key: "kits", label: "kit servos", value: "", help: "delivery only: servo channel per slot, e.g. 9,10" },
  ]);
  if (!f) return;
  const kits = f.kits ? f.kits.split(",").map((c, i) => ({ slot: i, servo_channel: Number(c.trim()) })) : [];
  await send(`add ${f.callsign}`, () => api.addVehicle({ callsign: f.callsign, role: f.role as "scout" | "delivery",
    sysid: Number(f.sysid), udp_port: Number(f.port), udp_remote: f.remote, band_m: Number(f.band), kits }), false);
}

async function removeDrone(id: string) {
  const armed = vehicles.get(id)?.armed ?? false;
  const msg = armed
    ? `${id} is ARMED. Removing it stops GCS heartbeats, so its GCS failsafe will trigger. Remove anyway?`
    : `Remove ${id} from the fleet? Its port is released; you can add it back later.`;
  if ((await ask(msg)) === null) return;
  if (selected === id) { selected = null; $("#sel-name").textContent = "none selected"; $("#sel-body").replaceChildren("Click a row or a map marker."); }
  await send(`remove ${id}`, () => api.removeVehicle(id, armed), false);
}

async function setHome(id: string, lat: number, lon: number) {
  const v = vehicles.get(id);
  const away = v?.lat_deg ? `, ${distanceM(v.lat_deg, v.lon_deg, lat, lon).toFixed(0)} m from the drone` : "";
  if ((await ask(`Move ${id}'s home to ${lat.toFixed(7)}, ${lon.toFixed(7)}${away}? RTL and the failsafes will fly there and land.`)) === null) return;
  await send(`${id} set home`, () => api.setHome(id, lat, lon, true));
}

async function changeSysid(id: string) {
  const now = vehicles.get(id)?.sysid;
  const f = await askForm(`Change ${id}'s MAVLink ID (now ${now ?? "?"})`, [
    { key: "sysid", label: "new sysid", value: "", type: "number", help: "1-254, not used by another drone or the GCS. The drone must be disarmed; its autopilot restarts if it needs to." },
    { key: "save", label: "fleet.yaml", options: ["save", "only until rs_core restarts"], help: "rs_air on the drone reads its own fleet.yaml: change it there too" },
  ]);
  if (!f) return;
  await send(`${id} sysid ${f.sysid}`, () => api.changeSysid(id, Number(f.sysid), f.save === "save", true), true, 130);
}

$("#gcs-id-btn").addEventListener("click", async () => {
  let now: number;
  try { now = await api.gcsSysid(); } catch (e) { toast(`cannot read the GCS ID: ${String(e)}`, "bad"); return; }
  const f = await askForm(`Change this ground station's MAVLink ID (now ${now})`, [
    { key: "sysid", label: "new sysid", value: String(now === 255 ? 254 : 255), type: "number",
      help: "Written to every connected drone (they must be disarmed) and to fleet.yaml. Restart rs_core afterwards: the drones' GCS failsafe then " +
        "follows the new ID. Set gcs.sysid on every drone's companion too, and BlockSrcSysIn in mavlink-router if you use it." },
  ]);
  if (f) await send(`GCS sysid ${f.sysid}`, () => api.changeGcsSysid(Number(f.sysid), true), true, 130);
});

$("#add-btn").addEventListener("click", () => void addDrone());
$("#export-btn").addEventListener("click", async () => {
  try {
    const yaml = await api.exportFleet();
    await askForm("Current fleet (also saved as fleet.yaml in the run directory)", [], h("pre", { cls: "yaml", textContent: yaml }));
  } catch (e) { toast(`export failed: ${String(e)}`, "bad"); }
});
$("#discovered-btn").addEventListener("click", async () => {
  let list;
  try { list = await api.discovered(); } catch (e) { toast(`discovery failed: ${String(e)}`, "bad"); return; }
  const box = h("div");
  if (!list.length) box.append(h("p", { cls: "muted", textContent: "Nothing heard outside the fleet. Drones not yet added should send to the discovery port (default 14550)." }));
  for (const d of list) {
    const b = button("Add…", () => { $("#modal-cancel").click(); void addDrone({ sysid: d.sysid, remote: d.endpoint }); }, "btn tiny");
    box.append(h("div", { cls: "row" }, b, `sysid ${d.sysid} comp ${d.compid} · ${d.heard_on} · ${d.endpoint || "?"} · ` +
      `${d.messages} msgs · ${d.last_seen_age_s.toFixed(1)} s ago`));
  }
  await askForm("Systems heard but not in the fleet", [], box);
});

// ------------------------------------------------------------------------------------------ vehicle panel
const MODES = ["STABILIZE", "ALT_HOLD", "LOITER", "GUIDED", "AUTO", "BRAKE", "POSHOLD", "RTL", "LAND"];
let kvBox: HTMLElement | null = null;
const routeBox = h("div", { cls: "route-box" });
const routeLine = h("div", { cls: "small" });
let gotoInputs: { lat: HTMLInputElement; lon: HTMLInputElement; alt: HTMLInputElement } | null = null;

function select(id: string) {
  if (!vehicles.has(id)) return;
  if (selected !== id) target = null;
  selected = id;
  $("#sel-name").textContent = id;
  buildPanel(vehicles.get(id)!);
  showMapHint();
  renderTable();
  renderMap();
}

function num(value: number, step = "any", width = 78): HTMLInputElement {
  const i = h("input", { type: "number", value: String(value), step });
  i.style.width = `${width}px`;
  return i;
}

function button(label: string, fn: () => void, cls = "btn"): HTMLButtonElement {
  const b = h("button", { cls, textContent: label });
  b.addEventListener("click", fn);
  return b;
}

/** The scout's Start/Stop pair: the badge shows the drone's real state; the button that would change nothing is greyed. */
const det: { badge?: HTMLElement; start?: HTMLButtonElement; stop?: HTMLButtonElement } = {};
function paintSurvey(m: ModuleStatus | undefined) {
  if (!det.badge || !det.start || !det.stop) return;
  const on = !!m && (m.state & 1) !== 0, running = !!m && (m.state & 2) !== 0;
  const pending = !!m && m.want !== "" && !m.want_confirmed;
  const [cls, text] = pending ? ["wait", m!.want === "on" ? "STARTING…" : "STOPPING…"]
    : on && running ? ["on", "RUNNING"] : on ? ["wait", "STARTING…"] : running ? ["wait", "STOPPING…"] : ["off", m ? "OFF" : "NO DATA"];
  det.badge.className = `badge ${cls}`;
  det.badge.textContent = text;
  det.start.disabled = !m || (on && !pending);
  det.stop.disabled = !m || (!on && !running && !pending);
}

function buildPanel(v: Telemetry) {
  const id = v.callsign;
  const body = $("#sel-body");
  body.className = "";
  kvBox = h("div", { cls: "kv" });
  const reasons = h("div", { cls: "reasons" });
  reasons.id = "sel-reasons";

  const alt = num(v.band_m || 10, "0.5");
  const modeSel = h("select");
  for (const m of MODES) modeSel.append(h("option", { value: m, textContent: m }));
  modeSel.value = v.mode && MODES.includes(v.mode) ? v.mode : "GUIDED";
  const lat = num(0, "any", 120), lon = num(0, "any", 120), galt = num(v.band_m || 10, "0.5");
  gotoInputs = { lat, lon, alt: galt };
  const bypass = h("input", { type: "checkbox" });
  const ch = num(9, "1", 56), pwm = num(1900, "10", 70);
  const pname = h("input", { placeholder: "PARAM_NAME", size: 16 });
  const pval = num(0, "any", 90);

  const diagBox = h("div", { cls: "diag" });
  const runDiag = async () => {
    diagBox.replaceChildren(h("span", { cls: "muted small", textContent: "checking…" }));
    try {
      const d = await api.diagnostics(id);
      if (!d.ok) { diagBox.replaceChildren(h("span", { cls: "reasons", textContent: describeError(d.error) })); return; }
      const link = (d.data.link ?? {}) as { transports?: Array<Record<string, unknown>>; remote?: string; unexpected_sysids?: number[] };
      const t0 = link.transports?.[0] ?? {};
      const kv: Array<[string, string]> = [
        ["GCS port", `${String(d.data.bind_host)}:${String(d.data.udp_port)}`],
        ["remote", String(t0.remote || link.remote || "not learned yet")],
        ["rx / tx", `${String(t0.rx_msgs ?? 0)} msgs · ${String(t0.rx_bytes ?? 0)} B / ${String(t0.tx_bytes ?? 0)} B`],
        ["heartbeats", `${String(d.data.heartbeats)} · last ${Number(d.data.heartbeat_age_s) < 0 ? "never" : `${Number(d.data.heartbeat_age_s).toFixed(1)} s ago`}`],
        ["rs_air", d.data.module ? moduleText(d.data.module as { health: number; uptime_s: number; age_s: number }) : "not heard"],
      ];
      const hints = d.data.hints;
      diagBox.replaceChildren(
        h("div", { cls: "kv" }, ...kv.flatMap(([k, val]) => [h("div", { textContent: k }), h("div", { textContent: val })])),
        hints.length ? h("ul", { cls: "hints" }, ...hints.map((x) => h("li", { textContent: x })))
          : h("ul", { cls: "hints ok" }, h("li", { textContent: "link looks healthy" })));
    } catch (e) { diagBox.replaceChildren(h("span", { cls: "reasons", textContent: String(e) })); }
  };

  const checkBox = h("div");
  const checkBtn = button("Pre-flight check", async () => {
    checkBtn.disabled = true;
    checkBox.replaceChildren(h("span", { cls: "muted small", textContent: "reading parameters from the autopilot…" }));
    try {
      const r = await api.preflight(id);
      if (!r.ok) { checkBox.replaceChildren(h("span", { cls: "reasons", textContent: describeError(r.error) })); return; }
      const kind = { PASS: "ok", WARN: "warn", FAIL: "bad", UNKNOWN: "warn" };
      const verdict = { PASS: "ready", WARN: "can fly, read the warnings", FAIL: "do not take off", UNKNOWN: "not checked" }[r.result];
      checkBox.replaceChildren(
        h("div", { cls: "row" }, tag(r.result, kind[r.result]), `${id}: ${verdict} · ${new Date().toLocaleTimeString([], { hour12: false })}`),
        h("div", { cls: "checks" }, ...r.checks.flatMap((c) =>
          [tag(c.result, kind[c.result]), h("span", { textContent: c.label }), h("span", { cls: "muted", textContent: c.detail })])));
    } catch (e) { checkBox.replaceChildren(h("span", { cls: "reasons", textContent: String(e) })); }
    finally { checkBtn.disabled = false; }
  }, "btn primary");

  body.replaceChildren(
    kvBox, reasons,
    h("div", { cls: "row" }, checkBtn,
      button("Upload fence", async () => {
        if ((await ask(`Replace the geofence stored on ${id}'s autopilot with the one on the map? Its FENCE_* parameters stay as they are.`)) === null) return;
        await send(`${id} upload fence`, () => api.uploadGeofence(id, true));
      })),
    checkBox,
    h("div", { cls: "row" },
      button("Arm", () => vehicleCmd(`${id} arm`, { kind: "arm", vehicle: id }, true)),
      button("Disarm", () => vehicleCmd(`${id} disarm`, { kind: "disarm", vehicle: id }, true)),
      button("Force disarm", async () => {
        if ((await ask(`FORCE DISARM ${id}? Motors stop immediately, even in the air.`)) === null) return;
        await send(`${id} force disarm`, () => api.vehicle({ kind: "disarm", vehicle: id, force: true, confirmed: true }));
      }, "btn danger")),
    ...(v.role === "scout" ? [h("div", { cls: "row" }, "Detection & geotagging",
      (det.badge = h("span", { cls: "badge off", textContent: "…" })),
      (det.start = button("Start", () => void surveyCommand(id, true))),
      (det.stop = button("Stop", () => void surveyCommand(id, false))),
      h("span", { cls: "muted small", textContent: "camera, detector, geotag, video; keeps running if the network drops" }))] : []),
    h("div", { cls: "row" }, "Takeoff to", alt, "m",
      button("Takeoff", () => vehicleCmd(`${id} takeoff ${alt.value} m`, { kind: "takeoff", vehicle: id, alt_m: Number(alt.value) }, true))),
    h("div", { cls: "row" }, "Mode", modeSel,
      button("Set mode", () => vehicleCmd(`${id} mode ${modeSel.value}`, { kind: "mode", vehicle: id, mode: modeSel.value }, true))),
    h("div", { cls: "row" },
      button("Hold", () => vehicleCmd(`${id} hold`, { kind: "hold", vehicle: id }, false)),
      button("RTL", () => vehicleCmd(`${id} RTL`, { kind: "rtl", vehicle: id }, false)),
      button("Land", () => vehicleCmd(`${id} land`, { kind: "land", vehicle: id }, false))),
    h("div", { cls: "row" }, "Goto", lat, lon, galt, "m"),
    h("div", { cls: "row" },
      button("Send goto", () => {
        const la = Number(lat.value), lo = Number(lon.value);
        if (!la || !lo) { toast("Set a target: click the map or type lat/lon.", "bad"); return; }
        vehicleCmd(`${id} goto`, { kind: "goto", vehicle: id, lat: la, lon: lo, alt_m: Number(galt.value), bypass: bypass.checked }, true);
      }, "btn primary"),
      ...(mission?.dev ? [h("label", { cls: "small muted" }, bypass, " bypass fence/deconfliction")] : []),
      button("Clear target", () => { target = null; renderMap(); }, "btn tiny")),
    h("div", { cls: "row" }, "Home",
      button("Set to target", () => {
        const la = Number(lat.value), lo = Number(lon.value);
        if (!la || !lo) { toast("Click the map, or type lat/lon above, where home should be.", "bad"); return; }
        void setHome(id, la, lo);
      }),
      button("Set to drone", () => {
        const v = vehicles.get(id);
        if (!v || !v.connected || v.gps_fix < 3 || !v.lat_deg) { toast(`${id} has no GPS position.`, "bad"); return; }
        void setHome(id, v.lat_deg, v.lon_deg);
      })),
    h("div", { cls: "row" }, "Servo ch", ch, "pwm", pwm,
      button("Set servo", () => vehicleCmd(`${id} servo ${ch.value}=${pwm.value}`,
        { kind: "servo", vehicle: id, channel: Number(ch.value), pwm: Number(pwm.value) }, true))),
    h("div", { cls: "row" }, pname,
      button("Get", async () => {
        const n = pname.value.trim().toUpperCase();
        if (!n) return;
        const t = toast(`${id} ${n}…`, "pending");
        try {
          const r = await api.getParam(id, n);
          if (r.ok) { pval.value = String(r.value); settle(t, "ok", `${id} ${n} = ${r.value}`); }
          else settle(t, "bad", `${id} ${n}`, describeError(r.error));
        } catch (e) { settle(t, "bad", `${id} ${n}`, String(e)); }
      }, "btn tiny"),
      pval,
      button("Set", () => {
        const n = pname.value.trim().toUpperCase();
        if (n) vehicleCmd(`${id} ${n}=${pval.value}`, { kind: "set_param", vehicle: id, name: n, value: Number(pval.value) }, true);
      }, "btn tiny")),
    h("h4", { cls: "sub-h", textContent: "Route" }),
    routeBox,
    planBox,
    h("h4", { cls: "sub-h", textContent: "Connection" }),
    h("div", { cls: "row" }, button("Diagnose link", () => void runDiag()),
      button("Change sysid…", () => void changeSysid(id)),
      h("div", { cls: "spacer" }), button("Remove drone", () => void removeDrone(id), "btn danger tiny")),
    diagBox,
  );
  fillGoto();
  updatePanel();
  renderRouteBox();
  renderPlan();
}

// Routes come from the planner below, rs_planning or `rsctl route start`; the panel shows the selected drone's
// running route and offers the controls. Pause and cancel are safety actions: no confirmation.
function liveRoute(vehicle: string | null): Route | undefined {
  return routes.find((r) => r.vehicle === vehicle && (r.state === "ACTIVE" || r.state === "PAUSED"));
}

function renderRouteBox() {
  const r = liveRoute(selected);
  if (!r) {
    const last = [...routes].filter((x) => x.vehicle === selected).sort((a, b) => b.route_id - a.route_id)[0];
    routeBox.replaceChildren(h("div", { cls: "muted small", textContent: last
      ? `no route running · last: route ${last.route_id} ${last.state.toLowerCase()} (${last.reason})`
      : "no route running" }));
    return;
  }
  const id = r.route_id;
  const ctl = (kind: "pause" | "resume" | "cancel", label: string, cls = "btn tiny") =>
    button(label, () => void send(`route ${id} ${kind}`, () => api.route(kind, id), false), cls);
  routeBox.replaceChildren(routeLine, h("div", { cls: "row" },
    r.state === "PAUSED" ? ctl("resume", "Resume") : ctl("pause", "Pause"),
    ctl("cancel", "Cancel route", "btn danger tiny")));
  updateRouteBox();
}

function updateRouteBox() {
  const r = liveRoute(selected);
  if (!r) return;
  const dist = r.distance_to_next_m >= 0 ? ` · ${r.distance_to_next_m.toFixed(0)} m to next` : "";
  routeLine.textContent = `route ${r.route_id} ${r.state.toLowerCase()} · waypoint ${Math.min(r.current + 1, r.waypoints.length)}` +
    `/${r.waypoints.length}${dist} · then ${ROUTE_END[r.on_end] ?? "?"}${r.source ? ` · ${r.source}` : ""}`;
}

// ------------------------------------------------------------------------------------------ route planner
// One draft per drone, kept while other drones are selected. Map clicks add waypoints to the selected drone's
// draft; rs_core checks the route again (geofence, armed in GUIDED) when it starts.
const routeDrafts = new Map<string, RouteWaypoint[]>();
const planAlts = new Map<string, number>();
const planEnds = new Map<string, number>();
const planBox = h("div", { cls: "route-box" });

const plan = (id: string): RouteWaypoint[] => routeDrafts.get(id) ?? [];
const planAlt = (id: string): number => planAlts.get(id) ?? (vehicles.get(id)?.band_m || 10);

function setPlan(id: string, w: RouteWaypoint[] | null) {
  if (w) routeDrafts.set(id, w);
  else routeDrafts.delete(id);
  if (id === selected) renderPlan();
  showMapHint();
  renderMap();
}

function showMapHint() {
  $("#map-hint").textContent = fenceEditor.draft ? "click to add a corner, click a corner to remove it"
    : selected && routeDrafts.has(selected) ? `click to add a waypoint for ${selected}, click a waypoint to remove it`
      : MAP_HINT;
}

function renderPlan() {
  const id = selected;
  if (!id) return;
  if (!routeDrafts.has(id)) {
    planBox.replaceChildren(h("div", { cls: "row" }, button("Plan route", () => setPlan(id, [])),
      h("span", { cls: "muted small", textContent: "several waypoints, flown in order" })));
    return;
  }
  const w = plan(id);
  const v = vehicles.get(id);
  const edit = (i: number, key: keyof RouteWaypoint, input: HTMLInputElement) => input.addEventListener("change", () =>
    setPlan(id, w.map((p, j) => (j === i ? { ...p, [key]: Number(input.value) } : p))));
  const list = h("div", { cls: "plan-list" }, ...["#", "lat", "lon", "alt m", "hold s", ""].map((t) => h("span", { cls: "muted", textContent: t })));
  w.forEach((p, i) => {
    const la = num(p.lat_deg, "any"), lo = num(p.lon_deg, "any"), al = num(p.alt_rel_m, "0.5"), hd = num(p.hold_s, "1");
    la.value = p.lat_deg.toFixed(7);
    lo.value = p.lon_deg.toFixed(7);
    edit(i, "lat_deg", la); edit(i, "lon_deg", lo); edit(i, "alt_rel_m", al); edit(i, "hold_s", hd);
    list.append(h("span", { cls: "muted", textContent: String(i + 1) }), la, lo, al, hd, h("span", { cls: "row" },
      button("↑", () => setPlan(id, moveWaypoint(w, i, -1)), "btn tiny"),
      button("↓", () => setPlan(id, moveWaypoint(w, i, 1)), "btn tiny"),
      button("×", () => setPlan(id, w.filter((_, j) => j !== i)), "btn tiny")));
  });
  const alt = num(planAlt(id), "0.5", 56);
  alt.addEventListener("change", () => planAlts.set(id, Number(alt.value)));
  const end = h("select");
  ROUTE_END.forEach((name, i) => end.append(h("option", { value: String(i), textContent: name })));
  end.value = String(planEnds.get(id) ?? 0);
  end.addEventListener("change", () => planEnds.set(id, Number(end.value)));
  const from = v && v.lat_deg !== 0 ? { lat: v.lat_deg, lon: v.lon_deg } : undefined;
  const problems = routeProblems(w);
  planBox.replaceChildren(
    h("div", { cls: "small", textContent: w.length
      ? `planned: ${w.length} waypoint${w.length > 1 ? "s" : ""} · ${routeLengthM(w, from).toFixed(0)} m${from ? ` from ${id}` : ""}`
      : "planned: none yet · click the map to add waypoints" }),
    ...(w.length ? [list] : []),
    ...(w.length && problems.length ? [h("div", { cls: "reasons", textContent: problems.join(" · ") })] : []),
    h("div", { cls: "row" }, "new at", alt, "m · then", end),
    h("div", { cls: "row" },
      button("Start route", () => void startRoute(id), "btn primary"),
      button("Add Goto point", () => {
        const la = Number(gotoInputs?.lat.value), lo = Number(gotoInputs?.lon.value);
        if (!la || !lo) { toast("Type lat/lon in the Goto fields first.", "bad"); return; }
        setPlan(id, [...w, { lat_deg: la, lon_deg: lo, alt_rel_m: planAlt(id), hold_s: 0 }]);
      }, "btn tiny"),
      button("Paste…", () => void pastePlan(id), "btn tiny"),
      h("div", { cls: "spacer" }),
      button("Discard", () => setPlan(id, null), "btn tiny")));
}

async function pastePlan(id: string) {
  const area = h("textarea", { value: waypointsText(plan(id)), placeholder: "23.2917000, 77.2735000, 12, 0", spellcheck: false });
  const ok = await askForm(`${id} waypoints, one "lat, lon[, alt m[, hold s]]" per line, in flying order`, [], area);
  if (!ok) return;
  try {
    setPlan(id, parseWaypoints(area.value, planAlt(id)));
    map.fit();  // pasted points can be anywhere
  }
  catch (e) { toast(e instanceof Error ? e.message : String(e), "bad"); }
}

async function startRoute(id: string) {
  const w = plan(id);
  const problems = routeProblems(w);
  if (problems.length) { toast(problems.join(" · "), "bad"); return; }
  const v = vehicles.get(id);
  if (!v?.armed || v.mode !== "GUIDED") { toast(`${id} must be flying in GUIDED: take off first.`, "bad"); return; }
  const end = planEnds.get(id) ?? 0;
  const old = liveRoute(id);
  const len = routeLengthM(w, { lat: v.lat_deg, lon: v.lon_deg });
  if ((await ask(`Fly ${id} through ${w.length} waypoint${w.length > 1 ? "s" : ""} (${len.toFixed(0)} m), then ${ROUTE_END[end]}?` +
    `${old ? ` This replaces route ${old.route_id}.` : ""} Any goto, hold, RTL or land from the GCS ends the route.`)) === null) return;
  const t = toast(`${id} route…`, "pending");
  try {
    const a = await api.followRoute(id, w, end, true);
    if (!a.accepted) { settle(t, "bad", `${id} route: rejected`, describeError(a.error)); return; }
    settle(t, "ok", `${id} route ${a.route_id ?? ""} started`);
    setPlan(id, null);
  } catch (e) { settle(t, "bad", `${id} route: failed`, String(e)); }
}

function moduleText(m: { health: number; uptime_s: number; age_s: number }): string {
  const bits = MODULE_HEALTH.map(([b, name]) => `${m.health & b ? "✓" : "✗"} ${name}`).join("  ");
  return `${bits} · up ${m.uptime_s} s · ${m.age_s.toFixed(1)} s ago`;
}

/** The survey pipeline of a scout (camera, detector, geotagging, video): its real state and the operator's last request. */
function surveyText(m: ModuleStatus | undefined): string {
  if (!m) return "not heard yet";
  const on = (m.state & 1) !== 0, running = (m.state & 2) !== 0;
  let t = on ? (running ? "ON · running" : "ON · starting…") : (running ? "stopping…" : "OFF");
  if (m.want && !m.want_confirmed) {
    t += ` · asked to ${m.want === "on" ? "START" : "STOP"}, waiting for the drone (sent ${m.want_attempts}×; it is re-sent until the drone confirms)`;
  } else if (m.want && m.want_confirmed && (m.want === "on") !== on) {
    t += " · the drone changed on its own (it restarted?): press Start again if you want it on";   // the GCS does not re-assert
  } else if (!on && m.want === "") {
    t += " · starting state (a reboot of the drone also returns here)";
  }
  return t;
}

async function surveyCommand(id: string, on: boolean) {
  // Stopping detection on a drone in the air means no more people are found until Start is pressed again.
  if (!on && vehicles.get(id)?.armed && (await ask(`${id} is armed. Stop detection and geotagging now? No people will be found until you press Start.`)) === null) return;
  await send(`${id} detection ${on ? "start" : "stop"}`, () => api.target({ kind: "module", vehicle: id, module: "survey", on }), false);
}

function fillGoto() {
  if (!gotoInputs || !target || target.vehicle !== selected) return;
  gotoInputs.lat.value = target.lat.toFixed(7);
  gotoInputs.lon.value = target.lon.toFixed(7);
}

function updatePanel() {
  if (!selected || !kvBox) return;
  const v = vehicles.get(selected);
  if (!v) return;
  const kv: Array<[string, string]> = [
    ["role / band", `${v.role} · ${v.band_m} m`],
    ["mode", `${v.mode}${v.armed ? " · ARMED" : ""}`],
    ["altitude", `${v.alt_rel_m.toFixed(1)} m rel · ${v.alt_amsl_m.toFixed(1)} m AMSL`],
    ["speed / climb", `${v.groundspeed_mps.toFixed(1)} m/s · ${v.climb_mps.toFixed(1)} m/s`],
    ["battery", `${v.battery_pct}% · ${v.battery_v.toFixed(2)} V`],
    ["GPS", `fix ${v.gps_fix} · ${v.sats} sats · hdop ${v.hdop.toFixed(2)} · EKF ${v.ekf_ok ? "OK" : "NOT OK"}`],
    ["link", `${v.link_state} · loss ${v.link_loss_pct.toFixed(0)}% · rtt ${v.rtt_ms < 0 ? "?" : v.rtt_ms.toFixed(0) + " ms"}`],
    ["commands", v.uplink_state === "OK" ? "reach the drone" : v.uplink_state === "BLOCKED" ? "NOT reaching the drone (telemetry only)" : "not confirmed yet"],
    ["heartbeat", v.heartbeat_age_ms < 0 ? "never" : `${(v.heartbeat_age_ms / 1000).toFixed(1)} s ago`],
    ["failsafe", v.safety_action],
    ["position", `${v.lat_deg.toFixed(7)}, ${v.lon_deg.toFixed(7)}`],
    ["last text", v.last_statustext || "–"],
    ["rs_air", (() => { const m = board.modules.find((x) => x.vehicle === v.callsign); return m ? moduleText(m) : "not heard"; })()],
    ...(v.role === "scout" ? [["detection", surveyText(board.modules.find((x) => x.vehicle === v.callsign))] as [string, string]] : []),
  ];
  paintSurvey(v.role === "scout" ? board.modules.find((x) => x.vehicle === v.callsign) : undefined);
  kvBox.replaceChildren(...kv.flatMap(([k, val]) => [h("div", { textContent: k }), h("div", { textContent: val })]));
  const r = document.getElementById("sel-reasons");
  if (r) r.textContent = v.health_reasons.length ? `health ${v.health}: ${v.health_reasons.join(", ")}` : "";
}

// ------------------------------------------------------------------------------------------ map
function renderMap() {
  map.routeDraft = selected && routeDrafts.has(selected)
    ? { vehicle: selected, points: plan(selected).map((p) => ({ lat: p.lat_deg, lon: p.lon_deg })) } : null;
  map.render(order.map((id) => vehicles.get(id)!), selected, target, { targets: board.targets, tasks: board.tasks, routes }, selectedTarget);
}
const tiles = new TileStore({
  disk: openTileDisk(),
  load: async (url) => {
    const r = await fetch(url);
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
    return r.arrayBuffer();
  },
  now: Date.now,
  open: (png) => URL.createObjectURL(new Blob([png], { type: "image/png" })),
  close: (href) => URL.revokeObjectURL(href),
  changed: () => {
    $("#map-offline").classList.toggle("hidden", !tiles.offline);
    renderMap();
  },
  warn: (msg) => void api.log("error", msg),
});
const tilesOn = $<HTMLInputElement>("#map-tiles");
function showTiles() {
  map.tiles = tilesOn.checked ? tiles : null;
  $("#map-credit").classList.toggle("hidden", !tilesOn.checked);
  renderMap();
}
tilesOn.addEventListener("change", showTiles);
showTiles();
$("#map-fit").addEventListener("click", () => map.fit());

// ------------------------------------------------------------------------------------------ geofence
const fenceEditor = new FenceEditor($("#fence-bar"), {
  changed: () => {
    map.fenceDraft = fenceEditor.draft;
    $<HTMLButtonElement>("#fence-edit").disabled = fenceEditor.draft !== null;
    showMapHint();
    renderMap();
  },
  editText: async (text) => {
    const area = h("textarea", { value: text, placeholder: "23.2917000, 77.2735000", spellcheck: false });
    const ok = await askForm("Geofence corners, one \"lat, lon\" per line, in order around the field", [], area);
    return ok ? area.value : null;
  },
  drone: () => {
    const v = selected ? vehicles.get(selected) : undefined;
    return v && v.connected && v.gps_fix >= 3 && v.lat_deg !== 0 ? { callsign: v.callsign, pos: { lat: v.lat_deg, lon: v.lon_deg } } : null;
  },
  apply: async (fence, save) => {
    if (needsConfirm() && (await ask(`Confirm: change the geofence to ${fence.polygon.length} corners, ceiling ${fence.max_alt_m} m?`)) === null) return false;
    const t = toast("geofence…", "pending");
    try {
      const ack = await api.setGeofence(fence, save, true);
      if (!ack.accepted) { settle(t, "bad", "geofence: rejected", describeError(ack.error)); return false; }
      settle(t, "ok", save ? "geofence applied and saved" : "geofence applied until the core restarts");
      void loadFence();
      return true;
    } catch (e) { settle(t, "bad", "geofence: failed", String(e)); return false; }
  },
  error: (msg) => toast(msg, "bad"),
});
$("#fence-edit").addEventListener("click", () => fenceEditor.start(map.fenceIsNear() ? map.fence : { polygon: [], max_alt_m: map.fence?.max_alt_m ?? 60 }));
$("#fence-in").addEventListener("click", () => map.zoom(1 / 1.5));
$("#fence-out").addEventListener("click", () => map.zoom(1.5));

async function loadFence() {
  try {
    map.fence = await api.getGeofence();
    renderMap();
  } catch (e) { void api.log("error", `cannot read the geofence: ${String(e)}`); }
}
// ------------------------------------------------------------------------------------------ signal map
let signalSamples: SignalSample[] = [];
const signalOn = $<HTMLInputElement>("#signal");
const signalMetric = $<HTMLSelectElement>("#signal-metric");
const signalVehicle = $<HTMLSelectElement>("#signal-vehicle");

function renderSignal() {
  const metric = signalMetric.value as SignalMetric;
  const only = signalVehicle.value;
  $("#signal-bar").classList.toggle("hidden", !signalOn.checked);
  map.signal = signalOn.checked ? { metric, samples: only ? signalSamples.filter((s) => s.vehicle === only) : signalSamples } : null;
  const { good, weak, unit } = LIMITS[metric];
  const entry = (cls: string, text: string) => h("span", { cls, textContent: text });
  $("#signal-legend").replaceChildren(
    ...(metric === "rssi" ? [entry("good", `${good} ${unit} or better`), entry("weak", `to ${weak}`), entry("bad", `below ${weak}`)]
      : [entry("good", `up to ${good} ${unit}`), entry("weak", `to ${weak}`), entry("bad", `over ${weak}`)]),
    entry("lost", "link lost"));
  renderMap();
}

async function pollSignal() {
  if (!signalOn.checked || conn.state !== "connected") return;
  try {
    const last = signalSamples[signalSamples.length - 1]?.seq ?? 0;
    const d = await api.signal(last, "", 0);
    signalSamples = mergeSamples(signalSamples, d.samples, d.first_seq);
    if (d.samples.length || !signalSamples.length) renderSignal();
  } catch (e) { void api.log("error", `signal map: ${String(e)}`); }
}
setInterval(() => void pollSignal(), 2000);
signalOn.addEventListener("change", () => { renderSignal(); void pollSignal(); });
signalMetric.addEventListener("change", renderSignal);
signalVehicle.addEventListener("change", renderSignal);
$("#signal-clear").addEventListener("click", async () => {
  await send("new signal map", () => api.clearSignal(), false);
  signalSamples = [];
  renderSignal();
});
$("#signal-range").addEventListener("click", async () => {
  let d;
  try { d = await api.signal(Number.MAX_SAFE_INTEGER, signalVehicle.value, 25); } catch (e) { toast(`signal: ${String(e)}`, "bad"); return; }
  const rows = d.bands.map((b) => h("tr", {}, ...[
    `${b.from_m.toFixed(0)}–${b.to_m.toFixed(0)} m`,
    b.rssi_avg_dbm === null ? "not reported" : `${b.rssi_avg_dbm.toFixed(0)} dBm (worst ${b.rssi_min_dbm?.toFixed(0)})`,
    `${b.loss_avg_pct.toFixed(1)} %`, b.rtt_avg_ms < 0 ? "?" : `${b.rtt_avg_ms.toFixed(0)} ms`, b.link_losses ? `${b.link_losses}×` : "–", String(b.samples),
  ].map((t) => h("td", { textContent: t }))));
  await askForm(`Link by distance from the pad · ${signalVehicle.value || "all drones"}`, [], rows.length
    ? h("table", {}, h("thead", {}, h("tr", {}, ...["Distance", "Wi-Fi level", "Loss", "Round trip", "Link lost", "Samples"].map((t) => h("th", { textContent: t })))), h("tbody", {}, ...rows))
    : h("p", { cls: "muted", textContent: "No samples yet: a drone needs a GPS position and a link." }));
});

$<HTMLInputElement>("#trails").addEventListener("change", (e) => {
  map.showTrails = (e.target as HTMLInputElement).checked;
  renderMap();
});
new ResizeObserver(() => renderMap()).observe($("#map"));

// ------------------------------------------------------------------------------------------ targets & deliveries
const R_EARTH = 6378137;
const DROP_OFFSET_M = 2.5;  // same default as rs_mission (config mission.yaml dispatch.offset_m)

// Manual dispatch never drops on the person: the drop point is moved towards the drone by
// DROP_OFFSET_M + (sigma - 0.5), like rs_mission's choose_drop_point with the drone as approach.
function dropPointFor(t: Target, vehicle: string): { lat: number; lon: number } {
  const v = vehicles.get(vehicle);
  const off = DROP_OFFSET_M + Math.max(0, t.sigma_m - 0.5);
  const k = Math.cos((t.lat_deg * Math.PI) / 180);
  let de = 0, dn = -1;  // default: south of the person
  if (v && v.lat_deg !== 0) {
    de = ((v.lon_deg - t.lon_deg) * Math.PI / 180) * R_EARTH * k;
    dn = ((v.lat_deg - t.lat_deg) * Math.PI / 180) * R_EARTH;
  }
  const len = Math.hypot(de, dn) || 1;
  return {
    lat: t.lat_deg + ((dn / len) * off / R_EARTH) * 180 / Math.PI,
    lon: t.lon_deg + ((de / len) * off / (R_EARTH * k)) * 180 / Math.PI,
  };
}

async function dispatchTo(t: Target, vehicle: string) {
  const p = dropPointFor(t, vehicle);
  if ((await ask(`Dispatch ${vehicle} to target T${t.id}? The kit is dropped ${DROP_OFFSET_M} m+ from the person, ` +
    `towards ${vehicle}.`)) === null) return;
  const tt = toast(`dispatch ${vehicle} → T${t.id}…`, "pending");
  try {
    const r = await api.target({ kind: "dispatch", vehicle, target_id: t.id, lat: p.lat, lon: p.lon });
    if (r.accepted) settle(tt, "ok", `task ${r.task_id} sent to ${vehicle}`, "progress shows in the deliveries table");
    else settle(tt, "bad", `dispatch ${vehicle}: rejected`, describeError(r.error));
  } catch (e) { settle(tt, "bad", "dispatch failed", String(e)); }
}

function timeline(k: DeliveryTask): HTMLElement {
  const t0 = k.history[0]?.ts_unix_ms ?? k.created_unix_ms;
  return h("div", { cls: "timeline" }, ...k.history.map((p) =>
    h("span", {}, h("b", { textContent: p.phase.toLowerCase() }), ` +${((p.ts_unix_ms - t0) / 1000).toFixed(0)}s`)));
}

const statusKind = (s: string) => ({ CANDIDATE: "warn", CONFIRMED: "bad", TASKED: "info", DELIVERED: "ok" } as Record<string, string>)[s] ?? "";
const phaseKind = (k: DeliveryTask) => (!k.is_final ? "info" : k.history.some((p) => p.phase === "RELEASED" || p.phase === "CONFIRMED") ? "ok" : "bad");

function renderMission() {
  $<HTMLInputElement>("#auto-dispatch").checked = board.auto_dispatch;
  const body = $("#mission-body");
  if (!board.targets.length && !board.tasks.length && !board.reports.length) return;
  body.className = "";
  const delivery = fleetInfo.filter((v) => v.role === "delivery").map((v) => v.callsign);
  const tRows = [...board.targets].sort((a, b) => b.id - a.id).map((t) => {
    const sel = h("select");
    for (const d of delivery) sel.append(h("option", { value: d, textContent: d }));
    const canSend = (t.status === "CONFIRMED" || t.status === "CANDIDATE") && delivery.length > 0;
    const tr = h("tr", { cls: t.id === selectedTarget ? "selected" : "" },
      h("td", { textContent: `T${t.id}` }),
      h("td", {}, tag(t.status, statusKind(t.status))),
      h("td", { textContent: `n=${t.n_obs} ${(t.confidence * 100).toFixed(0)}% σ${t.sigma_m.toFixed(1)}m` }),
      h("td", {}, ...(canSend ? [sel, button("Dispatch", () => void dispatchTo(t, sel.value), "btn tiny primary")] : [])));
    tr.title = t.note;
    tr.addEventListener("click", () => { selectedTarget = t.id; renderMission(); renderMap(); });
    return tr;
  });
  const kRows = [...board.tasks].sort((a, b) => b.task_id - a.task_id).slice(0, 20).map((k) =>
    h("tr", {},
      h("td", { textContent: `${k.task_id}` }),
      h("td", { textContent: `${k.vehicle} → ${k.target_id ? `T${k.target_id}` : "point"}` }),
      h("td", {}, tag(`${k.phase}${k.reason ? ` ${k.reason}` : ""}`, phaseKind(k))),
      h("td", {}, k.is_final ? "" : button("Abort", async () => {
        if ((await ask(`Abort task ${k.task_id} on ${k.vehicle}? (only before the kit is released)`)) === null) return;
        await send(`abort task ${k.task_id}`, () => api.target({ kind: "abort", task_id: k.task_id }), false);
      }, "btn tiny danger"))));
  const sel = board.targets.find((t) => t.id === selectedTarget);
  const detail = sel ? h("div", { cls: "small" },
    h("div", { textContent: `T${sel.id} at ${sel.lat_deg.toFixed(7)}, ${sel.lon_deg.toFixed(7)} — ${sel.note || "no note"}` }),
    ...board.tasks.filter((k) => k.target_id === sel.id).map((k) =>
      h("div", {}, h("span", { textContent: `task ${k.task_id} (${k.vehicle}, by ${k.actor}): ` }), timeline(k))),
  ) : h("div", { cls: "muted small", textContent: "Click a target for its timeline." });
  const lastRep = board.reports[board.reports.length - 1];
  body.replaceChildren(
    h("table", {}, h("thead", {}, h("tr", {}, ...["Target", "Status", "Evidence", "Dispatch"].map((x) => h("th", { textContent: x })))),
      h("tbody", {}, ...tRows)),
    detail,
    h("table", {}, h("thead", {}, h("tr", {}, ...["Task", "Drone", "Phase", ""].map((x) => h("th", { textContent: x })))),
      h("tbody", {}, ...kRows)),
    h("div", { cls: "muted small", textContent: `${board.reports.length} scout reports` +
      (lastRep ? ` · last from ${lastRep.scout} track ${lastRep.track_id}` : "") }),
  );
}

$("#auto-dispatch").addEventListener("change", async (e) => {
  const on = (e.target as HTMLInputElement).checked;
  if (on && (await ask("Automatic dispatch: rs_mission sends a delivery drone to every confirmed target without asking. Turn on?")) === null) {
    (e.target as HTMLInputElement).checked = false;
    return;
  }
  await send(`auto dispatch ${on ? "on" : "off"}`, () => api.target({ kind: "auto", on }), false);
});

// ------------------------------------------------------------------------------------------ events
function eventVisible(e: RsEvent): boolean {
  if (e.severity < Number($<HTMLSelectElement>("#ev-sev").value)) return false;
  const f = $<HTMLInputElement>("#ev-filter").value.trim().toLowerCase();
  return !f || `${e.type} ${e.vehicle} ${e.message}`.toLowerCase().includes(f);
}

function eventItem(e: RsEvent): HTMLLIElement {
  const ts = new Date(e.ts_unix_ms).toLocaleTimeString([], { hour12: false });
  const li = h("li", { cls: `s${e.severity}`, title: `${e.details_json}\nactor=${e.actor} corr=${e.correlation_id}` },
    h("span", { cls: "t", textContent: ts }),
    h("span", { cls: "ty", textContent: e.type }),
    h("span", { textContent: e.vehicle }),
    h("span", { textContent: e.message }));
  return li;
}

function renderEvents() {
  const list = $("#events");
  list.replaceChildren(...events.filter(eventVisible).slice(-300).reverse().map(eventItem));
}

function addEvent(e: RsEvent) {
  events.push(e);
  if (events.length > MAX_EVENTS) events.splice(0, events.length - MAX_EVENTS);
  if (e.type === "OperationResult") onOutcome(e);
  if (e.type === "GeofenceChanged") void loadFence();
  paramsView.onEvent(e);
  if (e.severity >= 4 && e.type === "FailsafeTriggered") toast(e.message, "bad");
  if (paused || !eventVisible(e)) return;
  const list = $("#events");
  list.prepend(eventItem(e));
  while (list.children.length > 300) list.lastElementChild?.remove();
}
$("#ev-sev").addEventListener("change", renderEvents);
$("#ev-filter").addEventListener("input", renderEvents);
$("#ev-pause").addEventListener("click", () => {
  paused = !paused;
  $("#ev-pause").textContent = paused ? "resume" : "pause";
  if (!paused) renderEvents();
});

// ------------------------------------------------------------------------------------------ dev tools
let devBuilt = false;
function buildDev() {
  if (devBuilt || !mission?.dev) return;
  devBuilt = true;
  $("#dev-card").classList.remove("hidden");
  const vsel = () => {
    const s = h("select");
    for (const id of ["all", ...order]) s.append(h("option", { value: id, textContent: id }));
    return s;
  };
  const fV = vsel(), fLoss = num(30, "1", 60), fDelay = num(0, "10", 70), fJit = num(0, "10", 60), fDur = num(30, "1", 60);
  const fBlack = h("input", { type: "checkbox" });
  const fDir = h("select");
  for (const d of ["BOTH", "UPLINK_ONLY", "DOWNLINK_ONLY"]) fDir.append(h("option", { value: d, textContent: d.toLowerCase() }));
  const sV = vsel(), sDur = num(30, "1", 60);
  const sKind = h("select");
  for (const k of ["BATTERY_LOW", "BATTERY_CRITICAL", "GEOFENCE_BREACH", "GPS_LOSS"]) sKind.append(h("option", { value: k, textContent: k.toLowerCase() }));
  const lMod = h("input", { placeholder: "module (blank = all)", size: 16 });
  const lLvl = h("select");
  for (const l of ["trace", "debug", "info", "warn", "error"]) lLvl.append(h("option", { value: l, textContent: l }));
  lLvl.value = "debug";
  const dump = h("pre", { textContent: "" });

  $("#dev-body").replaceChildren(
    h("h4", { textContent: "Link fault injection (expires automatically)" }),
    h("div", { cls: "row" }, fV, "loss %", fLoss, "delay", fDelay, "± ", fJit, "ms"),
    h("div", { cls: "row" }, h("label", {}, fBlack, " blackout"), fDir, "for", fDur, "s",
      button("Inject", () => send(`fault ${fV.value}`, () => api.dev({ kind: "fault", vehicle: fV.value, loss_pct: Number(fLoss.value),
        delay_ms: Number(fDelay.value), jitter_ms: Number(fJit.value), blackout: fBlack.checked, direction: fDir.value,
        duration_s: Number(fDur.value) }), false), "btn danger"),
      button("Clear all", () => send("clear faults", () => api.dev({ kind: "clear_faults" }), false))),
    h("h4", { textContent: "Failsafe injection (goes through the real failsafe rules)" }),
    h("div", { cls: "row" }, sV, sKind, "for", sDur, "s",
      button("Inject", () => send(`failsafe ${sKind.value} ${sV.value}`, () => api.dev({ kind: "failsafe", vehicle: sV.value,
        failsafe: sKind.value, duration_s: Number(sDur.value) }), false), "btn danger"),
      button("Clear + reset", () => send(`clear failsafes ${sV.value}`, () => api.dev({ kind: "clear_failsafes", vehicle: sV.value }), false))),
    h("h4", { textContent: "Logging" }),
    h("div", { cls: "row" }, lMod, lLvl,
      button("Set level", () => send(`log level ${lLvl.value}`, () => api.dev({ kind: "log_level", module: lMod.value.trim(), level: lLvl.value }), false))),
    h("h4", { textContent: "Core state" }),
    h("div", { cls: "row" }, button("Dump state", async () => {
      try { dump.textContent = await api.dump(); } catch (e) { dump.textContent = String(e); }
    })),
    dump,
  );
}

// ------------------------------------------------------------------------------------------ parameters
const paramsView = new ParamsView($("#params-view"), {
  confirm: async (message) => (await ask(message)) !== null,
  askName: async () => (await ask("Save this drone's parameters as a preset. Name (letters, digits, - or _):", { value: "", placeholder: "scout-good" }))?.trim() || null,
  toast: (text, kind, sub) => void toast(text, kind, sub),
  send: (label, call, outcomeS) => send(label, call, true, outcomeS),
});

// ------------------------------------------------------------------------------------------ wiring
let renderQueued = false;
function scheduleRender() {
  if (renderQueued) return;
  renderQueued = true;
  requestAnimationFrame(() => {
    renderQueued = false;
    renderTable();
    updatePanel();
    renderMap();
  });
}

await listen<TelemetryBatch>("telemetry", ({ payload }) => {
  lastTelemetry = Date.now();
  for (const v of payload.vehicles) vehicles.set(v.callsign, v);
  const ids = payload.vehicles.map((v) => v.callsign);
  for (const id of [...vehicles.keys()]) if (!ids.includes(id)) vehicles.delete(id);
  streams.setConnected(payload.vehicles.filter((v) => v.connected).map((v) => v.callsign));
  if (ids.join() !== order.join()) { order = ids; renderGroup(); }
  if (!selected && order.length) select(order[0]);
  scheduleRender();
});
await listen<RsEvent>("rs-event", ({ payload }) => addEvent(payload));
let boardSig = "";
await listen<Board>("board", ({ payload }) => {
  board = payload;
  const sig = JSON.stringify([payload.targets, payload.tasks, payload.reports.length, payload.auto_dispatch]);
  if (sig !== boardSig) {  // rebuild the tables only when something changed (keeps open selects usable)
    boardSig = sig;
    renderMission();
  }
  scheduleRender();
});
// ------------------------------------------------------------------------------------------ tabs
const streams = new StreamsView($("#streams-view"), (msg) => toast(msg, "bad"));
const consoleView = new ConsoleView($("#console-view"),
  async (vehicle, line) => !needsConfirm() || (await ask(`Confirm on ${vehicle}: ${line}?`)) !== null);
function showTab(tab: string): void {
  for (const b of document.querySelectorAll<HTMLButtonElement>(".tab")) {
    const on = b.dataset.tab === tab;
    b.classList.toggle("active", on);
    b.setAttribute("aria-selected", String(on));
  }
  $("#layout").classList.toggle("hidden", tab !== "ops");
  $("#streams-view").classList.toggle("hidden", tab !== "streams");
  $("#console-view").classList.toggle("hidden", tab !== "console");
  if (tab === "streams") streams.show();
  else streams.hide();
  $("#params-view").classList.toggle("hidden", tab !== "params");
  if (tab === "console") consoleView.show();
  if (tab === "params") paramsView.show();
  else paramsView.hide();
  if (tab === "ops") renderMap();
}
for (const b of document.querySelectorAll<HTMLButtonElement>(".tab")) b.addEventListener("click", () => showTab(b.dataset.tab ?? "ops"));

await listen<VehicleInfo[]>("fleet", ({ payload }) => { 
  fleetInfo = payload;
  streams.setFleet(payload);
  consoleView.setFleet(payload);
  paramsView.setFleet(payload);
  const keep = signalVehicle.value;
  signalVehicle.replaceChildren(new Option("all", ""), ...payload.map((v) => new Option(v.callsign, v.callsign)));
  signalVehicle.value = payload.some((v) => v.callsign === keep) ? keep : "";
});
let routesSig = "";
await listen<Route[]>("routes", ({ payload }) => {
  routes = payload;
  const sig = JSON.stringify(payload.filter((r) => r.state === "ACTIVE" || r.state === "PAUSED").map((r) => [r.route_id, r.state]));
  if (sig !== routesSig) {  // route started, paused or ended: rebuild the buttons
    routesSig = sig;
    renderRouteBox();
  }
  updateRouteBox();
  scheduleRender();
});
await listen<MissionInfo>("mission", ({ payload }) => {
  mission = payload;
  renderTop();
  buildDev();
});
await listen<ConnectionInfo>("connection", ({ payload }) => {
  const was = conn.state;
  conn = payload;
  if (payload.state === "connected" && was !== "connected") {
    events.length = 0; // the core replays recent events on every new subscription
    $("#events").replaceChildren();
    paramsView.resetLog();
    signalSamples = [];  // a restarted core counts from 1 again
    void loadFence();
  }
  renderTop();
});
// Listeners are in place: ask the backend to (re)connect so nothing it emitted before this point is lost.
await api.ready();

setInterval(() => {
  const stale = conn.state === "connected" && lastTelemetry > 0 && Date.now() - lastTelemetry > 2000;
  $("#stale").classList.toggle("hidden", !stale);
}, 500);

setInterval(() => {
  void api.log("info", `status conn=${conn.state} profile=${mission?.profile ?? "?"} vehicles=${order.length} ` +
    `events=${events.length} selected=${selected ?? "-"} pending=${pending.size} ` +
    `telemetry_age_ms=${lastTelemetry ? Date.now() - lastTelemetry : -1}`);
}, 5000);

api.coreAddr().then((a) => { conn.addr = a; renderTop(); }).catch(() => {});
renderTop();
renderMap();
renderGroup();
