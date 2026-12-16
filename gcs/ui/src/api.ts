// Typed wrappers around the Tauri backend (a gRPC client of rs_core). Nothing here blocks: every call is a
// promise with a hard deadline enforced in Rust.
import { type Channel, invoke } from "@tauri-apps/api/core";
import type { ParamDiff } from "./param-edit";
import type { SignalBand, SignalSample } from "./signal";

export interface Telemetry {
  callsign: string; sysid: number; connected: boolean; link_state: string; mode: string; armed: boolean;
  lat_deg: number; lon_deg: number; alt_rel_m: number; alt_amsl_m: number; heading_deg: number;
  groundspeed_mps: number; climb_mps: number; battery_v: number; battery_pct: number; gps_fix: number;
  sats: number; hdop: number; ekf_ok: boolean; health: string; health_reasons: string[];
  heartbeat_age_ms: number; link_loss_pct: number; rtt_ms: number; last_statustext: string;
  safety_action: string; home_set: boolean; home_lat_deg: number; home_lon_deg: number; band_m: number;
  role: string; rx_msgs: number;
  /** GCS -> drone direction: BLOCKED = telemetry arrives but commands get no answer. */
  uplink_state: "UNKNOWN" | "OK" | "BLOCKED" | "";
}
export interface TelemetryBatch { vehicles: Telemetry[]; ts_unix_ms: number }
export interface RsEvent {
  seq: number; ts_unix_ms: number; type: string; severity: number; vehicle: string; correlation_id: string;
  command_id: string; actor: string; message: string; details_json: string;
}
export interface ErrorInfo { code: string; message: string; context: Record<string, string> }
export interface Ack {
  accepted: boolean; command_id?: string; correlation_id: string; sub_command_ids?: string[]; error?: ErrorInfo | null;
}
export interface MissionInfo { state: string; profile: string; uptime_s: number; dev: boolean }
export interface ConnectionInfo { state: "connecting" | "connected" | "disconnected" | "error"; addr: string; error?: string }

export type VehicleCmdKind = "arm" | "disarm" | "mode" | "takeoff" | "goto" | "hold" | "rtl" | "land" | "servo" | "set_param";
export interface VehicleCmd {
  kind: VehicleCmdKind; vehicle: string; confirmed?: boolean; force?: boolean; alt_m?: number; mode?: string;
  lat?: number; lon?: number; bypass?: boolean; channel?: number; pwm?: number; name?: string; value?: number;
}
export type MissionCmdKind = "abort_hold" | "abort_land" | "recall";
export interface DevCmd {
  kind: "failsafe" | "clear_failsafes" | "fault" | "clear_faults" | "log_level";
  vehicle?: string; failsafe?: string; duration_s?: number; loss_pct?: number; delay_ms?: number; jitter_ms?: number;
  blackout?: boolean; direction?: string; level?: string; module?: string;
}

export interface VehicleInfo { callsign: string; sysid: number; role: string; band_m: number; kit_slots: number }
export interface Target {
  id: number; lat_deg: number; lon_deg: number; sigma_m: number; status: string; n_obs: number; confidence: number;
  note: string; task_id: number; updated_unix_ms: number;
}
export interface PhaseStamp { phase: string; ts_unix_ms: number }
export interface DeliveryTask {
  task_id: number; target_id: number; vehicle: string; sysid: number; lat_deg: number; lon_deg: number;
  drop_alt_m: number; cruise_alt_m: number; expiry_s: number; phase: string; reason: string; kits_mask: number;
  actor: string; created_unix_ms: number; updated_unix_ms: number; is_final: boolean; history: PhaseStamp[];
}
export interface TargetReport {
  scout: string; sysid: number; track_id: number; report_seq: number; lat_deg: number; lon_deg: number;
  sigma_m: number; confidence: number; n_obs: number; received_unix_ms: number;
}
export interface ModuleStatus {
  vehicle: string; sysid: number; role: string; health: number; state: number; uptime_s: number; version: number; age_s: number;
  /** Survey pipeline command: what the operator asked last ("" = nothing), whether the drone confirmed it, sends so far. */
  want: string; want_confirmed: boolean; want_attempts: number;
}
export interface Board {
  targets: Target[]; tasks: DeliveryTask[]; reports: TargetReport[]; modules: ModuleStatus[]; auto_dispatch: boolean;
}
export interface DiscoveredSystem {
  sysid: number; compid: number; heard_on: string; endpoint: string; mav_type: number; autopilot: number;
  messages: number; last_seen_age_s: number;
}
export interface AddVehicleReq {
  callsign: string; sysid: number; role: "scout" | "delivery"; udp_port: number; udp_remote?: string; band_m: number;
  kits?: Array<{ slot: number; servo_channel: number }>;
}
export type Diagnostics =
  | { ok: true; data: { hints: string[]; [k: string]: unknown } }
  | { ok: false; error?: ErrorInfo | null };
/** The fleet's geofence; corners in order, empty polygon = none. */
export interface Geofence { polygon: Array<{ lat_deg: number; lon_deg: number }>; max_alt_m: number }
export type CheckResult = "PASS" | "WARN" | "FAIL" | "UNKNOWN";
export interface PreflightCheck { id: string; label: string; result: CheckResult; detail: string }
export type PreflightReport =
  | { ok: true; result: CheckResult; checks: PreflightCheck[] }
  | { ok: false; error?: ErrorInfo | null };
/** A drone's parameters as the core last read them; `params` is filled only when asked for. */
export type ParamList =
  | { ok: true; state: "NONE" | "LOADING" | "READY"; received: number; expected: number; age_s: number; last_error: string;
      params: Array<{ name: string; value: number }> }
  | { ok: false; error?: ErrorInfo | null };
export type ParamComparison = { ok: true; diffs: ParamDiff[]; compared: number } | { ok: false; error?: ErrorInfo | null };
export interface SignalData { samples: SignalSample[]; bands: SignalBand[]; first_seq: number }
export type TargetCmd =
  | { kind: "dispatch"; vehicle: string; target_id: number; lat: number; lon: number; drop_alt_m?: number }
  | { kind: "abort"; task_id: number }
  | { kind: "auto"; on: boolean }
  | { kind: "module"; vehicle: string; module: "survey"; on: boolean };

/** rs_air health bits (RS_MODULE_STATUS.health), see docs/protocol.md. */
/** One waypoint of a core route (rs.v1.Waypoint). */
export interface RouteWaypoint { lat_deg: number; lon_deg: number; alt_rel_m: number; hold_s: number }
/** A route as listed by rs_core's RouteService (polled at 1 Hz). `on_end`: 0 hold, 1 RTL, 2 land. */
export interface Route {
  route_id: number; vehicle: string; waypoints: RouteWaypoint[]; current: number;
  state: "ACTIVE" | "PAUSED" | "DONE" | "ABORTED"; reason: string; on_end: number; acceptance_m: number;
  source: string; actor: string; created_unix_ms: number; updated_unix_ms: number; distance_to_next_m: number;
}
export type RouteCmdKind = "pause" | "resume" | "cancel";
export const ROUTE_END = ["hold", "RTL", "land"];

export const MODULE_HEALTH: Array<[number, string]> = [[1, "FC link"], [2, "GCS heard"], [4, "detector"], [8, "payload"], [16, "LoRa"]];

/** One MAVLink console output line (Rust `console::ConsoleLine`). END closes the run; its text is the reason
 *  when the call broke off (empty when rs_core finished it). */
export interface ConsoleLine { kind: "INFO" | "RESULT" | "ERROR" | "MESSAGE" | "END"; text: string; ts_unix_ms: number }

/** Receiver state for one drone's video (Rust `stream::StreamStats`). */
export interface StreamStats {
  callsign: string; port: number; state: "waiting" | "live" | "stalled" | "error"; rx_kbps: number; fps: number;
  last_packet_age_s: number | null; source: string | null; error: string | null;
}

export const api = {
  vehicle: (cmd: VehicleCmd) => invoke<Ack>("vehicle_command", { cmd }),
  mission: (kind: MissionCmdKind) => invoke<Ack>("mission_command", { kind }),
  dev: (cmd: DevCmd) => invoke<Ack>("dev_command", { cmd }),
  getParam: (vehicle: string, name: string) =>
    invoke<{ ok: boolean; name: string; value: number; error?: ErrorInfo | null }>("get_param", { vehicle, name }),
  /** Move a drone's home, where RTL and its failsafes go; the home altitude stays. */
  setHome: (vehicle: string, lat: number, lon: number, confirmed: boolean) => invoke<Ack>("set_home", { vehicle, lat, lon, confirmed }),
  /** Read every parameter of a disarmed drone into the core; follow it with listParams. */
  fetchParams: (vehicle: string) => invoke<Ack>("fetch_params", { vehicle }),
  listParams: (vehicle: string, withValues: boolean) => invoke<ParamList>("list_params", { vehicle, withValues }),
  /** What a .param text or a saved preset would change. */
  compareParams: (vehicle: string, wanted: { text?: string; preset?: string }) =>
    invoke<ParamComparison>("compare_params", { vehicle, text: wanted.text ?? "", preset: wanted.preset ?? "" }),
  /** Write several parameters; the outcome is a ParamsApplied event. */
  setParams: (vehicle: string, params: Array<{ name: string; value: number }>, confirmed: boolean) =>
    invoke<Ack>("set_params", { vehicle, params, confirmed }),
  paramPresets: () => invoke<string[]>("param_presets"),
  saveParamPreset: (vehicle: string, name: string, overwrite: boolean) => invoke<Ack>("save_param_preset", { vehicle, name, overwrite }),
  /** Restart a disarmed drone's autopilot. */
  reboot: (vehicle: string, confirmed: boolean) => invoke<Ack>("reboot", { vehicle, confirmed }),
  /** Change a drone's MAVLink ID: writes it, restarts the autopilot if needed, moves the fleet entry. Up to ~100 s. */
  changeSysid: (vehicle: string, sysid: number, save: boolean, confirmed: boolean) =>
    invoke<Ack>("change_sysid", { vehicle, sysid, save, confirmed }),
  gcsSysid: () => invoke<number>("gcs_sysid"),
  /** Change this ground station's own ID in fleet.yaml and every connected drone; needs a restart of rs_core. */
  changeGcsSysid: (sysid: number, confirmed: boolean) => invoke<Ack>("change_gcs_sysid", { sysid, confirmed }),
  signal: (afterSeq: number, vehicle: string, bandWidthM: number) => invoke<SignalData>("get_signal", { afterSeq, vehicle, bandWidthM }),
  clearSignal: () => invoke<Ack>("clear_signal"),
  dump: () => invoke<string>("dump_state"),
  addVehicle: (req: AddVehicleReq) => invoke<Ack>("add_vehicle", { req }),
  removeVehicle: (vehicle: string, force: boolean) => invoke<Ack>("remove_vehicle", { vehicle, force }),
  diagnostics: (vehicle: string) => invoke<Diagnostics>("diagnostics", { vehicle }),
  getGeofence: () => invoke<Geofence>("get_geofence"),
  /** Use a new geofence now; `save` also writes the core's policy.yaml. */
  setGeofence: (fence: Geofence, save: boolean, confirmed: boolean) =>
    invoke<Ack>("set_geofence", { req: { polygon: fence.polygon, max_alt_m: fence.max_alt_m, save, confirmed } }),
  /** Write the current polygon to one disarmed drone's autopilot; the outcome is an OperationResult event. */
  uploadGeofence: (vehicle: string, confirmed: boolean) => invoke<Ack>("upload_geofence", { vehicle, confirmed }),
  /** Pre-flight checklist; reads autopilot parameters, so it can take several seconds. */
  preflight: (vehicle: string) => invoke<PreflightReport>("preflight", { vehicle }),
  discovered: () => invoke<DiscoveredSystem[]>("discovered"),
  exportFleet: () => invoke<string>("export_fleet"),
  gotoGroup: (req: { vehicles: string; lat: number; lon: number; alt_m?: number; spacing_m?: number; confirmed?: boolean }) =>
    invoke<Ack>("goto_group", { req }),
  /** Fly `waypoints` in order (rs_core checks them against the geofence); `on_end`: 0 hold, 1 RTL, 2 land. */
  followRoute: (vehicle: string, waypoints: RouteWaypoint[], on_end: number, confirmed: boolean) =>
    invoke<Ack & { route_id?: number }>("follow_route", { req: { vehicle, waypoints, on_end, confirmed } }),
  route: (kind: RouteCmdKind, route_id: number) => invoke<Ack>("route_command", { cmd: { kind, route_id } }),
  target: (cmd: TargetCmd) => invoke<Ack & { task_id?: number }>("target_command", { cmd }),
  /** Listen for one drone's video; each JPEG frame arrives on `onFrame`. Resolves to the UDP port. */
  streamOpen: (callsign: string, sysid: number, maxHeight: number, fps: number, onFrame: Channel<ArrayBuffer>) =>
    invoke<number>("stream_open", { callsign, sysid, maxHeight, fps, onFrame }),
  streamClose: (callsign: string) => invoke<void>("stream_close", { callsign }),
  streamStats: () => invoke<StreamStats[]>("stream_stats"),
  /** Run one console line (grammar: `help`) on a drone. Resolves to a run id for `consoleStop`. */
  consoleRun: (vehicle: string, line: string, confirmed: boolean, onOutput: Channel<ConsoleLine>) =>
    invoke<number>("console_run", { vehicle, line, confirmed, onOutput }),
  /** Stop a console run (e.g. `watch`). Resolves to false if it had already ended. */
  consoleStop: (id: number) => invoke<boolean>("console_stop", { id }),
  setCoreAddr: (addr: string) => invoke<void>("set_core_addr", { addr }),
  coreAddr: () => invoke<string>("core_addr"),
  ready: () => invoke<void>("ui_ready"),
  log: (level: "info" | "error", msg: string) => invoke<void>("ui_log", { level, msg }).catch(() => {}),
};

export function describeError(e: ErrorInfo | null | undefined): string {
  if (!e) return "unknown error";
  const ctx = Object.entries(e.context ?? {}).map(([k, v]) => `${k}=${v}`).join(" ");
  return `${e.code}: ${e.message}${ctx ? ` [${ctx}]` : ""}`;
}
