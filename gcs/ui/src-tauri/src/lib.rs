//! RescueSwarm GCS UI backend. A thin gRPC client of rs_core:
//!  * a connection manager keeps one channel alive (auto-reconnect) and pushes telemetry, events and mission
//!    state to the webview as Tauri events;
//!  * commands are async with a hard per-RPC deadline, so the UI thread is never blocked and a dead core can
//!    never freeze the window. Results come back as typed acks; outcomes arrive later as events.

use std::sync::Arc;
use std::time::Duration;

use serde::Deserialize;
use serde_json::{json, Value};
use tauri::{AppHandle, Emitter, Manager, State};
use tokio::sync::{watch, RwLock};
use tonic::transport::{Channel, Endpoint};
use tonic::Request;

pub mod console;
pub mod stream;

pub mod pb {
    tonic::include_proto!("rs.v1");
}

use pb::console_service_client::ConsoleServiceClient;
use pb::dev_service_client::DevServiceClient;
use pb::event_service_client::EventServiceClient;
use pb::fleet_service_client::FleetServiceClient;
use pb::mission_service_client::MissionServiceClient;
use pb::route_service_client::RouteServiceClient;
use pb::target_service_client::TargetServiceClient;
use pb::vehicle_service_client::VehicleServiceClient;

const RPC_TIMEOUT: Duration = Duration::from_secs(5);

struct Core {
    addr: RwLock<String>,
    channel: RwLock<Option<Channel>>,
    actor: String,
    reconnect: watch::Sender<u64>,
}

type CoreState<'a> = State<'a, Arc<Core>>;

impl Core {
    async fn channel(&self) -> Result<Channel, String> {
        self.channel
            .read()
            .await
            .clone()
            .ok_or_else(|| "not connected to rs_core".to_string())
    }

    fn request<T>(&self, msg: T, corr: &str) -> Request<T> {
        let mut r = self.stream_request(msg, corr);
        r.set_timeout(RPC_TIMEOUT);
        r
    }

    /// A request without a deadline, for server streams that last until cancelled.
    fn stream_request<T>(&self, msg: T, corr: &str) -> Request<T> {
        let mut r = Request::new(msg);
        let md = r.metadata_mut();
        if let Ok(v) = self.actor.parse() {
            md.insert("x-rs-actor", v);
        }
        if let Ok(v) = corr.parse() {
            md.insert("x-rs-correlation-id", v);
        }
        r
    }
}

fn new_corr() -> String {
    format!("ui-{}", &uuid::Uuid::new_v4().simple().to_string()[..12])
}

fn status_err(s: tonic::Status) -> String {
    format!("{:?}: {}", s.code(), s.message())
}

fn error_json(e: &pb::ErrorInfo) -> Value {
    let code = pb::ErrorCode::try_from(e.code)
        .map(|c| c.as_str_name().trim_start_matches("EC_").to_string())
        .unwrap_or_else(|_| e.code.to_string());
    json!({ "code": code, "message": e.message, "context": e.context })
}

fn ack_json(ack: pb::CommandAck, corr: &str) -> Value {
    json!({
        "accepted": ack.accepted,
        "command_id": ack.command_id,
        "correlation_id": if ack.correlation_id.is_empty() { corr.to_string() } else { ack.correlation_id },
        "sub_command_ids": ack.sub_command_ids,
        "error": ack.error.as_ref().map(error_json),
    })
}

fn vref(v: &str) -> Option<pb::VehicleRef> {
    Some(pb::VehicleRef { vehicle: v.to_string() })
}

// ------------------------------------------------------------------------------------------ connection
async fn connection_manager(app: AppHandle, core: Arc<Core>) {
    let mut rx = core.reconnect.subscribe();
    loop {
        let addr = core.addr.read().await.clone();
        let _ = app.emit("connection", json!({ "state": "connecting", "addr": addr }));
        let ep = match Endpoint::from_shared(format!("http://{addr}")) {
            Ok(ep) => ep.connect_timeout(Duration::from_secs(2)).tcp_nodelay(true),
            Err(e) => {
                let _ = app.emit("connection", json!({ "state": "error", "addr": addr, "error": e.to_string() }));
                let _ = rx.changed().await;
                continue;
            }
        };
        match ep.connect().await {
            Ok(ch) => {
                *core.channel.write().await = Some(ch.clone());
                let _ = app.emit("connection", json!({ "state": "connected", "addr": addr }));
                tokio::select! {
                    r = stream_telemetry(&app, ch.clone()) => log::warn!("telemetry stream ended: {r:?}"),
                    r = stream_events(&app, ch.clone()) => log::warn!("event stream ended: {r:?}"),
                    r = poll_mission(&app, ch.clone()) => log::warn!("mission poll ended: {r:?}"),
                    r = poll_board(&app, ch.clone()) => log::warn!("board poll ended: {r:?}"),
                    _ = rx.changed() => {}
                }
                *core.channel.write().await = None;
                let _ = app.emit("connection", json!({ "state": "disconnected", "addr": addr }));
            }
            Err(e) => {
                let _ = app.emit("connection", json!({ "state": "disconnected", "addr": addr, "error": e.to_string() }));
            }
        }
        tokio::select! {
            _ = tokio::time::sleep(Duration::from_secs(1)) => {}
            _ = rx.changed() => {}
        }
    }
}

async fn stream_telemetry(app: &AppHandle, ch: Channel) -> Result<(), String> {
    let mut c = FleetServiceClient::new(ch);
    let mut s = c
        .stream_telemetry(pb::TelemetryFilter { vehicles: vec![], rate_hz: 4.0 })
        .await
        .map_err(status_err)?
        .into_inner();
    while let Some(b) = s.message().await.map_err(status_err)? {
        let _ = app.emit("telemetry", &b);
    }
    Ok(())
}

async fn stream_events(app: &AppHandle, ch: Channel) -> Result<(), String> {
    let mut c = EventServiceClient::new(ch);
    let f = pb::EventFilter { replay_last: 300, types: vec![], vehicle: String::new(), min_severity: 0 };
    let mut s = c.subscribe(f).await.map_err(status_err)?.into_inner();
    while let Some(e) = s.message().await.map_err(status_err)? {
        let _ = app.emit("rs-event", &e);
    }
    Ok(())
}

async fn poll_mission(app: &AppHandle, ch: Channel) -> Result<(), String> {
    let mut c = MissionServiceClient::new(ch.clone());
    let mut dev = DevServiceClient::new(ch);
    // Probe once whether the dev service is exposed (profile-gated on the core).
    let mut probe = Request::new(pb::Empty {});
    probe.set_timeout(RPC_TIMEOUT);
    let dev_available = dev.dump_state(probe).await.is_ok();
    loop {
        let mut r = Request::new(pb::Empty {});
        r.set_timeout(RPC_TIMEOUT);
        let s = c.get_state(r).await.map_err(status_err)?.into_inner();
        let _ = app.emit(
            "mission",
            json!({ "state": s.state, "profile": s.profile, "uptime_s": s.uptime_s, "dev": dev_available }),
        );
        tokio::time::sleep(Duration::from_secs(1)).await;
    }
}

/// Targets, delivery tasks, rs_air module status, the fleet list (runtime adds/removes) and routes at 1 Hz.
async fn poll_board(app: &AppHandle, ch: Channel) -> Result<(), String> {
    let mut t = TargetServiceClient::new(ch.clone());
    let mut f = FleetServiceClient::new(ch.clone());
    let mut rt = RouteServiceClient::new(ch);
    loop {
        let mut r = Request::new(pb::Empty {});
        r.set_timeout(RPC_TIMEOUT);
        let b = t.get_board(r).await.map_err(status_err)?.into_inner();
        let _ = app.emit("board", &b);
        let mut r = Request::new(pb::Empty {});
        r.set_timeout(RPC_TIMEOUT);
        let l = f.list_vehicles(r).await.map_err(status_err)?.into_inner();
        let _ = app.emit("fleet", &l.vehicles);
        let mut r = Request::new(pb::Empty {});
        r.set_timeout(RPC_TIMEOUT);
        let routes = rt.list_routes(r).await.map_err(status_err)?.into_inner();
        let _ = app.emit("routes", &routes.routes);
        tokio::time::sleep(Duration::from_secs(1)).await;
    }
}

// ------------------------------------------------------------------------------------------ commands
fn need<T>(o: Option<T>, what: &str) -> Result<T, String> {
    o.ok_or_else(|| format!("{what} is required"))
}

#[derive(Deserialize)]
struct VehicleCmd {
    kind: String,
    vehicle: String,
    #[serde(default)]
    confirmed: bool,
    #[serde(default)]
    force: bool,
    alt_m: Option<f32>,
    mode: Option<String>,
    lat: Option<f64>,
    lon: Option<f64>,
    #[serde(default)]
    bypass: bool,
    channel: Option<u32>,
    pwm: Option<u32>,
    name: Option<String>,
    value: Option<f64>,
}

#[tauri::command]
async fn vehicle_command(core: CoreState<'_>, cmd: VehicleCmd) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let v = vref(&cmd.vehicle);
    let ack = match cmd.kind.as_str() {
        "arm" => c.arm(core.request(pb::ArmRequest { vehicle: v, force: cmd.force, confirmed: cmd.confirmed }, &corr)).await,
        "disarm" => c.disarm(core.request(pb::ArmRequest { vehicle: v, force: cmd.force, confirmed: cmd.confirmed }, &corr)).await,
        "mode" => {
            let mode = need(cmd.mode, "mode")?;
            c.set_mode(core.request(pb::SetModeRequest { vehicle: v, mode, confirmed: cmd.confirmed }, &corr)).await
        }
        "takeoff" => {
            let alt_m = need(cmd.alt_m, "alt_m")?;
            c.takeoff(core.request(pb::TakeoffRequest { vehicle: v, alt_m, confirmed: cmd.confirmed }, &corr)).await
        }
        "goto" => {
            let target = pb::GeoPoint {
                lat_deg: need(cmd.lat, "lat")?,
                lon_deg: need(cmd.lon, "lon")?,
                alt_m: need(cmd.alt_m, "alt_m")?,
                frame: pb::AltFrame::AltRelHome as i32,
            };
            c.goto_position(core.request(
                pb::GotoRequest { vehicle: v, target: Some(target), bypass_checks: cmd.bypass, confirmed: cmd.confirmed },
                &corr,
            ))
            .await
        }
        "hold" => c.hold(core.request(pb::SimpleVehicleRequest { vehicle: v, confirmed: cmd.confirmed }, &corr)).await,
        "rtl" => c.return_to_launch(core.request(pb::SimpleVehicleRequest { vehicle: v, confirmed: cmd.confirmed }, &corr)).await,
        "land" => c.land(core.request(pb::SimpleVehicleRequest { vehicle: v, confirmed: cmd.confirmed }, &corr)).await,
        "servo" => {
            let req = pb::ServoRequest {
                vehicle: v,
                channel: need(cmd.channel, "channel")?,
                pwm: need(cmd.pwm, "pwm")?,
                confirmed: cmd.confirmed,
            };
            c.set_servo(core.request(req, &corr)).await
        }
        "set_param" => {
            let req = pb::SetParamRequest {
                vehicle: v,
                name: need(cmd.name, "name")?,
                value: need(cmd.value, "value")?,
                confirmed: cmd.confirmed,
            };
            c.set_param(core.request(req, &corr)).await
        }
        other => return Err(format!("unknown vehicle command '{other}'")),
    }
    .map_err(status_err)?
    .into_inner();
    Ok(ack_json(ack, &corr))
}

#[tauri::command]
async fn get_param(core: CoreState<'_>, vehicle: String, name: String) -> Result<Value, String> {
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let mut r = core.request(pb::ParamRequest { vehicle: vref(&vehicle), name }, "");
    r.set_timeout(Duration::from_secs(12)); // waits for the vehicle (core retries for ~6 s)
    let p = c.get_param(r).await.map_err(status_err)?.into_inner();
    Ok(json!({ "ok": p.ok, "name": p.name, "value": p.value, "error": p.error.as_ref().map(error_json) }))
}

/// Moves one drone's home (RTL and failsafe destination); its altitude stays.
#[tauri::command]
async fn set_home(core: CoreState<'_>, vehicle: String, lat: f64, lon: f64, confirmed: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let msg = pb::SetHomeRequest { vehicle: vref(&vehicle), lat_deg: lat, lon_deg: lon, confirmed };
    let ack = c.set_home(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

// ---- parameter editor
/// Reads every parameter of one drone into the core; the outcome arrives as an event.
#[tauri::command]
async fn fetch_params(core: CoreState<'_>, vehicle: String) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let msg = pb::SimpleVehicleRequest { vehicle: vref(&vehicle), confirmed: false };
    let ack = c.fetch_params(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

#[tauri::command]
async fn list_params(core: CoreState<'_>, vehicle: String, with_values: bool) -> Result<Value, String> {
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let msg = pb::ParamListRequest { vehicle: vref(&vehicle), with_values };
    let l = c.list_params(core.request(msg, "")).await.map_err(status_err)?.into_inner();
    if !l.ok {
        return Ok(json!({ "ok": false, "error": l.error.as_ref().map(error_json) }));
    }
    serde_json::to_value(l).map_err(|e| e.to_string())
}

/// What a saved preset or, if `preset` is empty, the text of a .param file would change on a drone.
#[tauri::command]
async fn compare_params(core: CoreState<'_>, vehicle: String, text: String, preset: String) -> Result<Value, String> {
    use pb::compare_params_request::Wanted;
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let wanted = if preset.is_empty() { Wanted::Text(text) } else { Wanted::Preset(preset) };
    let msg = pb::CompareParamsRequest { vehicle: vref(&vehicle), wanted: Some(wanted) };
    let r = c.compare_params(core.request(msg, "")).await.map_err(status_err)?.into_inner();
    if !r.ok {
        return Ok(json!({ "ok": false, "error": r.error.as_ref().map(error_json) }));
    }
    serde_json::to_value(r).map_err(|e| e.to_string())
}

#[derive(Deserialize)]
struct ParamIn {
    name: String,
    value: f32,
}

/// Writes several parameters to one disarmed drone; the outcome is a ParamsApplied event.
#[tauri::command]
async fn set_params(core: CoreState<'_>, vehicle: String, params: Vec<ParamIn>, confirmed: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let params = params.into_iter().map(|p| pb::ParamEntry { name: p.name, value: p.value }).collect();
    let msg = pb::SetParamsRequest { vehicle: vref(&vehicle), params, confirmed };
    let ack = c.set_params(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

#[tauri::command]
async fn param_presets(core: CoreState<'_>) -> Result<Vec<String>, String> {
    let mut c = VehicleServiceClient::new(core.channel().await?);
    Ok(c.list_param_presets(core.request(pb::Empty {}, "")).await.map_err(status_err)?.into_inner().names)
}

#[tauri::command]
async fn save_param_preset(core: CoreState<'_>, vehicle: String, name: String, overwrite: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let msg = pb::SaveParamPresetRequest { vehicle: vref(&vehicle), name, overwrite };
    let ack = c.save_param_preset(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

/// Restarts one disarmed drone's autopilot.
#[tauri::command]
async fn reboot(core: CoreState<'_>, vehicle: String, confirmed: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = VehicleServiceClient::new(core.channel().await?);
    let msg = pb::SimpleVehicleRequest { vehicle: vref(&vehicle), confirmed };
    let ack = c.reboot(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

// ---- MAVLink IDs and the signal map
#[tauri::command]
async fn change_sysid(core: CoreState<'_>, vehicle: String, sysid: u32, save: bool, confirmed: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let msg = pb::ChangeSysidRequest { vehicle: vref(&vehicle), sysid, save, confirmed };
    let ack = c.change_sysid(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

#[tauri::command]
async fn gcs_sysid(core: CoreState<'_>) -> Result<u32, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    Ok(c.list_vehicles(core.request(pb::Empty {}, "")).await.map_err(status_err)?.into_inner().gcs_sysid)
}

#[tauri::command]
async fn change_gcs_sysid(core: CoreState<'_>, sysid: u32, confirmed: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let msg = pb::ChangeGcsSysidRequest { sysid, confirmed };
    let ack = c.change_gcs_sysid(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

#[tauri::command]
async fn get_signal(core: CoreState<'_>, after_seq: u64, vehicle: String, band_width_m: f32) -> Result<Value, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    let msg = pb::SignalRequest { after_seq, vehicle, band_width_m };
    let d = c.get_signal(core.request(msg, "")).await.map_err(status_err)?.into_inner();
    serde_json::to_value(d).map_err(|e| e.to_string())
}

#[tauri::command]
async fn clear_signal(core: CoreState<'_>) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let ack = c.clear_signal(core.request(pb::Empty {}, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

/// Runs one MAVLink console line on `vehicle`; output lines (then one END) arrive on `on_output`.
/// Returns a run id for `console_stop`.
#[tauri::command]
async fn console_run(
    core: CoreState<'_>,
    runs: State<'_, Arc<console::ConsoleRuns>>,
    vehicle: String,
    line: String,
    confirmed: bool,
    on_output: tauri::ipc::Channel<console::ConsoleLine>,
) -> Result<u64, String> {
    console::check_input(&vehicle, &line)?;
    let mut c = ConsoleServiceClient::new(core.channel().await?);
    let req = core.stream_request(pb::ConsoleRequest { vehicle, line, confirmed }, &new_corr());
    let runs = runs.inner().clone();
    let id = runs.next_id();
    let task_runs = runs.clone();
    let task = tauri::async_runtime::spawn(async move {
        let end = match c.run(req).await {
            Ok(resp) => {
                let mut stream = resp.into_inner();
                loop {
                    match stream.message().await {
                        Ok(Some(o)) => {
                            if on_output.send(o.into()).is_err() {
                                break String::new(); // the page went away
                            }
                        }
                        Ok(None) => break String::new(),
                        Err(s) => break status_err(s),
                    }
                }
            }
            Err(s) => status_err(s),
        };
        task_runs.remove(id);
        let _ = on_output.send(console::ConsoleLine::end(end));
    });
    let handle = task.inner().abort_handle();
    runs.insert(id, handle.clone());
    if handle.is_finished() {
        runs.remove(id); // it ended before it was registered, so its own remove() missed
    }
    Ok(id)
}

/// Stops a console run (for `watch`). Returns false if it had already ended.
#[tauri::command]
fn console_stop(runs: State<'_, Arc<console::ConsoleRuns>>, id: u64) -> bool {
    runs.stop(id)
}

#[tauri::command]
async fn mission_command(core: CoreState<'_>, kind: String) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = MissionServiceClient::new(core.channel().await?);
    let ack = match kind.as_str() {
        "abort_hold" => c.abort(core.request(pb::AbortRequest { kind: pb::AbortKind::HoldAll as i32 }, &corr)).await,
        "abort_land" => c.abort(core.request(pb::AbortRequest { kind: pb::AbortKind::LandAll as i32 }, &corr)).await,
        "recall" => c.recall_all(core.request(pb::Empty {}, &corr)).await,
        other => return Err(format!("unknown mission command '{other}'")),
    }
    .map_err(status_err)?
    .into_inner();
    Ok(ack_json(ack, &corr))
}

#[derive(Deserialize)]
struct DevCmd {
    kind: String,
    #[serde(default)]
    vehicle: String,
    failsafe: Option<String>,
    duration_s: Option<f32>,
    loss_pct: Option<f32>,
    delay_ms: Option<u32>,
    jitter_ms: Option<u32>,
    #[serde(default)]
    blackout: bool,
    direction: Option<String>,
    level: Option<String>,
    module: Option<String>,
}

#[tauri::command]
async fn dev_command(core: CoreState<'_>, cmd: DevCmd) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = DevServiceClient::new(core.channel().await?);
    let ack = match cmd.kind.as_str() {
        "failsafe" => {
            let name = cmd.failsafe.unwrap_or_default().to_uppercase();
            let kind = pb::FailsafeKind::from_str_name(&name).ok_or_else(|| format!("unknown failsafe '{name}'"))?;
            let req = pb::FailsafeInjection { vehicle: vref(&cmd.vehicle), kind: kind as i32, duration_s: cmd.duration_s.unwrap_or(30.0) };
            c.inject_failsafe(core.request(req, &corr)).await
        }
        "clear_failsafes" => c.clear_failsafes(core.request(pb::VehicleRef { vehicle: cmd.vehicle.clone() }, &corr)).await,
        "fault" => {
            let dir = cmd.direction.unwrap_or_else(|| "BOTH".into()).to_uppercase();
            let direction = pb::FaultDirection::from_str_name(&dir).ok_or_else(|| format!("unknown direction '{dir}'"))?;
            let req = pb::FaultSpec {
                vehicle: vref(if cmd.vehicle.is_empty() { "all" } else { &cmd.vehicle }),
                transport: "ip".into(),
                loss_pct: cmd.loss_pct.unwrap_or(0.0),
                delay_ms: cmd.delay_ms.unwrap_or(0),
                jitter_ms: cmd.jitter_ms.unwrap_or(0),
                blackout: cmd.blackout,
                direction: direction as i32,
                duration_s: cmd.duration_s.unwrap_or(30.0),
            };
            c.inject_fault(core.request(req, &corr)).await
        }
        "clear_faults" => c.clear_faults(core.request(pb::Empty {}, &corr)).await,
        "log_level" => {
            let req = pb::LogLevelRequest { module: cmd.module.unwrap_or_default(), level: cmd.level.unwrap_or_else(|| "info".into()) };
            c.set_log_level(core.request(req, &corr)).await.map_err(status_err)?;
            return Ok(json!({ "accepted": true, "correlation_id": corr }));
        }
        other => return Err(format!("unknown dev command '{other}'")),
    }
    .map_err(status_err)?
    .into_inner();
    Ok(ack_json(ack, &corr))
}

#[tauri::command]
async fn dump_state(core: CoreState<'_>) -> Result<String, String> {
    let mut c = DevServiceClient::new(core.channel().await?);
    let d = c.dump_state(core.request(pb::Empty {}, "")).await.map_err(status_err)?.into_inner();
    Ok(d.json)
}

#[tauri::command]
async fn list_vehicles(core: CoreState<'_>) -> Result<Value, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    let l = c.list_vehicles(core.request(pb::Empty {}, "")).await.map_err(status_err)?.into_inner();
    serde_json::to_value(l.vehicles).map_err(|e| e.to_string())
}

#[derive(Deserialize)]
struct KitSlotIn {
    slot: u32,
    servo_channel: u32,
}

#[derive(Deserialize)]
struct AddVehicleIn {
    callsign: String,
    sysid: u32,
    role: String,
    udp_port: u32,
    #[serde(default)]
    udp_remote: String,
    band_m: f32,
    #[serde(default)]
    kits: Vec<KitSlotIn>,
}

/// Add a drone to the running core. Values are validated by the core (typed error in the ack).
#[tauri::command]
async fn add_vehicle(core: CoreState<'_>, req: AddVehicleIn) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let msg = pb::AddVehicleRequest {
        callsign: req.callsign,
        sysid: req.sysid,
        role: req.role,
        udp_port: req.udp_port,
        udp_remote: req.udp_remote,
        band_m: req.band_m,
        kits: req
            .kits
            .into_iter()
            .map(|k| pb::KitSlot { slot: k.slot, servo_channel: k.servo_channel, release_pwm: 0, locked_pwm: 0 })
            .collect(),
    };
    let ack = c.add_vehicle(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

#[tauri::command]
async fn remove_vehicle(core: CoreState<'_>, vehicle: String, force: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let msg = pb::RemoveVehicleRequest { vehicle: vref(&vehicle), force };
    let ack = c.remove_vehicle(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

/// Connection diagnostics for one drone: the core's JSON (link, adapter, rs_air module, hints).
#[tauri::command]
async fn diagnostics(core: CoreState<'_>, vehicle: String) -> Result<Value, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    let d = c
        .get_diagnostics(core.request(pb::DiagnosticsRequest { vehicle: vref(&vehicle) }, ""))
        .await
        .map_err(status_err)?
        .into_inner();
    if !d.ok {
        return Ok(json!({ "ok": false, "error": d.error.as_ref().map(error_json) }));
    }
    let data: Value = serde_json::from_str(&d.json).map_err(|e| format!("bad diagnostics from core: {e}"))?;
    Ok(json!({ "ok": true, "data": data }))
}

#[tauri::command]
async fn get_geofence(core: CoreState<'_>) -> Result<Value, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    let f = c.get_geofence(core.request(pb::Empty {}, "")).await.map_err(status_err)?.into_inner();
    serde_json::to_value(f).map_err(|e| e.to_string())
}

#[derive(Deserialize)]
struct FenceVertexIn {
    lat_deg: f64,
    lon_deg: f64,
}

#[derive(Deserialize)]
struct SetGeofenceIn {
    polygon: Vec<FenceVertexIn>,
    max_alt_m: f64,
    save: bool,
    confirmed: bool,
}

/// Replaces the fleet geofence (the core validates it); `save` also writes the core's policy.yaml.
#[tauri::command]
async fn set_geofence(core: CoreState<'_>, req: SetGeofenceIn) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let polygon = req.polygon.iter().map(|v| pb::FenceVertex { lat_deg: v.lat_deg, lon_deg: v.lon_deg }).collect();
    let msg = pb::SetGeofenceRequest {
        fence: Some(pb::Geofence { polygon, max_alt_m: req.max_alt_m }),
        save: req.save,
        confirmed: req.confirmed,
    };
    let ack = c.set_geofence(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

/// Writes the current geofence polygon to one drone's autopilot; the outcome arrives as an event.
#[tauri::command]
async fn upload_geofence(core: CoreState<'_>, vehicle: String, confirmed: bool) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let msg = pb::UploadGeofenceRequest { vehicle: vref(&vehicle), confirmed };
    let ack = c.upload_geofence(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

/// Pre-flight checklist for one drone.
#[tauri::command]
async fn preflight(core: CoreState<'_>, vehicle: String) -> Result<Value, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    let mut r = core.request(pb::PreflightRequest { vehicle: vref(&vehicle) }, "");
    r.set_timeout(Duration::from_secs(12)); // reads parameters from the vehicle (the core gives up after 10 s)
    let p = c.run_preflight(r).await.map_err(status_err)?.into_inner();
    if !p.ok {
        return Ok(json!({ "ok": false, "error": p.error.as_ref().map(error_json) }));
    }
    Ok(json!({ "ok": true, "result": p.result, "checks": p.checks }))
}

#[tauri::command]
async fn discovered(core: CoreState<'_>) -> Result<Value, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    let l = c.list_discovered(core.request(pb::Empty {}, "")).await.map_err(status_err)?.into_inner();
    serde_json::to_value(l.systems).map_err(|e| e.to_string())
}

#[tauri::command]
async fn export_fleet(core: CoreState<'_>) -> Result<String, String> {
    let mut c = FleetServiceClient::new(core.channel().await?);
    Ok(c.export_fleet(core.request(pb::Empty {}, "")).await.map_err(status_err)?.into_inner().yaml)
}

#[derive(Deserialize)]
struct GotoGroupIn {
    vehicles: String,
    lat: f64,
    lon: f64,
    #[serde(default)]
    alt_m: f32,
    #[serde(default)]
    spacing_m: f32,
    #[serde(default)]
    confirmed: bool,
}

/// Several drones to one point, spread on a circle (alt 0 = each at its band).
#[tauri::command]
async fn goto_group(core: CoreState<'_>, req: GotoGroupIn) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = FleetServiceClient::new(core.channel().await?);
    let target = pb::GeoPoint { lat_deg: req.lat, lon_deg: req.lon, alt_m: req.alt_m, frame: pb::AltFrame::AltRelHome as i32 };
    let msg = pb::GotoGroupRequest {
        vehicles: req.vehicles,
        target: Some(target),
        spacing_m: req.spacing_m,
        bypass_checks: false,
        confirmed: req.confirmed,
    };
    let ack = c.goto_group(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    Ok(ack_json(ack, &corr))
}

#[derive(Deserialize)]
struct RouteCmd {
    kind: String,
    route_id: u32,
}

#[derive(Deserialize)]
struct RouteWaypoint {
    lat_deg: f64,
    lon_deg: f64,
    alt_rel_m: f32,
    hold_s: f32,
}

#[derive(Deserialize)]
struct FollowRouteCmd {
    vehicle: String,
    waypoints: Vec<RouteWaypoint>,
    on_end: i32,
    confirmed: bool,
}

/// Start a route planned on the map. rs_core checks every waypoint (count, fields, geofence) and that the
/// vehicle is armed in GUIDED; the answer carries `route_id`.
#[tauri::command]
async fn follow_route(core: CoreState<'_>, req: FollowRouteCmd) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = RouteServiceClient::new(core.channel().await?);
    let msg = pb::FollowRouteRequest {
        vehicle: req.vehicle,
        waypoints: req
            .waypoints
            .into_iter()
            .map(|w| pb::Waypoint { lat_deg: w.lat_deg, lon_deg: w.lon_deg, alt_rel_m: w.alt_rel_m, hold_s: w.hold_s })
            .collect(),
        on_end: req.on_end,
        source: "ui map".into(),
        confirmed: req.confirmed,
        ..Default::default()
    };
    let r = c.follow_route(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
    let mut out = ack_json(r.ack.unwrap_or_default(), &corr);
    out["route_id"] = json!(r.route_id);
    Ok(out)
}

/// Route controls: "pause", "resume", "cancel". Routes are started with `follow_route`, rs_planning or rsctl.
#[tauri::command]
async fn route_command(core: CoreState<'_>, cmd: RouteCmd) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = RouteServiceClient::new(core.channel().await?);
    let msg = pb::RouteRef { route_id: cmd.route_id };
    let ack = match cmd.kind.as_str() {
        "pause" => c.pause_route(core.request(msg, &corr)).await,
        "resume" => c.resume_route(core.request(msg, &corr)).await,
        "cancel" => c.cancel_route(core.request(msg, &corr)).await,
        other => return Err(format!("unknown route command '{other}'")),
    }
    .map_err(status_err)?
    .into_inner();
    Ok(ack_json(ack, &corr))
}

#[derive(Deserialize)]
struct TargetCmd {
    kind: String,
    #[serde(default)]
    vehicle: String,
    #[serde(default)]
    target_id: u32,
    lat: Option<f64>,
    lon: Option<f64>,
    #[serde(default)]
    drop_alt_m: f32,
    #[serde(default)]
    task_id: u32,
    #[serde(default)]
    on: bool,
    #[serde(default)]
    module: String,
}

/// Delivery commands: "dispatch", "abort" (a task) and "auto" (automatic dispatch by rs_mission), and "module" (switch
/// a scout's survey pipeline on or off; the core keeps sending it until the drone confirms).
#[tauri::command]
async fn target_command(core: CoreState<'_>, cmd: TargetCmd) -> Result<Value, String> {
    let corr = new_corr();
    let mut c = TargetServiceClient::new(core.channel().await?);
    match cmd.kind.as_str() {
        "dispatch" => {
            let msg = pb::DispatchRequest {
                vehicle: cmd.vehicle,
                target_id: cmd.target_id,
                lat_deg: need(cmd.lat, "lat")?,
                lon_deg: need(cmd.lon, "lon")?,
                drop_alt_m: cmd.drop_alt_m,
                expiry_s: 0,
            };
            let r = c.dispatch_delivery(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
            let mut v = ack_json(r.ack.unwrap_or_default(), &corr);
            v["task_id"] = json!(r.task_id);
            Ok(v)
        }
        "abort" => {
            let ack = c
                .abort_delivery(core.request(pb::AbortDeliveryRequest { task_id: cmd.task_id }, &corr))
                .await
                .map_err(status_err)?
                .into_inner();
            Ok(ack_json(ack, &corr))
        }
        "auto" => {
            let ack = c
                .set_auto_dispatch(core.request(pb::AutoDispatchRequest { on: cmd.on }, &corr))
                .await
                .map_err(status_err)?
                .into_inner();
            Ok(ack_json(ack, &corr))
        }
        "module" => {
            let msg = pb::SetModuleRequest { vehicle: cmd.vehicle, module: cmd.module, enable: cmd.on };
            let ack = c.set_module(core.request(msg, &corr)).await.map_err(status_err)?.into_inner();
            Ok(ack_json(ack, &corr))
        }
        other => Err(format!("unknown target command '{other}'")),
    }
}

#[tauri::command]
async fn set_core_addr(core: CoreState<'_>, addr: String) -> Result<(), String> {
    if addr.trim().is_empty() {
        return Err("address is empty".into());
    }
    *core.addr.write().await = addr.trim().to_string();
    core.reconnect.send_modify(|n| *n += 1);
    Ok(())
}

/// Frontend diagnostics (uncaught errors, periodic status) go to the backend's stderr, so a field laptop's
/// terminal or journal shows what the webview is doing without opening devtools.
#[tauri::command]
fn ui_log(level: String, msg: String) {
    eprintln!("[ui:{level}] {msg}");
}

/// Called by the webview once its event listeners are registered. The connection manager may already have
/// emitted "connected" and replayed events before then (or before a webview reload), so restart the
/// connection: the webview then sees the full connecting -> connected sequence and a fresh event replay.
#[tauri::command]
fn ui_ready(core: CoreState<'_>) {
    core.reconnect.send_modify(|n| *n += 1);
}

#[tauri::command]
async fn core_addr(core: CoreState<'_>) -> Result<String, String> {
    Ok(core.addr.read().await.clone())
}

pub fn run() {
    let addr = std::env::var("RS_CORE_ADDR").unwrap_or_else(|_| "127.0.0.1:50051".to_string());
    let user = std::env::var("USER").unwrap_or_else(|_| "operator".to_string());
    let (tx, _rx) = watch::channel(0u64);
    let core = Arc::new(Core {
        addr: RwLock::new(addr),
        channel: RwLock::new(None),
        actor: format!("ui:{user}"),
        reconnect: tx,
    });
    tauri::Builder::default()
        .manage(core)
        .manage(Arc::new(stream::StreamHub::from_env()))
        .manage(Arc::new(console::ConsoleRuns::default()))
        .setup(|app| {
            let handle = app.handle().clone();
            let core = app.state::<Arc<Core>>().inner().clone();
            tauri::async_runtime::spawn(connection_manager(handle, core));
            Ok(())
        })
        .invoke_handler(tauri::generate_handler![
            vehicle_command,
            get_param,
            set_home,
            fetch_params,
            list_params,
            compare_params,
            set_params,
            param_presets,
            save_param_preset,
            reboot,
            change_sysid,
            gcs_sysid,
            change_gcs_sysid,
            get_signal,
            clear_signal,
            mission_command,
            dev_command,
            dump_state,
            list_vehicles,
            add_vehicle,
            remove_vehicle,
            diagnostics,
            get_geofence,
            set_geofence,
            upload_geofence,
            preflight,
            discovered,
            export_fleet,
            goto_group,
            target_command,
            route_command,
            follow_route,
            set_core_addr,
            core_addr,
            ui_log,
            ui_ready,
            console_run,
            console_stop,
            stream::stream_open,
            stream::stream_close,
            stream::stream_stats
        ])
        .run(tauri::generate_context!())
        .expect("error while running RescueSwarm GCS UI");
}
