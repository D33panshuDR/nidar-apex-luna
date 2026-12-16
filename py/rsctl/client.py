"""Thin, typed wrapper over the rs.v1 stubs. Used by the rsctl CLI, the SITL demo and tests.

Every command returns the CommandAck. With wait=True it also blocks (on this client only, never on the core)
until the matching OperationResult events arrive, correlated by a client-generated correlation id.
"""
from __future__ import annotations

import json
import queue
import threading
import time
import uuid
from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass, field
from typing import cast

import grpc
from rs.v1 import common_pb2 as common
from rs.v1 import console_pb2 as console
from rs.v1 import console_pb2_grpc as console_grpc
from rs.v1 import dev_pb2 as dev
from rs.v1 import dev_pb2_grpc as dev_grpc
from rs.v1 import events_pb2 as events
from rs.v1 import events_pb2_grpc as events_grpc
from rs.v1 import fleet_pb2 as fleet
from rs.v1 import fleet_pb2_grpc as fleet_grpc
from rs.v1 import mission_pb2 as mission
from rs.v1 import mission_pb2_grpc as mission_grpc
from rs.v1 import routes_pb2 as routes
from rs.v1 import routes_pb2_grpc as routes_grpc
from rs.v1 import targets_pb2 as targets
from rs.v1 import targets_pb2_grpc as targets_grpc
from rs.v1 import vehicle_pb2 as vehicle
from rs.v1 import vehicle_pb2_grpc as vehicle_grpc


class CommandRejected(RuntimeError):
    def __init__(self, what: str, error: common.ErrorInfo):
        self.code = common.ErrorCode.Name(error.code)
        self.error = error
        ctx = " ".join(f"{k}={v}" for k, v in sorted(error.context.items()))
        super().__init__(f"{what}: {self.code}: {error.message}" + (f" [{ctx}]" if ctx else ""))


class OutcomeTimeout(TimeoutError):
    pass


@dataclass
class Outcome:
    vehicle: str
    op: str
    ok: bool
    error: str = ""
    error_code: str = ""
    details: dict = field(default_factory=dict)


class Gcs:
    def __init__(self, addr: str = "127.0.0.1:50051", actor: str = "rsctl", confirmed: bool = False,
                 timeout_s: float = 5.0):
        self.addr = addr
        self.actor = actor
        self.confirmed = confirmed
        self.timeout_s = timeout_s
        self.channel = grpc.insecure_channel(addr)
        self.vehicle = vehicle_grpc.VehicleServiceStub(self.channel)
        self.fleet = fleet_grpc.FleetServiceStub(self.channel)
        self.mission = mission_grpc.MissionServiceStub(self.channel)
        self.events = events_grpc.EventServiceStub(self.channel)
        self.dev = dev_grpc.DevServiceStub(self.channel)
        self.targets = targets_grpc.TargetServiceStub(self.channel)
        self.routes = routes_grpc.RouteServiceStub(self.channel)
        self.console_stub = console_grpc.ConsoleServiceStub(self.channel)

    def close(self) -> None:
        self.channel.close()

    def wait_ready(self, timeout_s: float = 10.0) -> None:
        grpc.channel_ready_future(self.channel).result(timeout=timeout_s)

    # ------------------------------------------------------------------ plumbing
    def _md(self, corr: str) -> list[tuple[str, str]]:
        return [("x-rs-actor", self.actor), ("x-rs-correlation-id", corr)]

    def _command(self, what: str, call: Callable, req, wait: bool, wait_s: float) -> common.CommandAck:
        corr = f"cli-{uuid.uuid4().hex[:12]}"
        watcher = _OutcomeWatcher(self, corr) if wait else None
        try:
            ack = call(req, metadata=self._md(corr), timeout=self.timeout_s)
            if not ack.accepted:
                raise CommandRejected(what, ack.error)
            if watcher:
                n = max(1, len(ack.sub_command_ids))
                outs = watcher.wait(n, wait_s)
                bad = [o for o in outs if not o.ok]
                if bad:
                    e = common.ErrorInfo(message="; ".join(f"{o.vehicle}: {o.error}" for o in bad))
                    e.code = common.ErrorCode.Value(f"EC_{bad[0].error_code}") if bad[0].error_code else common.EC_FAILED
                    raise CommandRejected(what, e)
            return ack
        finally:
            if watcher:
                watcher.close()

    @staticmethod
    def _ref(v: str) -> common.VehicleRef:
        return common.VehicleRef(vehicle=v)

    # ------------------------------------------------------------------ vehicle commands
    def arm(self, v: str, force: bool = False, wait: bool = False, wait_s: float = 15):
        return self._command(f"arm {v}", self.vehicle.Arm,
                             vehicle.ArmRequest(vehicle=self._ref(v), force=force, confirmed=self.confirmed), wait, wait_s)

    def disarm(self, v: str, force: bool = False, wait: bool = False, wait_s: float = 15):
        return self._command(f"disarm {v}", self.vehicle.Disarm,
                             vehicle.ArmRequest(vehicle=self._ref(v), force=force, confirmed=self.confirmed), wait, wait_s)

    def set_mode(self, v: str, mode: str, wait: bool = False, wait_s: float = 15):
        return self._command(f"mode {v} {mode}", self.vehicle.SetMode,
                             vehicle.SetModeRequest(vehicle=self._ref(v), mode=mode, confirmed=self.confirmed), wait, wait_s)

    def takeoff(self, v: str, alt_m: float, wait: bool = False, wait_s: float = 30):
        return self._command(f"takeoff {v}", self.vehicle.Takeoff,
                             vehicle.TakeoffRequest(vehicle=self._ref(v), alt_m=alt_m, confirmed=self.confirmed), wait, wait_s)

    def goto(self, v: str, lat: float, lon: float, alt_m: float, bypass: bool = False, wait: bool = False,
             wait_s: float = 10):
        tgt = common.GeoPoint(lat_deg=lat, lon_deg=lon, alt_m=alt_m, frame=common.ALT_REL_HOME)
        return self._command(f"goto {v}", self.vehicle.GotoPosition,
                             vehicle.GotoRequest(vehicle=self._ref(v), target=tgt, bypass_checks=bypass,
                                                 confirmed=self.confirmed), wait, wait_s)

    def set_home(self, v: str, lat: float, lon: float, wait: bool = False, wait_s: float = 15):
        """Move one vehicle's home, where RTL and its failsafes go; the home altitude stays."""
        return self._command(f"home {v}", self.vehicle.SetHome,
                             vehicle.SetHomeRequest(vehicle=self._ref(v), lat_deg=lat, lon_deg=lon, confirmed=self.confirmed), wait, wait_s)

    def hold(self, v: str = "all", wait: bool = False, wait_s: float = 15):
        return self._command(f"hold {v}", self.vehicle.Hold, vehicle.SimpleVehicleRequest(vehicle=self._ref(v)), wait, wait_s)

    def rtl(self, v: str = "all", wait: bool = False, wait_s: float = 15):
        return self._command(f"rtl {v}", self.vehicle.ReturnToLaunch, vehicle.SimpleVehicleRequest(vehicle=self._ref(v)),
                             wait, wait_s)

    def land(self, v: str = "all", wait: bool = False, wait_s: float = 15):
        return self._command(f"land {v}", self.vehicle.Land, vehicle.SimpleVehicleRequest(vehicle=self._ref(v)), wait, wait_s)

    def servo(self, v: str, channel: int, pwm: int, wait: bool = False, wait_s: float = 10):
        return self._command(f"servo {v}", self.vehicle.SetServo,
                             vehicle.ServoRequest(vehicle=self._ref(v), channel=channel, pwm=pwm, confirmed=self.confirmed),
                             wait, wait_s)

    def get_param(self, v: str, name: str) -> float:
        r = self.vehicle.GetParam(vehicle.ParamRequest(vehicle=self._ref(v), name=name), metadata=self._md(""),
                                  timeout=12)
        if not r.ok:
            raise CommandRejected(f"param get {v} {name}", r.error)
        return r.value

    def set_param(self, v: str, name: str, value: float, wait: bool = True, wait_s: float = 12):
        return self._command(f"param set {v} {name}", self.vehicle.SetParam,
                             vehicle.SetParamRequest(vehicle=self._ref(v), name=name, value=value, confirmed=self.confirmed),
                             wait, wait_s)

    # ------------------------------------------------------------------ parameter editor
    def param_list(self, v: str, with_values: bool = True) -> vehicle.ParamList:
        """What the core knows of a vehicle's parameters; see :meth:`fetch_params`."""
        r = self.vehicle.ListParams(vehicle.ParamListRequest(vehicle=self._ref(v), with_values=with_values), timeout=self.timeout_s)
        if not r.ok:
            raise CommandRejected(f"param list {v}", r.error)
        return r

    def fetch_params(self, v: str, wait_s: float = 120) -> vehicle.ParamList:
        """Read every parameter of one disarmed vehicle and return the list."""
        req = vehicle.SimpleVehicleRequest(vehicle=self._ref(v))
        self._command(f"param fetch {v}", self.vehicle.FetchParams, req, True, wait_s)
        return self.param_list(v)

    def compare_params(self, v: str, text: str = "", preset: str = "") -> vehicle.ParamComparison:
        """What ``text`` (NAME,VALUE lines) or a saved preset would change on a vehicle whose list was read."""
        req = vehicle.CompareParamsRequest(vehicle=self._ref(v))
        if preset:
            req.preset = preset
        else:
            req.text = text
        r = self.vehicle.CompareParams(req, timeout=self.timeout_s)
        if not r.ok:
            raise CommandRejected(f"param diff {v}", r.error)
        return r

    def set_params(self, v: str, values: dict[str, float], wait_s: float = 300) -> dict[str, str]:
        """Write several parameters to one disarmed vehicle, each verified.

        Returns:
            The ones that were not written, as name -> reason.
        """
        req = vehicle.SetParamsRequest(vehicle=self._ref(v), confirmed=self.confirmed,
                                       params=[vehicle.ParamEntry(name=n, value=x) for n, x in values.items()])
        corr = f"cli-{uuid.uuid4().hex[:12]}"
        watcher = _OutcomeWatcher(self, corr, "ParamsApplied")
        try:
            ack = self.vehicle.SetParams(req, metadata=self._md(corr), timeout=self.timeout_s)
            if not ack.accepted:
                raise CommandRejected(f"param load {v}", ack.error)
            return {f["name"]: f["error"] for f in watcher.wait_details(wait_s)["failed"]}
        finally:
            watcher.close()

    def export_params(self, v: str) -> str:
        """A vehicle's parameter list as the text of a .param file."""
        r = self.vehicle.ExportParams(self._ref(v), timeout=self.timeout_s)
        if not r.ok:
            raise CommandRejected(f"param save {v}", r.error)
        return r.text

    def param_presets(self) -> list[str]:
        return list(self.vehicle.ListParamPresets(common.Empty(), timeout=self.timeout_s).names)

    def save_param_preset(self, v: str, name: str, overwrite: bool = False) -> common.CommandAck:
        """Save a vehicle's parameter list as ``<config>/params/<name>.param`` on the core's computer."""
        req = vehicle.SaveParamPresetRequest(vehicle=self._ref(v), name=name, overwrite=overwrite)
        return self._command(f"param preset {name}", self.vehicle.SaveParamPreset, req, False, 0)

    def reboot(self, v: str, wait: bool = True, wait_s: float = 15) -> common.CommandAck:
        """Restart one disarmed vehicle's autopilot."""
        req = vehicle.SimpleVehicleRequest(vehicle=self._ref(v), confirmed=self.confirmed)
        return self._command(f"reboot {v}", self.vehicle.Reboot, req, wait, wait_s)

    # ------------------------------------------------------------------ mission
    def abort(self, land: bool = False):
        kind = mission.LAND_ALL if land else mission.HOLD_ALL
        return self._command("abort", self.mission.Abort, mission.AbortRequest(kind=kind), False, 0)

    def recall_all(self):
        return self._command("recall", self.mission.RecallAll, common.Empty(), False, 0)

    def state(self) -> mission.MissionState:
        return self.mission.GetState(common.Empty(), timeout=self.timeout_s)

    # ------------------------------------------------------------------ fleet
    def vehicles(self) -> list[fleet.VehicleInfo]:
        return list(self.fleet.ListVehicles(common.Empty(), timeout=self.timeout_s).vehicles)

    def telemetry(self, vehicles: Iterable[str] = ()) -> dict[str, fleet.Telemetry]:
        b = self.fleet.GetTelemetry(fleet.TelemetryFilter(vehicles=list(vehicles)), timeout=self.timeout_s)
        return {t.callsign: t for t in b.vehicles}

    def stream_telemetry(self, rate_hz: float = 4, vehicles: Iterable[str] = ()) -> Iterator[fleet.TelemetryBatch]:
        return self.fleet.StreamTelemetry(fleet.TelemetryFilter(vehicles=list(vehicles), rate_hz=rate_hz))

    def subscribe(self, types: Iterable[str] = (), vehicle_ref: str = "", replay: int = 0,
                  min_severity: int = 0, timeout_s: float | None = None) -> Iterator[events.Event]:
        return self.events.Subscribe(events.EventFilter(replay_last=replay, types=list(types), vehicle=vehicle_ref,
                                                        min_severity=cast(events.Severity, min_severity)), timeout=timeout_s)

    def add_vehicle(self, callsign: str, sysid: int, role: str, udp_port: int, band_m: float,
                    udp_remote: str = "", kits: Iterable[tuple[int, int]] = ()) -> common.CommandAck:
        """Add a drone to the running core. kits: (slot, servo_channel) pairs with default PWMs."""
        req = fleet.AddVehicleRequest(callsign=callsign, sysid=sysid, role=role, udp_port=udp_port, band_m=band_m,
                                      udp_remote=udp_remote,
                                      kits=[fleet.KitSlot(slot=s, servo_channel=ch) for s, ch in kits])
        return self._command(f"add {callsign}", self.fleet.AddVehicle, req, False, 0)

    def remove_vehicle(self, v: str, force: bool = False) -> common.CommandAck:
        return self._command(f"remove {v}", self.fleet.RemoveVehicle,
                             fleet.RemoveVehicleRequest(vehicle=self._ref(v), force=force), False, 0)

    def gcs_sysid(self) -> int:
        """The core's own MAVLink ID."""
        return self.fleet.ListVehicles(common.Empty(), timeout=self.timeout_s).gcs_sysid

    def change_sysid(self, v: str, sysid: int, save: bool = False, wait: bool = True, wait_s: float = 130) -> common.CommandAck:
        """Give one disarmed drone another MAVLink ID; its autopilot may restart. ``save`` also edits fleet.yaml."""
        req = fleet.ChangeSysidRequest(vehicle=self._ref(v), sysid=sysid, save=save, confirmed=self.confirmed)
        return self._command(f"sysid {v}", self.fleet.ChangeSysid, req, wait, wait_s)

    def change_gcs_sysid(self, sysid: int, wait: bool = True, wait_s: float = 130) -> common.CommandAck:
        """Change the core's own MAVLink ID in every connected drone and in fleet.yaml. Restart rs_core afterwards."""
        req = fleet.ChangeGcsSysidRequest(sysid=sysid, confirmed=self.confirmed)
        return self._command("gcs-sysid", self.fleet.ChangeGcsSysid, req, wait, wait_s)

    def signal(self, v: str = "", band_width_m: float = 25, after_seq: int = 0) -> fleet.SignalData:
        """Link samples along the flown path and their summary by distance (of one vehicle, or all)."""
        req = fleet.SignalRequest(vehicle=v, band_width_m=band_width_m, after_seq=after_seq)
        return self.fleet.GetSignal(req, timeout=self.timeout_s)

    def clear_signal(self) -> common.CommandAck:
        return self._command("signal clear", self.fleet.ClearSignal, common.Empty(), False, 0)

    def diagnostics(self, v: str) -> dict:
        r = self.fleet.GetDiagnostics(fleet.DiagnosticsRequest(vehicle=self._ref(v)), timeout=self.timeout_s)
        if not r.ok:
            raise CommandRejected(f"diag {v}", r.error)
        return json.loads(r.json)

    def geofence(self) -> fleet.Geofence:
        """The geofence rs_core uses now (an empty polygon means none)."""
        return self.fleet.GetGeofence(common.Empty(), timeout=self.timeout_s)

    def set_geofence(self, corners: Iterable[tuple[float, float]], max_alt_m: float, save: bool = False) -> common.CommandAck:
        """Replace the geofence for the whole fleet, effective at once.

        Args:
            corners: 3 to 70 (lat, lon) pairs in order around the area, not closed.
            max_alt_m: ceiling above home, at most 120 m.
            save: also write the core's policy.yaml, so the fence survives a restart.

        Raises:
            CommandRejected: invalid fence, an airborne vehicle would be outside it, or it cannot be saved.
        """
        fence = fleet.Geofence(polygon=[fleet.FenceVertex(lat_deg=la, lon_deg=lo) for la, lo in corners], max_alt_m=max_alt_m)
        req = fleet.SetGeofenceRequest(fence=fence, save=save, confirmed=self.confirmed)
        return self._command("set geofence", self.fleet.SetGeofence, req, False, 0)

    def upload_geofence(self, v: str, wait: bool = True, wait_s: float = 30) -> common.CommandAck:
        """Write the current polygon to one disarmed vehicle's autopilot. FENCE_* parameters stay as they are."""
        req = fleet.UploadGeofenceRequest(vehicle=self._ref(v), confirmed=self.confirmed)
        return self._command(f"upload geofence {v}", self.fleet.UploadGeofence, req, wait, wait_s)

    def preflight(self, v: str) -> fleet.PreflightReport:
        """Run the pre-flight checklist for one vehicle (reads parameters: up to about 7 s)."""
        r = self.fleet.RunPreflight(fleet.PreflightRequest(vehicle=self._ref(v)), timeout=12)
        if not r.ok:
            raise CommandRejected(f"preflight {v}", r.error)
        return r

    def discovered(self) -> list[fleet.DiscoveredSystem]:
        return list(self.fleet.ListDiscovered(common.Empty(), timeout=self.timeout_s).systems)

    def export_fleet(self) -> str:
        return self.fleet.ExportFleet(common.Empty(), timeout=self.timeout_s).yaml

    def goto_group(self, vehicles: str, lat: float, lon: float, alt_m: float = 0, spacing_m: float = 5,
                   bypass: bool = False, wait: bool = False, wait_s: float = 10) -> common.CommandAck:
        """Send a group ("all", "scouts", "delivery" or "S1,D2") to one point, spread on a circle."""
        tgt = common.GeoPoint(lat_deg=lat, lon_deg=lon, alt_m=alt_m, frame=common.ALT_REL_HOME)
        req = fleet.GotoGroupRequest(vehicles=vehicles, target=tgt, spacing_m=spacing_m, bypass_checks=bypass,
                                     confirmed=self.confirmed)
        return self._command(f"goto-group {vehicles}", self.fleet.GotoGroup, req, wait, wait_s)

    # ------------------------------------------------------------------ MAVLink console
    def console(self, v: str, line: str) -> grpc.Future:
        """Run one console line on vehicle ``v`` (``help`` for the grammar).

        Returns the streaming call: iterate it for ``ConsoleOutput`` lines, ``cancel()`` it to stop (``watch``).
        The last line is ``CONSOLE_RESULT`` or ``CONSOLE_ERROR``. Uses this client's ``confirmed`` flag.
        """
        corr = f"cli-{uuid.uuid4().hex[:12]}"
        req = console.ConsoleRequest(vehicle=v, line=line, confirmed=self.confirmed)
        return cast(grpc.Future, self.console_stub.Run(req, metadata=self._md(corr)))

    # ------------------------------------------------------------------ routes (waypoint following)
    def follow_route(self, v: str, waypoints: Iterable[routes.Waypoint], on_end: str = "hold",
                     acceptance_m: float = 0, leg_timeout_s: float = 0, source: str = "") -> int:
        """Fly an ordered list of waypoints with one vehicle; returns the route id.

        Args:
            v: callsign or sysid of one armed vehicle in GUIDED (take off first).
            waypoints: altitude 0 means the vehicle's band altitude; ``hold_s`` waits at a waypoint.
            on_end: "hold", "rtl" or "land" after the last waypoint.
            acceptance_m: horizontal radius that counts as reached (0 = core default, 2 m).
            leg_timeout_s: a slower leg aborts the route and holds the vehicle (0 = core default, 120 s).
            source: free text recorded in the events, e.g. "rs_planning coverage".

        Raises:
            CommandRejected: the core refused the route (bad waypoint, geofence, vehicle not in GUIDED, busy).

        Progress arrives as Route* events with correlation id ``route-<id>``; poll with :meth:`routes_list`.
        """
        ends = {"hold": routes.ROUTE_END_HOLD, "rtl": routes.ROUTE_END_RTL, "land": routes.ROUTE_END_LAND}
        if on_end not in ends:
            raise ValueError(f"on_end must be one of {sorted(ends)}, got {on_end!r}")
        req = routes.FollowRouteRequest(vehicle=v, waypoints=list(waypoints), on_end=ends[on_end],
                                        acceptance_m=acceptance_m, leg_timeout_s=leg_timeout_s, source=source,
                                        confirmed=self.confirmed)
        corr = f"cli-{uuid.uuid4().hex[:12]}"
        r = self.routes.FollowRoute(req, metadata=self._md(corr), timeout=self.timeout_s)
        if not r.ack.accepted:
            raise CommandRejected(f"route {v}", r.ack.error)
        return r.route_id

    def pause_route(self, route_id: int) -> common.CommandAck:
        """Stop the vehicle where it is; the route can be resumed."""
        return self._command(f"pause route {route_id}", self.routes.PauseRoute, routes.RouteRef(route_id=route_id),
                             False, 0)

    def resume_route(self, route_id: int) -> common.CommandAck:
        return self._command(f"resume route {route_id}", self.routes.ResumeRoute, routes.RouteRef(route_id=route_id),
                             False, 0)

    def cancel_route(self, route_id: int) -> common.CommandAck:
        """End a route; the vehicle stays at its last goto target in GUIDED."""
        return self._command(f"cancel route {route_id}", self.routes.CancelRoute, routes.RouteRef(route_id=route_id),
                             False, 0)

    def routes_list(self) -> list[routes.Route]:
        """Running and paused routes first, then up to 100 finished ones, newest first."""
        return list(self.routes.ListRoutes(common.Empty(), timeout=self.timeout_s).routes)

    # ------------------------------------------------------------------ targets / delivery
    def board(self) -> targets.Board:
        return self.targets.GetBoard(common.Empty(), timeout=self.timeout_s)

    def upsert_target(self, t: targets.Target) -> common.CommandAck:
        return self._command(f"target {t.id}", self.targets.UpsertTarget, targets.UpsertTargetRequest(target=t), False, 0)

    def dispatch(self, v: str, lat: float, lon: float, target_id: int = 0, drop_alt_m: float = 0,
                 expiry_s: int = 0) -> int:
        """Send a delivery task; returns the task id. Progress arrives as DeliveryPhase events."""
        req = targets.DispatchRequest(vehicle=v, target_id=target_id, lat_deg=lat, lon_deg=lon, drop_alt_m=drop_alt_m,
                                      expiry_s=expiry_s)
        corr = f"cli-{uuid.uuid4().hex[:12]}"
        r = self.targets.DispatchDelivery(req, metadata=self._md(corr), timeout=self.timeout_s)
        if not r.ack.accepted:
            raise CommandRejected(f"dispatch {v}", r.ack.error)
        return r.task_id

    def abort_delivery(self, task_id: int) -> common.CommandAck:
        return self._command(f"abort task {task_id}", self.targets.AbortDelivery,
                             targets.AbortDeliveryRequest(task_id=task_id), False, 0)

    def set_auto_dispatch(self, on: bool) -> common.CommandAck:
        return self._command("auto-dispatch", self.targets.SetAutoDispatch, targets.AutoDispatchRequest(on=on), False, 0)

    def set_module(self, vehicle: str, module: str, enable: bool) -> common.CommandAck:
        """Switch a module on or off. ``module`` is "survey" (a scout's camera, detector, geotagging and video).

        The core re-sends the command every second until the drone's status confirms it, however long that takes
        (a network drop never loses it). The ack only says the core accepted it; ``board().modules`` shows the
        confirmation (``want_confirmed``).
        """
        return self._command(f"module {module} {'on' if enable else 'off'}", self.targets.SetModule,
                             targets.SetModuleRequest(vehicle=vehicle, module=module, enable=enable), False, 0)

    # ------------------------------------------------------------------ dev
    def inject_failsafe(self, v: str, kind: str, duration_s: float = 30):
        k = dev.FailsafeKind.Value(kind.upper())
        return self._command(f"failsafe {kind}", self.dev.InjectFailsafe,
                             dev.FailsafeInjection(vehicle=self._ref(v), kind=k, duration_s=duration_s), False, 0)

    def clear_failsafes(self, v: str = "all"):
        return self._command("clear failsafes", self.dev.ClearFailsafes, self._ref(v), False, 0)

    def inject_fault(self, v: str = "all", loss_pct: float = 0, delay_ms: int = 0, jitter_ms: int = 0,
                     blackout: bool = False, direction: str = "BOTH", duration_s: float = 30, transport: str = "ip"):
        spec = dev.FaultSpec(vehicle=self._ref(v), transport=transport, loss_pct=loss_pct, delay_ms=delay_ms,
                             jitter_ms=jitter_ms, blackout=blackout, direction=dev.FaultDirection.Value(direction.upper()),
                             duration_s=duration_s)
        return self._command("fault", self.dev.InjectFault, spec, False, 0)

    def clear_faults(self):
        return self._command("clear faults", self.dev.ClearFaults, common.Empty(), False, 0)

    def command_long(self, v: str, command: int, params: list[float], wait: bool = False):
        return self._command(f"command {command}", self.dev.SendCommandLong,
                             dev.CommandLongRequest(vehicle=self._ref(v), command=command, params=params, expect_ack=True),
                             wait, 10)

    def set_log_level(self, level: str, module: str = "") -> None:
        self.dev.SetLogLevel(dev.LogLevelRequest(module=module, level=level), timeout=self.timeout_s)

    def dump(self) -> dict:
        return json.loads(self.dev.DumpState(common.Empty(), timeout=self.timeout_s).json)

    # ------------------------------------------------------------------ helpers for scripts
    def wait_for(self, pred: Callable[[dict[str, fleet.Telemetry]], bool], timeout_s: float, what: str,
                 poll_s: float = 0.25) -> dict[str, fleet.Telemetry]:
        deadline = time.monotonic() + timeout_s
        last = {}
        while time.monotonic() < deadline:
            last = self.telemetry()
            if pred(last):
                return last
            time.sleep(poll_s)
        raise OutcomeTimeout(f"timed out after {timeout_s:.0f}s waiting for {what}")


class _OutcomeWatcher:
    """Subscribes before the command is sent so no outcome event can be missed."""

    def __init__(self, gcs: Gcs, corr: str, event_type: str = "OperationResult"):
        self.corr = corr
        self.q: queue.Queue[Outcome] = queue.Queue()
        self.stream = gcs.subscribe(types=[event_type])
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        try:
            for e in self.stream:
                if e.correlation_id != self.corr:
                    continue
                d = json.loads(e.details_json or "{}")
                self.q.put(Outcome(e.vehicle, d.get("op", ""), bool(d.get("ok")), d.get("error", ""),
                                   d.get("error_code", ""), d))
        except grpc.RpcError:
            pass

    def wait(self, n: int, timeout_s: float) -> list[Outcome]:
        out: list[Outcome] = []
        deadline = time.monotonic() + timeout_s
        while len(out) < n:
            left = deadline - time.monotonic()
            if left <= 0:
                raise OutcomeTimeout(f"{len(out)}/{n} outcomes after {timeout_s:.0f}s (correlation {self.corr})")
            try:
                out.append(self.q.get(timeout=left))
            except queue.Empty:
                continue
        return out

    def wait_details(self, timeout_s: float) -> dict:
        """The details of the one event this command ends with."""
        return self.wait(1, timeout_s)[0].details

    def close(self) -> None:
        self.stream.cancel()  # type: ignore[attr-defined]  # a grpc streaming call, typed as its iterator
