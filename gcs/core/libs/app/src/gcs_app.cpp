#include "rs/app/gcs_app.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>

#include <asio.hpp>
#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include "rs/comms/codecs.hpp"
#include "rs/mavlink/tlog.hpp"

namespace rs::app {

using namespace std::chrono_literals;

namespace {
class TlogTap final : public comms::IMessageTap {
 public:
  explicit TlogTap(mav::TlogWriter& w) : w_(w) {}
  void on_message(comms::PeerId peer, bool, const mavlink_message_t& msg) override { w_.write(peer.sysid, msg); }

 private:
  mav::TlogWriter& w_;
};
}  // namespace

// Listens on a spare UDP port for drones that are not in the fleet yet (QGC-style default 14550).
struct GcsApp::Discovery {
  explicit Discovery(asio::io_context& io) : sock(io) {}
  struct Seen {
    DiscoveredSystem info;
    TimePoint last{};
  };
  asio::ip::udp::socket sock;
  asio::ip::udp::endpoint sender;
  std::array<uint8_t, 2048> buf{};
  mavlink_message_t rx{};
  mavlink_status_t rx_status{};
  std::map<uint8_t, Seen> seen;
  uint16_t port{0};
};

GcsApp::GcsApp(AppOptions opts) : opts_(std::move(opts)), log_(opts_.log) {}

Result<std::unique_ptr<GcsApp>> GcsApp::create(AppOptions opts) {
  if (!opts.log) opts.log = std::make_shared<NullLogger>();
  if (!opts.levels) opts.levels = std::make_shared<LogLevels>();
  std::unique_ptr<GcsApp> app(new GcsApp(std::move(opts)));
  if (auto st = app->build(); !st) return fail(std::move(st.error()));
  return app;
}

Status GcsApp::build() {
  const Config& cfg = opts_.config;
  io_ = std::make_unique<asio::io_context>();
  sched_ = std::make_unique<AsioScheduler>(*io_);
  bus_ = std::make_unique<EventBus>(log_, 5000);
  snapshot_.store(std::make_shared<const FleetSnapshot>());

  if (!opts_.run_dir.empty()) {
    auto store = persistence::EventStore::open(opts_.run_dir / "events.db", log_);
    if (!store) {
      // Not fatal: the GCS must fly without its archive. Loudly reported.
      log_->error("event store unavailable; continuing without persistence", {{"error", store.error().describe()}});
    } else {
      store_ = std::move(*store);
      store_->attach(*bus_);
    }
    if (opts_.tlog) {
      tlog_ = std::make_unique<mav::TlogWriter>(opts_.run_dir / "tlog");
      tap_ = std::make_unique<TlogTap>(*tlog_);
    }
  }

  gateway_ = std::make_unique<comms::CommsGateway>(*sched_, cfg.policy.comms, std::make_unique<comms::DefaultRoutingPolicy>(),
                                                   log_, *bus_, cfg.fleet.gcs_sysid, cfg.fleet.gcs_compid);
  if (tap_) gateway_->set_tap(tap_.get());
  for (const auto& vc : cfg.fleet.vehicles) {
    if (auto st = bind_vehicle(vc); !st) return st;
  }

  fleet_ = std::make_unique<fleet::FleetRegistry>();
  for (const auto& vc : cfg.fleet.vehicles) {
    fleet_->add(std::make_unique<vehicle::ArduCopterVehicle>(vehicle::VehicleDeps{
        *gateway_, *sched_, vc, cfg.policy, cfg.fleet.gcs_sysid, cfg.fleet.gcs_compid, log_, *bus_}));
  }
  heartbeat_ = std::make_unique<vehicle::GcsHeartbeat>(*gateway_, *sched_, fleet_->peers(), cfg.policy.comms.heartbeat_hz,
                                                       cfg.fleet.gcs_sysid, cfg.fleet.gcs_compid, log_);
  actuator_ = std::make_unique<safety::VehicleSafetyActuator>();
  failsafe_ = std::make_unique<safety::FailsafeSupervisor>(*fleet_, *gateway_, *sched_, cfg.policy, *actuator_, log_, *bus_);
  failsafe_->add_rule(safety::make_battery_rule(cfg.policy.failsafe));
  failsafe_->add_rule(safety::make_geofence_rule(cfg.policy.geofence, cfg.policy.failsafe));
  failsafe_->add_rule(safety::make_gps_rule(cfg.policy.health));
  failsafe_->add_rule(safety::make_link_loss_rule(cfg.policy.comms.link_down_after_s));
  commander_ = std::make_unique<FleetCommander>(*fleet_, cfg, *sched_, failsafe_.get(), store_.get(), log_, *bus_);
  desk_ = std::make_unique<MissionDesk>(*gateway_, *sched_, *fleet_, cfg.policy.geofence, cfg.policy.failsafe.fence_margin_m,
                                        cfg.fleet.gcs_sysid, cfg.fleet.gcs_compid, log_, *bus_);
  routes_ = std::make_unique<RouteRunner>(*fleet_, *sched_, cfg, log_, *bus_);
  commander_->set_routes(routes_.get());
  desk_->set_route_check([this](uint8_t sysid) { return routes_->route_of(sysid); });
  routes_->set_busy_check([this](uint8_t sysid) -> std::string {
    const auto t = desk_->active_task(sysid);
    return t ? fmt::format("vehicle has delivery task {}", *t) : "";
  });
  return ok();
}

Status GcsApp::bind_vehicle(const VehicleConfig& vc) {
  auto udp = std::make_unique<comms::UdpAdapter>(*io_, fmt::format("udp:{}", vc.udp_port), opts_.bind_host, vc.udp_port,
                                                 vc.udp_remote, log_->child({{"module", "comms"}, {"vehicle", vc.callsign}}));
  auto faulty = std::make_unique<comms::FaultyAdapter>(std::move(udp), *sched_, 1000u + vc.id.sysid);
  auto* fp = faulty.get();
  std::vector<comms::AdapterBinding> b;
  b.push_back({std::move(faulty), std::make_unique<comms::RawMavlinkCodec>()});
  if (auto st = gateway_->add_peer({vc.id.sysid}, vc.callsign, std::move(b)); !st) return st;
  faulty_[vc.id.sysid] = fp;
  return ok();
}

namespace {
Status validate_vehicle(const VehicleConfig& vc, uint8_t gcs_sysid) {
  const bool name_ok = !vc.callsign.empty() && vc.callsign.size() <= 16 &&
                       std::all_of(vc.callsign.begin(), vc.callsign.end(),
                                   [](unsigned char c) { return std::isalnum(c) || c == '_' || c == '-'; });
  if (!name_ok) return fail(make_error(ErrorCode::kInvalidArgument, "callsign must be 1-16 letters, digits, _ or -"));
  if (vc.id.sysid == 0 || vc.id.sysid == gcs_sysid) {
    return fail(make_error(ErrorCode::kInvalidArgument, "sysid must be 1..254 and not the GCS sysid"));
  }
  if (vc.udp_port < 1024) return fail(make_error(ErrorCode::kInvalidArgument, "udp_port must be 1024..65535"));
  if (!(vc.band_m >= 2.0 && vc.band_m <= 120.0)) return fail(make_error(ErrorCode::kInvalidArgument, "band_m must be 2..120"));
  for (const auto& k : vc.kits) {
    if (k.servo_channel < 1 || k.servo_channel > 16) {
      return fail(make_error(ErrorCode::kInvalidArgument, "kit servo_channel must be 1..16"));
    }
  }
  return ok();
}
}  // namespace

Status GcsApp::add_vehicle(VehicleConfig vc, const std::string& actor) {
  if (auto st = validate_vehicle(vc, opts_.config.fleet.gcs_sysid); !st) return st;
  const VehicleId id = vc.id;
  for (const auto& v : fleet_->all()) {
    const auto& c = v->config();
    if (c.id == vc.id || c.udp_port == vc.udp_port || c.callsign == vc.callsign) {
      return fail(make_error(ErrorCode::kConflict, "callsign, sysid or port already used")
                      .with("by", c.callsign)
                      .with("sysid", std::to_string(c.id.sysid))
                      .with("port", std::to_string(c.udp_port)));
    }
  }
  if (const auto* old = fleet_->find_retired(vc.id)) {
    const auto& c = old->config();
    if (c.callsign != vc.callsign || c.udp_port != vc.udp_port) {
      return fail(make_error(ErrorCode::kConflict,
                             "this sysid was removed earlier in this run with another callsign/port; re-add it as it "
                             "was, or restart rs_core to change it")
                      .with("was", fmt::format("{} port {}", c.callsign, c.udp_port)));
    }
    if (auto st = gateway_->set_peer_enabled({vc.id.sysid}, true); !st) return st;
    fleet_->restore(vc.id);
  } else {
    runtime_configs_.push_back(std::move(vc));
    const VehicleConfig& ref = runtime_configs_.back();
    if (auto st = bind_vehicle(ref); !st) {
      runtime_configs_.pop_back();
      return st;
    }
    fleet_->add(std::make_unique<vehicle::ArduCopterVehicle>(vehicle::VehicleDeps{
        *gateway_, *sched_, ref, opts_.config.policy, opts_.config.fleet.gcs_sysid, opts_.config.fleet.gcs_compid, log_, *bus_}));
  }
  const auto* v = fleet_->find(id);
  const auto& c = v->config();
  heartbeat_->set_peers(fleet_->peers());
  auto e = make_event("VehicleAdded", Severity::kInfo,
                      fmt::format("{} added (sysid {}, {}, udp port {})", c.callsign, c.id.sysid, to_string(c.role), c.udp_port));
  e.vehicle = c.callsign;
  e.actor = actor;
  e.details = {{"sysid", c.id.sysid}, {"role", std::string(to_string(c.role))}, {"udp_port", c.udp_port}, {"band_m", c.band_m}};
  bus_->publish(std::move(e));
  fleet_changed();
  return ok();
}

Status GcsApp::remove_vehicle(std::string_view ref, bool force, const std::string& actor) {
  auto* v = fleet_->find(ref);
  if (!v) return fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", std::string(ref)));
  const auto c = v->config();
  if (v->telemetry()->armed && !force) {
    return fail(make_error(ErrorCode::kConflict, "vehicle is armed; land it first or remove with force").with("vehicle", c.callsign));
  }
  if (auto st = gateway_->set_peer_enabled({c.id.sysid}, false); !st) return st;
  fleet_->retire(c.id);
  desk_->forget(c.id.sysid);
  heartbeat_->set_peers(fleet_->peers());
  auto e = make_event("VehicleRemoved", force ? Severity::kWarn : Severity::kInfo,
                      fmt::format("{} removed{}", c.callsign, force ? " (forced)" : ""));
  e.vehicle = c.callsign;
  e.actor = actor;
  e.details = {{"sysid", c.id.sysid}, {"force", force}};
  bus_->publish(std::move(e));
  fleet_changed();
  return ok();
}

Status GcsApp::set_geofence(GeofencePolicy next, bool save, const Actor& a) {
  return commander_->set_geofence(next, a, [&]() -> Status {
    if (save) {
      if (auto st = save_geofence(next); !st) return st;
    }
    opts_.config.policy.geofence = next;  // every guard and the failsafe rule read it through a reference
    return ok();
  });
}

Status GcsApp::save_geofence(const GeofencePolicy& fence) const {
  if (opts_.config.dir.empty()) return fail(ErrorCode::kConfig, "no config directory to save the geofence in");
  const auto path = opts_.config.dir / "policy.yaml";
  const auto io_error = [&](std::string what) { return fail(make_error(ErrorCode::kConfig, std::move(what)).with("path", path.string())); };
  std::ifstream in(path, std::ios::binary);
  const std::string text{std::istreambuf_iterator<char>(in), {}};
  if (!in || text.empty()) return io_error("cannot read policy.yaml");
  auto next = replace_geofence(text, fence);
  if (!next) return fail(std::move(next.error()));
  // Write beside it and rename, so a crash never leaves half a policy.
  auto tmp = path;
  tmp += ".tmp";
  std::error_code ec;
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    out << *next;
    out.flush();
    if (!out) {
      std::filesystem::remove(tmp, ec);
      return io_error("cannot write policy.yaml");
    }
  }
  std::filesystem::rename(tmp, path, ec);
  if (ec) {
    const std::string why = ec.message();
    std::filesystem::remove(tmp, ec);
    return io_error("cannot replace policy.yaml: " + why);
  }
  log_->info("geofence saved", {{"path", path.string()}});
  return ok();
}

std::string GcsApp::fleet_yaml() const {
  const auto& f = opts_.config.fleet;
  YAML::Emitter out;
  out << YAML::Comment("Written by rs_core: the fleet as it was at the last add/remove. Copy to config/fleet.yaml to keep.");
  out << YAML::BeginMap;
  out << YAML::Key << "mission_origin" << YAML::Value << YAML::Flow << YAML::BeginMap << YAML::Key << "lat"
      << YAML::Value << f.origin.lat_deg << YAML::Key << "lon" << YAML::Value << f.origin.lon_deg << YAML::Key
      << "alt_amsl_m" << YAML::Value << f.origin_alt_amsl_m << YAML::EndMap;
  out << YAML::Key << "gcs" << YAML::Value << YAML::Flow << YAML::BeginMap << YAML::Key << "sysid" << YAML::Value
      << static_cast<int>(f.gcs_sysid) << YAML::Key << "compid" << YAML::Value << static_cast<int>(f.gcs_compid) << YAML::EndMap;
  out << YAML::Key << "pad" << YAML::Value << YAML::BeginMap << YAML::Key << "center" << YAML::Value << YAML::Flow
      << YAML::BeginMap << YAML::Key << "lat" << YAML::Value << f.pad_center.lat_deg << YAML::Key << "lon" << YAML::Value
      << f.pad_center.lon_deg << YAML::EndMap << YAML::Key << "cell_m" << YAML::Value << f.pad_cell_m << YAML::EndMap;
  out << YAML::Key << "vehicles" << YAML::Value << YAML::BeginSeq;
  for (const auto& v : fleet_->all()) {
    const auto& c = v->config();
    out << YAML::BeginMap << YAML::Key << "callsign" << YAML::Value << c.callsign << YAML::Key << "sysid" << YAML::Value
        << static_cast<int>(c.id.sysid) << YAML::Key << "role" << YAML::Value << std::string(to_string(c.role))
        << YAML::Key << "udp_port" << YAML::Value << c.udp_port << YAML::Key << "band_m" << YAML::Value << c.band_m
        << YAML::Key << "pad_cell" << YAML::Value << YAML::Flow << YAML::BeginSeq << c.pad_row << c.pad_col << YAML::EndSeq;
    if (!c.udp_remote.empty()) out << YAML::Key << "udp_remote" << YAML::Value << c.udp_remote;
    if (!c.kits.empty()) {
      out << YAML::Key << "kits" << YAML::Value << YAML::BeginSeq;
      for (const auto& k : c.kits) {
        out << YAML::Flow << YAML::BeginMap << YAML::Key << "slot" << YAML::Value << static_cast<int>(k.slot) << YAML::Key
            << "servo_channel" << YAML::Value << static_cast<int>(k.servo_channel) << YAML::Key << "release_pwm"
            << YAML::Value << k.release_pwm << YAML::Key << "locked_pwm" << YAML::Value << k.locked_pwm << YAML::EndMap;
      }
      out << YAML::EndSeq;
    }
    out << YAML::EndMap;
  }
  out << YAML::EndSeq << YAML::EndMap;
  return std::string(out.c_str()) + "\n";
}

void GcsApp::fleet_changed() {
  if (opts_.run_dir.empty()) return;
  std::ofstream f(opts_.run_dir / "fleet.yaml");
  f << fleet_yaml();
  if (!f) log_->error("cannot write fleet snapshot", {{"path", (opts_.run_dir / "fleet.yaml").string()}});
}

Result<nlohmann::json> GcsApp::diagnostics(std::string_view ref) const {
  const auto* v = fleet_->find(ref);
  if (!v) return fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", std::string(ref)));
  const auto& c = v->config();
  const auto t = v->telemetry();
  const TimePoint now = sched_->now();
  nlohmann::json j;
  j["callsign"] = c.callsign;
  j["sysid"] = c.id.sysid;
  j["udp_port"] = c.udp_port;
  j["bind_host"] = opts_.bind_host;
  j["link"] = gateway_->peer_diagnostics({c.id.sysid});
  j["heartbeats"] = t->heartbeats;
  j["heartbeat_age_s"] = t->heartbeats > 0 ? std::chrono::duration<double>(now - t->last_heartbeat).count() : -1.0;
  j["rx_msgs"] = t->rx_msgs;
  nlohmann::json mod = nullptr;
  if (const auto m = desk_->module(c.id.sysid)) {
    mod = {{"role", m->role}, {"health", m->health}, {"state", m->state}, {"uptime_s", m->uptime_s},
           {"version", m->version}, {"age_s", std::chrono::duration<double>(now - m->last_rx).count()}};
  }
  j["module"] = mod;
  // Plain-language hints, most fundamental first.
  std::vector<std::string> hints;
  const auto& tr = j["link"]["transports"];
  const bool any_rx = !tr.empty() && tr[0].value("rx_msgs", 0) > 0;
  if (!any_rx) {
    hints.push_back(fmt::format("nothing received on UDP {}:{} - is the drone (mavlink-router / rs_air --gcs / SITL) "
                                "sending to this GCS's IP and port {}? Check the Wi-Fi association and firewall.",
                                opts_.bind_host, c.udp_port, c.udp_port));
  } else if (t->heartbeats == 0) {
    hints.push_back("packets arrive but no autopilot HEARTBEAT with the expected sysid - check SYSID_THISMAV / MAV_SYSID");
  } else if (j["heartbeat_age_s"].get<double>() > 3.0) {
    hints.push_back("heartbeats stopped - link lost (out of range, AP roaming, power) or the FC rebooted");
  }
  const bool dup_gcs = j["link"].value("duplicate_gcs", false);
  if (j["link"].value("uplink", "") == "BLOCKED") {
    hints.push_back(fmt::format(
        "telemetry arrives but commands do not reach the autopilot. Most likely another GCS (Mission Planner, QGC) uses our "
        "MAVLink sysid {0}, so mavlink-router drops our packets: set BlockSrcSysIn = {0} on its autopilot UartEndpoint and "
        "restart it. Also check the companion-to-autopilot TX wire.",
        opts_.config.fleet.gcs_sysid));
  }
  if (dup_gcs) {
    hints.push_back(fmt::format("another ground station with our sysid {} is heard on this link", opts_.config.fleet.gcs_sysid));
  }
  const auto others = j["link"].value("unexpected_sysids", std::vector<int>{});
  if (std::ranges::any_of(others, [&](int id) { return id != opts_.config.fleet.gcs_sysid; })) {
    hints.push_back("another sysid is sending to this port - two drones share a port or a sysid is misconfigured");
  }
  if (!tr.empty() && tr[0].value("loss_pct", 0.0) > 10.0) hints.push_back("high packet loss - weak Wi-Fi or interference");
  if (!tr.empty() && tr[0].value("rtt_ms", -1.0) > 500.0) hints.push_back("high round-trip time - congested or weak link");
  if (any_rx && mod.is_null()) hints.push_back("no RS_MODULE_STATUS - rs_air is not running on this drone (or not routed)");
  if (!mod.is_null() && (mod["health"].get<int>() & 1) == 0) hints.push_back("rs_air cannot talk to its flight controller");
  j["hints"] = hints;
  return j;
}

void GcsApp::preflight(std::string_view ref, std::function<void(Result<std::vector<PreflightCheck>>)> done) {
  auto* v = fleet_->find(ref);
  if (!v) {
    done(fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", std::string(ref))));
    return;
  }
  struct Run {
    uint8_t sysid{0};
    std::map<std::string, float> params;
    size_t waiting{0};
    bool finished{false};
    std::function<void(Result<std::vector<PreflightCheck>>)> done;
  };
  auto run = std::make_shared<Run>();
  run->sysid = v->config().id.sysid;
  run->done = std::move(done);
  const auto finish = [this, run] {
    run->finished = true;
    auto* x = fleet_->find(std::to_string(run->sysid));
    if (!x) {
      run->done(fail(make_error(ErrorCode::kNotFound, "the vehicle was removed during the check")));
      return;
    }
    const auto rep = gateway_->link_report({run->sysid});
    PreflightInput in;
    in.view = fleet::VehicleView{&x->config(), x->telemetry(), rep.state, 0, -1, rep.uplink};
    if (!rep.transports.empty()) {
      in.view.link_loss_pct = rep.transports[0].loss_pct;
      in.view.rtt_ms = rep.transports[0].rtt_ms;
    }
    in.duplicate_gcs = gateway_->peer_diagnostics({run->sysid}).value("duplicate_gcs", false);
    in.params = run->params;
    in.module = desk_->module(run->sysid);
    in.now = sched_->now();
    run->done(evaluate_preflight(in, opts_.config.policy));
  };
  // Nothing would answer: report at once instead of after every read has timed out.
  if (!v->telemetry()->connected || gateway_->link_report({run->sysid}).uplink == comms::UplinkState::kBlocked) {
    finish();
    return;
  }
  run->waiting = preflight_params().size();
  for (const auto& name : preflight_params()) {
    v->get_param(name, [run, name, finish](Result<float> r) {
      if (run->finished) return;
      if (r) run->params[name] = *r;
      --run->waiting;
      // Firmware has only one of the two arming parameters and never answers for the other: do not wait for it.
      const bool arming = run->params.contains("ARMING_SKIPCHK") || run->params.contains("ARMING_CHECK");
      const size_t answered = run->params.size();
      if (run->waiting == 0 || (arming && answered + 1 == preflight_params().size())) finish();
    });
  }
}

void GcsApp::start_discovery() {
  if (opts_.discovery_port == 0) return;
  discovery_ = std::make_unique<Discovery>(*io_);
  discovery_->port = opts_.discovery_port;
  std::error_code ec;
  const auto addr = asio::ip::make_address(opts_.bind_host, ec);
  if (!ec) discovery_->sock.open(asio::ip::udp::v4(), ec);
  if (!ec) discovery_->sock.bind({addr, opts_.discovery_port}, ec);
  if (ec) {
    log_->warn("discovery port unavailable; unknown drones will not be listed",
               {{"port", std::to_string(opts_.discovery_port)}, {"error", ec.message()}});
    discovery_.reset();
    return;
  }
  log_->info("listening for unknown drones", {{"port", std::to_string(opts_.discovery_port)}});
  discovery_receive();
}

void GcsApp::discovery_receive() {
  auto& d = *discovery_;
  d.sock.async_receive_from(asio::buffer(d.buf), d.sender, [this](const std::error_code& ec, size_t n) {
    if (ec == asio::error::operation_aborted || !discovery_) return;
    if (!ec) {
      auto& dd = *discovery_;
      for (size_t i = 0; i < n; ++i) {
        mavlink_message_t m;
        if (mavlink_frame_char_buffer(&dd.rx, &dd.rx_status, dd.buf[i], &m, &dd.rx_status) != MAVLINK_FRAMING_OK) continue;
        auto& s = dd.seen[m.sysid];
        s.info.sysid = m.sysid;
        s.info.heard_on = fmt::format("discovery:{}", dd.port);
        s.info.endpoint = fmt::format("{}:{}", dd.sender.address().to_string(), dd.sender.port());
        s.info.messages++;
        s.last = sched_->now();
        if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
          s.info.compid = m.compid;
          s.info.mav_type = mavlink_msg_heartbeat_get_type(&m);
          s.info.autopilot = mavlink_msg_heartbeat_get_autopilot(&m);
        }
      }
    }
    discovery_receive();
  });
}

std::vector<DiscoveredSystem> GcsApp::discovered() const {
  std::vector<DiscoveredSystem> out;
  const TimePoint now = sched_->now();
  if (discovery_) {
    for (const auto& [sysid, s] : discovery_->seen) {
      if (fleet_->find(VehicleId{sysid})) continue;
      auto d = s.info;
      d.last_seen_age_s = std::chrono::duration<double>(now - s.last).count();
      out.push_back(std::move(d));
    }
  }
  for (const auto& v : fleet_->all()) {
    const auto diag = gateway_->peer_diagnostics({v->config().id.sysid});
    for (const auto& sid : diag.value("unexpected_sysids", nlohmann::json::array())) {
      DiscoveredSystem d;
      d.sysid = sid.get<uint8_t>();
      d.heard_on = fmt::format("port of {} ({})", v->config().callsign, v->config().udp_port);
      out.push_back(std::move(d));
    }
  }
  return out;
}

GcsApp::~GcsApp() { stop(); }

Status GcsApp::start() {
  if (running_) return ok();
  if (auto st = gateway_->start(); !st) return st;
  start_discovery();
  fleet_changed();
  failsafe_->start();
  snapshot_timer_ = std::make_unique<PeriodicTimer>(*sched_, 100ms, [this] { rebuild_snapshot(); });
  started_ = std::chrono::steady_clock::now();
  running_ = true;
  executor_ = std::thread([this] {
    auto guard = asio::make_work_guard(*io_);
    for (;;) {
      try {
        io_->run();
        break;
      } catch (const std::exception& e) {
        // A handler threw: log it and keep the executor alive (flying vehicles depend on it).
        log_->critical("unhandled exception on executor; continuing", {{"what", e.what()}});
      }
    }
  });
  auto e = make_event("CoreStarted", Severity::kInfo,
                      fmt::format("rs_core started: profile {}, {} vehicles", opts_.config.profile.name,
                                  opts_.config.fleet.vehicles.size()));
  e.details = {{"profile", opts_.config.profile.name}, {"run_dir", opts_.run_dir.string()}};
  bus_->publish(std::move(e));
  return ok();
}

void GcsApp::stop() {
  if (!running_.exchange(false)) return;
  auto done = std::make_shared<std::promise<void>>();
  auto fut = done->get_future();
  asio::post(*io_, [this, done] {
    snapshot_timer_.reset();
    if (discovery_) {
      std::error_code ec;
      discovery_->sock.close(ec);
    }
    gateway_->stop();
    if (tlog_) tlog_->flush();
    done->set_value();
  });
  fut.wait_for(2s);
  io_->stop();
  if (executor_.joinable()) executor_.join();
  bus_->close();
  if (store_) store_->close();
}

void GcsApp::post(std::function<void()> fn) { asio::post(*io_, std::move(fn)); }

void GcsApp::rebuild_snapshot() {
  auto s = std::make_shared<FleetSnapshot>();
  s->ts_unix_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  s->mission = commander_->mission_state();
  const TimePoint now = sched_->now();
  for (const auto& v : fleet_->all()) {
    VehicleRow r;
    const auto& c = v->config();
    r.callsign = c.callsign;
    r.sysid = c.id.sysid;
    r.role = c.role;
    r.band_m = c.band_m;
    r.kit_slots = c.kits.size();
    r.telem = v->telemetry();
    const auto rep = gateway_->link_report({c.id.sysid});
    r.link = rep.state;
    r.uplink = rep.uplink;
    for (const auto& t : rep.transports) {
      if (t.transport == comms::Transport::kIp) {
        r.loss_pct = t.loss_pct;
        r.rtt_ms = t.rtt_ms;
      }
    }
    r.health = fleet::assess_health({&c, r.telem, r.link, r.loss_pct, r.rtt_ms, r.uplink}, opts_.config.policy.health, now);
    r.safety = failsafe_->level(c.id);
    if (r.telem->heartbeats > 0) r.heartbeat_age_s = std::chrono::duration<double>(now - r.telem->last_heartbeat).count();
    s->vehicles.push_back(std::move(r));
  }
  snapshot_.store(std::move(s));
}

Status GcsApp::inject_fault(std::string_view vehicle, std::string_view transport, comms::FaultConfig f, std::string actor) {
  if (!transport.empty() && transport != "ip" && transport != "all") {
    return fail(make_error(ErrorCode::kNotImplemented, "only the ip transport exists in this build").with("transport", std::string(transport)));
  }
  auto vs = fleet_->resolve(vehicle);
  if (!vs) return fail(vs.error());
  for (auto* v : *vs) {
    auto it = faulty_.find(v->config().id.sysid);
    if (it == faulty_.end()) continue;
    it->second->set_faults(f);
    auto e = make_event("FaultInjected", Severity::kWarn,
                        fmt::format("{} link fault: loss {:.0f}% delay {} ms{}", v->config().callsign, f.loss_pct,
                                    std::chrono::duration_cast<std::chrono::milliseconds>(f.delay).count(),
                                    f.blackout ? " BLACKOUT" : ""));
    e.vehicle = v->config().callsign;
    e.actor = actor;
    e.details = {{"loss_pct", f.loss_pct}, {"blackout", f.blackout}, {"uplink", f.uplink}, {"downlink", f.downlink},
                 {"delay_ms", std::chrono::duration_cast<std::chrono::milliseconds>(f.delay).count()}};
    bus_->publish(std::move(e));
  }
  return ok();
}

void GcsApp::clear_faults(std::string actor) {
  for (auto& [id, f] : faulty_) f->clear_faults();
  heartbeat_->set_suppressed(false);
  auto e = make_event("FaultsCleared", Severity::kInfo, "all link faults cleared");
  e.actor = std::move(actor);
  bus_->publish(std::move(e));
}

nlohmann::json GcsApp::dump() const {
  nlohmann::json j;
  j["profile"] = opts_.config.profile.name;
  j["run_dir"] = opts_.run_dir.string();
  j["mission"] = to_string(commander_->mission_state());
  j["comms"] = gateway_->dump();
  j["failsafe"] = failsafe_->dump();
  j["gcs_heartbeat_suppressed"] = heartbeat_->suppressed();
  for (const auto& v : fleet_->all()) j["vehicles"][v->config().callsign] = v->dump();
  j["events_last_seq"] = bus_->last_seq();
  if (store_) j["event_store_write_errors"] = store_->write_errors();
  return j;
}

}  // namespace rs::app
