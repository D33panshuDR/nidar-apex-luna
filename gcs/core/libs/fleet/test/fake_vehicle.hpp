#pragma once
// IVehicle double with directly settable telemetry; records what was asked of it.

#include <map>
#include <string>
#include <vector>

#include "rs/vehicle/vehicle.hpp"

namespace rs::test {

class FakeVehicle final : public vehicle::IVehicle {
 public:
  FakeVehicle(std::string callsign, uint8_t sysid, VehicleRole role = VehicleRole::kDelivery) {
    cfg.callsign = std::move(callsign);
    cfg.id = {sysid};
    cfg.role = role;
    t.connected = true;
    t.has_position = true;
    t.gps_fix = 3;
    t.sats = 12;
    t.hdop = 0.8f;
    t.ekf_ok = true;
    t.home_set = true;
    t.battery_pct = 90;
    t.lat_deg = -35.363262;
    t.lon_deg = 149.165237;
  }
  void fly(float alt) {
    t.armed = true;
    t.alt_rel_m = alt;
  }

  const VehicleConfig& config() const override { return cfg; }
  vehicle::TelemetrySnapshot telemetry() const override { return std::make_shared<const vehicle::Telemetry>(t); }
  comms::CompositeLinkState link_state() const override { return link; }
  CommandId record(std::string what, vehicle::Done done) {
    calls.push_back(std::move(what));
    if (done) done(next_status);
    return CommandId{"op-" + std::to_string(calls.size())};
  }
  CommandId arm(bool, vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("arm", std::move(d)); }
  CommandId disarm(bool, vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("disarm", std::move(d)); }
  CommandId set_mode(std::string m, vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("mode:" + m, std::move(d)); }
  CommandId takeoff(float, vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("takeoff", std::move(d)); }
  CommandId goto_position(vehicle::GotoTarget g, vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); gotos.push_back(g); return record("goto", std::move(d)); }
  CommandId hold(vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("hold", std::move(d)); }
  CommandId return_to_launch(vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("rtl", std::move(d)); }
  CommandId land(vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("land", std::move(d)); }
  CommandId set_servo(uint8_t, uint16_t, vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); return record("servo", std::move(d)); }
  CommandId set_home(double lat, double lon, vehicle::CommandContext c, vehicle::Done d) override { ctxs.push_back(c); homes.push_back({lat, lon}); return record("set_home", std::move(d)); }
  CommandId command_long(vehicle::CommandRequest r, vehicle::CommandCallback cb) override {
    calls.push_back("command_long:" + std::to_string(r.command));
    if (cb) cb({CommandId{"c"}, r.command, next_status, {}, 0, {}});
    return CommandId{"c"};
  }
  // Like ArduPilot: an unknown name times out, a refused value comes back as kDenied.
  void get_param(std::string n, vehicle::ParamCallback cb) override {
    const auto it = table.values.find(n);
    if (it == table.values.end()) cb(fail(ErrorCode::kTimeout, "no PARAM_VALUE"));
    else cb(it->second);
  }
  void set_param(std::string n, float v, std::string, vehicle::ParamCallback cb) override {
    calls.push_back("set:" + n);
    if (const auto it = refuse.find(n); it != refuse.end()) return cb(fail(it->second, "refused"));
    table.values[n] = v;
    cb(v);
  }
  void fetch_params(vehicle::Done d) override { record("fetch_params", std::move(d)); }
  const vehicle::ParamTable& params() const override { return table; }
  void upload_fence(geo::Polygon p, vehicle::Done d) override { fences.push_back(std::move(p)); record("upload_fence", std::move(d)); }
  void request_streams() override {}
  nlohmann::json dump() const override { return {}; }

  VehicleConfig cfg;
  vehicle::Telemetry t;
  comms::CompositeLinkState link{comms::CompositeLinkState::kIpHealthy};
  vehicle::ParamTable table;
  std::map<std::string, ErrorCode> refuse;  // parameter -> error its set returns
  std::vector<std::string> calls;
  std::vector<vehicle::CommandContext> ctxs;
  std::vector<vehicle::GotoTarget> gotos;
  std::vector<geo::Polygon> fences;
  std::vector<geo::LatLon> homes;
  Status next_status = ok();
};

}  // namespace rs::test
