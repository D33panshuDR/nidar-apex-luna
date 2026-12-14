#include "rs/app/signal_map.hpp"

#include <cmath>
#include <cstring>

#include <fmt/format.h>
#include <fmt/ostream.h>

namespace rs::app {

using namespace std::chrono_literals;

namespace {
constexpr auto kPeriod = 1s;
constexpr auto kRssiMaxAge = 5s;
// A parked drone would otherwise fill the map with one point.
constexpr double kMinMoveM = 1.0;
constexpr auto kStillPeriod = 10s;
}  // namespace

SignalMap::SignalMap(comms::ICommsPipeline& pipe, IScheduler& sched, const fleet::FleetRegistry& fleet, geo::LatLon base,
                     std::function<int64_t()> now_unix_ms, std::unique_ptr<std::ostream> csv)
    : pipe_(pipe), sched_(sched), fleet_(fleet), base_(base), now_unix_ms_(std::move(now_unix_ms)), csv_(std::move(csv)),
      sub_(pipe.subscribe({{}, {MAVLINK_MSG_ID_NAMED_VALUE_FLOAT}}, [this](const comms::InboundMessage& m) { on_named_value(m); })),
      timer_(sched, kPeriod, [this] { tick(); }) {
  if (csv_) *csv_ << "ts_unix_ms,callsign,lat_deg,lon_deg,alt_rel_m,distance_m,link,rssi_dbm,loss_pct,rtt_ms\n" << std::flush;
}

void SignalMap::on_named_value(const comms::InboundMessage& in) {
  mavlink_named_value_float_t v;
  mavlink_msg_named_value_float_decode(&in.msg, &v);
  if (std::string_view(v.name, strnlen(v.name, sizeof(v.name))) != kWifiRssiName || !std::isfinite(v.value)) return;
  rssi_[in.msg.sysid] = {v.value, sched_.now()};
}

void SignalMap::tick() {
  const TimePoint now = sched_.now();
  for (const auto& v : fleet_.all()) {
    const uint8_t id = v->config().id.sysid;
    const auto t = v->telemetry();
    if (!t->has_position || (t->lat_deg == 0 && t->lon_deg == 0)) continue;
    const geo::LatLon pos{t->lat_deg, t->lon_deg};
    const bool link = v->link_state() != comms::CompositeLinkState::kNoLink;
    const auto prev = last_.find(id);
    if (!link && (prev == last_.end() || !prev->second.link)) continue;  // down: only the moment it went down counts
    if (link && prev != last_.end() && prev->second.link && now - prev->second.at < kStillPeriod &&
        geo::distance_m(prev->second.pos, pos) < kMinMoveM) {
      continue;
    }
    last_[id] = {pos, now, link};

    SignalSample s;
    s.seq = next_seq_++;
    s.ts_unix_ms = now_unix_ms_();
    s.callsign = v->config().callsign;
    s.lat_deg = pos.lat_deg;
    s.lon_deg = pos.lon_deg;
    s.alt_rel_m = t->alt_rel_m;
    s.distance_m = geo::distance_m(base_, pos);
    s.link = link;
    if (const auto r = rssi_.find(id); r != rssi_.end() && now - r->second.at <= kRssiMaxAge) s.rssi_dbm = r->second.dbm;
    s.loss_pct = link ? 0 : 100;
    if (link) {
      for (const auto& tr : pipe_.link_report({id}).transports) {
        if (tr.transport != comms::Transport::kIp) continue;
        s.loss_pct = tr.loss_pct;
        s.rtt_ms = tr.rtt_ms;
      }
    }
    if (csv_) {
      fmt::print(*csv_, "{},{},{:.7f},{:.7f},{:.1f},{:.1f},{},{},{:.1f},{}\n", s.ts_unix_ms, s.callsign, s.lat_deg, s.lon_deg,
                 s.alt_rel_m, s.distance_m, s.link ? 1 : 0, s.rssi_dbm ? fmt::format("{:.0f}", *s.rssi_dbm) : "", s.loss_pct,
                 s.rtt_ms < 0 ? "" : fmt::format("{:.0f}", s.rtt_ms));
      csv_->flush();
    }
    samples_.push_back(std::move(s));
    if (samples_.size() > kMaxSamples) samples_.pop_front();
  }
}

std::vector<SignalBand> signal_by_distance(const std::deque<SignalSample>& samples, std::string_view callsign, double width_m) {
  struct Sum {
    size_t n{0}, lost{0}, rssi_n{0}, rtt_n{0};
    double rssi{0}, loss{0}, rtt{0};
    float rssi_min{0};
  };
  std::map<size_t, Sum> sums;
  for (const auto& s : samples) {
    if (!callsign.empty() && s.callsign != callsign) continue;
    auto& b = sums[static_cast<size_t>(s.distance_m / width_m)];
    if (!s.link) {
      ++b.lost;
      continue;
    }
    ++b.n;
    b.loss += s.loss_pct;
    if (s.rtt_ms >= 0) {
      b.rtt += s.rtt_ms;
      ++b.rtt_n;
    }
    if (s.rssi_dbm) {
      b.rssi_min = b.rssi_n == 0 ? *s.rssi_dbm : std::min(b.rssi_min, *s.rssi_dbm);
      b.rssi += *s.rssi_dbm;
      ++b.rssi_n;
    }
  }
  std::vector<SignalBand> out;
  for (const auto& [i, b] : sums) {
    SignalBand r;
    r.from_m = static_cast<double>(i) * width_m;
    r.to_m = r.from_m + width_m;
    r.samples = b.n;
    r.link_losses = b.lost;
    if (b.n > 0) r.loss_avg_pct = b.loss / static_cast<double>(b.n);
    if (b.rtt_n > 0) r.rtt_avg_ms = b.rtt / static_cast<double>(b.rtt_n);
    if (b.rssi_n > 0) {
      r.rssi_avg_dbm = static_cast<float>(b.rssi / static_cast<double>(b.rssi_n));
      r.rssi_min_dbm = b.rssi_min;
    }
    out.push_back(r);
  }
  return out;
}

}  // namespace rs::app
