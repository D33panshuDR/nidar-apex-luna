#pragma once
// Signal map: where each drone was and how good its link was there. One sample per second and drone while it moves,
// kept in memory for the map and written to <run_dir>/signal.csv. Executor thread only.

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "rs/common/geo.hpp"
#include "rs/comms/pipeline.hpp"
#include "rs/fleet/fleet.hpp"

namespace rs::app {

/// Name of the NAMED_VALUE_FLOAT rs_air sends with the Wi-Fi level it measures, dBm (shared/py/rs_common/protocol.py).
inline constexpr std::string_view kWifiRssiName = "WIFI_RSSI";

struct SignalSample {
  uint64_t seq{0};
  int64_t ts_unix_ms{0};
  std::string callsign;
  double lat_deg{0}, lon_deg{0};
  float alt_rel_m{0};
  double distance_m{0};          // from the base (the pad centre)
  std::optional<float> rssi_dbm;  // empty: rs_air does not report it
  double loss_pct{0};
  double rtt_ms{-1};             // -1: unknown
  /// False for the one sample taken when the link went down: the position is then the last one received.
  bool link{true};
};

/// What the link was like at one distance range.
struct SignalBand {
  double from_m{0}, to_m{0};
  size_t samples{0};
  size_t link_losses{0};
  std::optional<float> rssi_avg_dbm, rssi_min_dbm;
  double loss_avg_pct{0};
  double rtt_avg_ms{-1};
};
std::vector<SignalBand> signal_by_distance(const std::deque<SignalSample>& samples, std::string_view callsign, double width_m);

class SignalMap {
 public:
  /// @param csv receives every sample as a line, with a header first; may be null
  SignalMap(comms::ICommsPipeline& pipe, IScheduler& sched, const fleet::FleetRegistry& fleet, geo::LatLon base,
            std::function<int64_t()> now_unix_ms, std::unique_ptr<std::ostream> csv);

  const std::deque<SignalSample>& samples() const { return samples_; }
  /// Forget the samples of the map; signal.csv keeps them.
  void clear() { samples_.clear(); }

  static constexpr size_t kMaxSamples = 20000;

 private:
  struct Rssi {
    float dbm{0};
    TimePoint at{};
  };
  struct Last {
    geo::LatLon pos;
    TimePoint at{};
    bool link{false};
  };
  void tick();
  void on_named_value(const comms::InboundMessage& in);

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const fleet::FleetRegistry& fleet_;
  geo::LatLon base_;
  std::function<int64_t()> now_unix_ms_;
  std::unique_ptr<std::ostream> csv_;
  std::deque<SignalSample> samples_;
  uint64_t next_seq_{1};
  std::map<uint8_t, Rssi> rssi_;
  std::map<uint8_t, Last> last_;
  comms::Subscription sub_;
  PeriodicTimer timer_;
};

}  // namespace rs::app
