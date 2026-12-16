// Timestamped pose history + interpolation at an arbitrary time (the frame's
// capture instant). ROS-free so it is unit-testable on any machine; the
// MAVROS adapter (mavros_source.cpp) only pushes samples into it.
//
// All timestamps are int64 nanoseconds on ONE clock: ROS time (= MAVROS
// header.stamp, which MAVROS maps from FCU time when timesync is on). Camera
// sources convert their own clock to it with ClockMap (clock_map.h).
#pragma once
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>

struct Vec3 {
  double x = 0, y = 0, z = 0;
};

// Unit quaternion, Hamilton convention, (w, x, y, z).
struct Quat {
  double w = 1, x = 0, y = 0, z = 0;
};

inline Vec3 Lerp(const Vec3& a, const Vec3& b, double t) {
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}

inline Quat Slerp(Quat a, Quat b, double t) {
  double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  if (dot < 0) {  // take the short way round
    b = {-b.w, -b.x, -b.y, -b.z};
    dot = -dot;
  }
  double wa, wb;
  if (dot > 0.9995) {  // nearly parallel: lerp, then renormalise below
    wa = 1 - t;
    wb = t;
  } else {
    double th = std::acos(dot), s = std::sin(th);
    wa = std::sin((1 - t) * th) / s;
    wb = std::sin(t * th) / s;
  }
  Quat q{wa * a.w + wb * b.w, wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z};
  double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}

// Vehicle pose from /mavros/local_position/pose: position in the local ENU
// frame (metres from the EKF origin) and body orientation in ENU. One message
// carries both at one stamp, so they are interpolated together.
struct PoseSample {
  int64_t t_ns = 0;
  Vec3 p_enu;
  Quat q_enu_body;
};

// Vehicle position from /mavros/global_position/global (NavSatFix).
struct GeoSample {
  int64_t t_ns = 0;
  double lat_deg = 0, lon_deg = 0, alt_m = 0;  // alt: WGS-84 ellipsoid (MAVROS) or MSL (direct MAVLink)
  double rel_alt_m = 0;                         // height above the home point (direct MAVLink only)
};

inline PoseSample Interp(const PoseSample& a, const PoseSample& b, int64_t t) {
  double u = double(t - a.t_ns) / double(b.t_ns - a.t_ns);
  return {t, Lerp(a.p_enu, b.p_enu, u), Slerp(a.q_enu_body, b.q_enu_body, u)};
}

inline GeoSample Interp(const GeoSample& a, const GeoSample& b, int64_t t) {
  double u = double(t - a.t_ns) / double(b.t_ns - a.t_ns);
  // Linear in degrees is fine over one sample gap (centimetres at drone speed).
  return {t, a.lat_deg + (b.lat_deg - a.lat_deg) * u, a.lon_deg + (b.lon_deg - a.lon_deg) * u,
          a.alt_m + (b.alt_m - a.alt_m) * u, a.rel_alt_m + (b.rel_alt_m - a.rel_alt_m) * u};
}

enum class LookupStatus {
  kOk,          // interpolated between two samples that bracket t
  kTooOld,      // t is older than the history kept
  kNotYet,      // t is newer than the newest sample (timed out waiting)
  kGap,         // bracketing samples too far apart to trust interpolation
  kEmpty,
};

inline const char* ToString(LookupStatus s) {
  switch (s) {
    case LookupStatus::kOk: return "ok";
    case LookupStatus::kTooOld: return "too_old";
    case LookupStatus::kNotYet: return "not_yet";
    case LookupStatus::kGap: return "gap";
    case LookupStatus::kEmpty: return "empty";
  }
  return "?";
}

// Thread-safe history of samples, pushed by one thread (ROS callback) and
// queried by another (pipeline post stage). Samples must arrive in time
// order; out-of-order ones are dropped (counted) rather than re-sorted.
template <typename Sample>
class InterpBuffer {
 public:
  explicit InterpBuffer(int64_t horizon_ns = 2'000'000'000, int64_t max_gap_ns = 200'000'000)
      : horizon_ns_(horizon_ns), max_gap_ns_(max_gap_ns) {}

  void Push(const Sample& s) {
    {
      std::lock_guard<std::mutex> lk(m_);
      if (!buf_.empty() && s.t_ns <= buf_.back().t_ns) {
        // A sample a little older than the newest is out of order: drop it. One far older means the host clock was
        // stepped back (a Jetson has no RTC; time sync can jump it when the network returns): the history is on the
        // wrong clock, so start it again. Dropping instead would leave every later frame without a pose until the
        // clock caught up.
        if (buf_.back().t_ns - s.t_ns <= kClockStepNs) {
          ++dropped_out_of_order_;
          return;
        }
        buf_.clear();
        ++clock_steps_;
      }
      buf_.push_back(s);
      while (buf_.size() > 2 && buf_.front().t_ns < s.t_ns - horizon_ns_) buf_.pop_front();
    }
    cv_.notify_all();
  }

  // Interpolate at t. If t is newer than the newest sample, wait up to
  // `wait` for the next sample instead of extrapolating. In the pipeline
  // this almost never waits: inference takes longer than one pose period,
  // so the bracketing sample has already arrived when this is called.
  LookupStatus Lookup(int64_t t, Sample* out,
                      std::chrono::nanoseconds wait = std::chrono::milliseconds(0)) const {
    std::unique_lock<std::mutex> lk(m_);
    if (wait.count() > 0 && (buf_.empty() || buf_.back().t_ns < t)) {
      cv_.wait_for(lk, wait, [&] { return !buf_.empty() && buf_.back().t_ns >= t; });
    }
    if (buf_.empty()) return LookupStatus::kEmpty;
    if (t < buf_.front().t_ns) return LookupStatus::kTooOld;
    if (t > buf_.back().t_ns) return LookupStatus::kNotYet;
    // First sample with t_ns >= t (history is short: binary search anyway).
    size_t lo = 0, hi = buf_.size() - 1;
    while (lo < hi) {
      size_t mid = (lo + hi) / 2;
      if (buf_[mid].t_ns < t) lo = mid + 1;
      else hi = mid;
    }
    if (buf_[lo].t_ns == t) {
      *out = buf_[lo];
      return LookupStatus::kOk;
    }
    const Sample& a = buf_[lo - 1];
    const Sample& b = buf_[lo];
    if (b.t_ns - a.t_ns > max_gap_ns_) return LookupStatus::kGap;
    *out = Interp(a, b, t);
    return LookupStatus::kOk;
  }

  size_t ClockSteps() const {
    std::lock_guard<std::mutex> lk(m_);
    return clock_steps_;
  }

  size_t DroppedOutOfOrder() const {
    std::lock_guard<std::mutex> lk(m_);
    return dropped_out_of_order_;
  }

 private:
  const int64_t horizon_ns_, max_gap_ns_;
  mutable std::mutex m_;
  mutable std::condition_variable cv_;
  std::deque<Sample> buf_;
  size_t dropped_out_of_order_ = 0;
  size_t clock_steps_ = 0;
  static constexpr int64_t kClockStepNs = 1'000'000'000;
};

// Pose state shared between the MAVROS thread (writer) and the pipeline.
struct PoseSources {
  InterpBuffer<PoseSample> local;  // ~30-50 Hz: set MAVROS stream rate for LOCAL_POSITION_NED/ATTITUDE
  InterpBuffer<GeoSample> global{2'000'000'000, 500'000'000};  // GPS is slower (5-10 Hz)
};
