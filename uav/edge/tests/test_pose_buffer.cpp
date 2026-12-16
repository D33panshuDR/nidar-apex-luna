// Unit tests for pose interpolation, clock mapping and the bounded queue.
// Build: see edge/CMakeLists.txt (target test_pose_buffer). Exit code 0 = pass.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <thread>

#include "../src/pipeline/bounded_queue.h"
#include "../src/pipeline/clock_map.h"
#include "../src/pipeline/pose_buffer.h"

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
      ++failures;                                                      \
    }                                                                  \
  } while (0)

static bool Near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

static Quat YawQuat(double yaw) { return {std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)}; }
static double Yaw(const Quat& q) { return 2 * std::atan2(q.z, q.w); }

int main() {
  const int64_t ms = 1'000'000;

  // Linear position + yaw slerp at the midpoint and a quarter point.
  {
    InterpBuffer<PoseSample> b;
    b.Push({100 * ms, {0, 0, 10}, YawQuat(0)});
    b.Push({120 * ms, {2, -4, 12}, YawQuat(0.4)});
    PoseSample s;
    CHECK(b.Lookup(110 * ms, &s) == LookupStatus::kOk);
    CHECK(Near(s.p_enu.x, 1) && Near(s.p_enu.y, -2) && Near(s.p_enu.z, 11));
    CHECK(Near(Yaw(s.q_enu_body), 0.2, 1e-9));
    CHECK(b.Lookup(105 * ms, &s) == LookupStatus::kOk);
    CHECK(Near(s.p_enu.x, 0.5) && Near(Yaw(s.q_enu_body), 0.1, 1e-9));
    CHECK(b.Lookup(120 * ms, &s) == LookupStatus::kOk && Near(s.p_enu.x, 2));  // exact hit
    CHECK(b.Lookup(99 * ms, &s) == LookupStatus::kTooOld);
    CHECK(b.Lookup(121 * ms, &s) == LookupStatus::kNotYet);
  }

  // Slerp takes the short way across the q / -q sign flip.
  {
    InterpBuffer<PoseSample> b;
    // 0.283 rad apart through +-pi; as given, their dot product is negative,
    // so a naive slerp would go the long way (yaw through 0).
    Quat q0 = YawQuat(3.0), q1 = YawQuat(-3.0);
    b.Push({0, {}, q0});
    b.Push({10 * ms, {}, q1});
    PoseSample s;
    CHECK(b.Lookup(5 * ms, &s) == LookupStatus::kOk);
    double y = Yaw(s.q_enu_body);
    CHECK(Near(std::fabs(std::remainder(y, 2 * M_PI)), M_PI, 1e-9));  // midpoint is yaw = pi
  }

  // A gap larger than max_gap is refused rather than interpolated.
  {
    InterpBuffer<PoseSample> b(2000 * ms, 100 * ms);
    b.Push({0, {}, {}});
    b.Push({300 * ms, {}, {}});
    PoseSample s;
    CHECK(b.Lookup(150 * ms, &s) == LookupStatus::kGap);
  }

  // Out-of-order samples are dropped; old ones expire past the horizon.
  {
    InterpBuffer<PoseSample> b(100 * ms);
    b.Push({50 * ms, {}, {}});
    b.Push({40 * ms, {}, {}});
    CHECK(b.DroppedOutOfOrder() == 1);
    for (int i = 6; i <= 40; ++i) b.Push({i * 10 * ms, {}, {}});
    PoseSample s;
    CHECK(b.Lookup(100 * ms, &s) == LookupStatus::kTooOld);
    CHECK(b.Lookup(350 * ms, &s) == LookupStatus::kOk);
  }

  // The host clock stepped back: the history restarts instead of every later sample being dropped.
  {
    InterpBuffer<PoseSample> b(2000 * ms, 100 * ms);
    b.Push({100000 * ms, {}, {}});
    b.Push({100020 * ms, {}, {}});
    b.Push({5000 * ms, {}, {}});
    b.Push({5020 * ms, {}, {}});
    PoseSample s;
    CHECK(b.ClockSteps() == 1);
    CHECK(b.DroppedOutOfOrder() == 0);
    CHECK(b.Lookup(5010 * ms, &s) == LookupStatus::kOk);
  }

  // Lookup waits for the bracketing sample when asked to, and returns early.
  {
    InterpBuffer<PoseSample> b;
    b.Push({0, {0, 0, 0}, {}});
    std::thread late([&] {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      b.Push({20 * ms, {2, 0, 0}, {}});
    });
    PoseSample s;
    int64_t t0 = MonoNowNs();
    LookupStatus st = b.Lookup(10 * ms, &s, std::chrono::milliseconds(500));
    double waited_ms = (MonoNowNs() - t0) / 1e6;
    late.join();
    CHECK(st == LookupStatus::kOk && Near(s.p_enu.x, 1));
    CHECK(waited_ms < 200);
  }

  // Geodetic interpolation.
  {
    InterpBuffer<GeoSample> b;
    b.Push({0, 28.0, 77.0, 200});
    b.Push({100 * ms, 28.001, 77.002, 210});
    GeoSample g;
    CHECK(b.Lookup(25 * ms, &g) == LookupStatus::kOk);
    CHECK(Near(g.lat_deg, 28.00025, 1e-12) && Near(g.lon_deg, 77.0005, 1e-12) && Near(g.alt_m, 202.5));
  }

  // Clock map: monotonic + offset tracks realtime to well under a millisecond.
  {
    int64_t off = MonoToRealtimeOffsetNs();
    int64_t err = (MonoNowNs() + off) - RosNowNs();
    CHECK(std::llabs(err) < 1'000'000);
  }

  // Bounded queue: drop-oldest keeps the newest; blocking mode keeps all.
  {
    BoundedQueue<int> q(2, true);
    for (int i = 0; i < 5; ++i) q.Push(i);
    int v;
    CHECK(q.Pop(&v) && v == 3);
    CHECK(q.Pop(&v) && v == 4);
    CHECK(q.Dropped() == 3);
    q.Close();
    CHECK(!q.Pop(&v));

    BoundedQueue<int> b(1, false);
    std::thread prod([&] {
      for (int i = 0; i < 100; ++i) b.Push(i);
      b.Close();
    });
    int sum = 0, n = 0;
    while (b.Pop(&v)) sum += v, ++n;
    prod.join();
    CHECK(n == 100 && sum == 4950);
  }

  std::printf(failures ? "%d FAILED\n" : "all pose/queue tests passed\n", failures);
  return failures ? 1 : 0;
}
