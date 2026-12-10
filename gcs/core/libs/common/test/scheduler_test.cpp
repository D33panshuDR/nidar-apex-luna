#include <gtest/gtest.h>

#include <vector>

#include "rs/common/scheduler.hpp"

namespace rs {
using namespace std::chrono_literals;

TEST(ManualScheduler, RunsTimersInTimeOrder) {
  ManualScheduler s;
  std::vector<int> order;
  s.schedule_after(30ms, [&] { order.push_back(3); });
  s.schedule_after(10ms, [&] { order.push_back(1); });
  s.schedule_after(20ms, [&] { order.push_back(2); });
  s.advance(15ms);
  EXPECT_EQ(order, (std::vector<int>{1}));
  s.advance(20ms);
  EXPECT_EQ(order, (std::vector<int>{1, 2, 3}));
}

TEST(ManualScheduler, CancelledTimerDoesNotRun) {
  ManualScheduler s;
  bool ran = false;
  auto id = s.schedule_after(10ms, [&] { ran = true; });
  s.cancel(id);
  s.advance(1s);
  EXPECT_FALSE(ran);
}

TEST(ManualScheduler, TimerScheduledFromTimerRunsWithinSameAdvance) {
  ManualScheduler s;
  int n = 0;
  s.schedule_after(10ms, [&] {
    ++n;
    s.schedule_after(10ms, [&] { ++n; });
  });
  s.advance(25ms);
  EXPECT_EQ(n, 2);
}

TEST(PeriodicTimer, FiresEveryPeriodAndStopsOnDestruction) {
  ManualScheduler s;
  int n = 0;
  {
    PeriodicTimer t(s, 100ms, [&] { ++n; });
    s.advance(350ms);
    EXPECT_EQ(n, 3);
  }
  s.advance(1s);
  EXPECT_EQ(n, 3);
}

}  // namespace rs
