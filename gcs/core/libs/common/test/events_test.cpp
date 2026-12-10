#include <gtest/gtest.h>

#include <thread>

#include "rs/common/events.hpp"

namespace rs {
using namespace std::chrono_literals;

TEST(EventBus, AssignsSequenceAndReplaysLastN) {
  auto log = std::make_shared<CapturingLogger>();
  EventBus bus(log, 3);
  for (int i = 0; i < 5; ++i) bus.publish(make_event("T", Severity::kInfo, "e" + std::to_string(i)));
  auto last = bus.last(10);
  ASSERT_EQ(last.size(), 3u);  // capacity
  EXPECT_EQ(last.front().seq, 3u);
  EXPECT_EQ(last.back().message, "e4");
  EXPECT_EQ(bus.since(4).size(), 1u);
  EXPECT_TRUE(log->contains("e4"));
}

TEST(EventBus, ListenersAndWaiters) {
  EventBus bus(std::make_shared<NullLogger>());
  int seen = 0;
  auto id = bus.add_listener([&](const Event&) { ++seen; });
  std::thread t([&] {
    std::this_thread::sleep_for(20ms);
    bus.publish(make_event("T", Severity::kWarn, "x"));
  });
  EXPECT_TRUE(bus.wait_after(0, 2s));
  t.join();
  bus.remove_listener(id);
  bus.publish(make_event("T", Severity::kInfo, "y"));
  EXPECT_EQ(seen, 1);
  bus.close();
  EXPECT_FALSE(bus.wait_after(bus.last_seq(), 1s));
}

}  // namespace rs
