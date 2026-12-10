#include <gtest/gtest.h>

#include "rs/comms/adapters.hpp"

namespace rs::comms {
using namespace std::chrono_literals;

TEST(FaultyAdapter, BlackoutDropsBothDirectionsAndExpires) {
  ManualScheduler s;
  auto mock = std::make_unique<MockAdapter>();
  MockAdapter* m = mock.get();
  FaultyAdapter f(std::move(mock), s);
  int rx = 0;
  ASSERT_TRUE(f.start([&](std::span<const uint8_t>, const TransportAddress&, const RxMeta&) { ++rx; }));
  const std::vector<uint8_t> frame{1, 2, 3};
  f.set_faults({.blackout = true, .until = s.now() + 10s});
  ASSERT_TRUE(f.send(frame, {}));
  m->inject(frame);
  EXPECT_TRUE(m->sent.empty());
  EXPECT_EQ(rx, 0);
  s.advance(11s);
  ASSERT_TRUE(f.send(frame, {}));
  m->inject(frame);
  EXPECT_EQ(m->sent.size(), 1u);
  EXPECT_EQ(rx, 1);
}

TEST(FaultyAdapter, UplinkOnlyAndDelay) {
  ManualScheduler s;
  auto mock = std::make_unique<MockAdapter>();
  MockAdapter* m = mock.get();
  FaultyAdapter f(std::move(mock), s);
  int rx = 0;
  ASSERT_TRUE(f.start([&](std::span<const uint8_t>, const TransportAddress&, const RxMeta&) { ++rx; }));
  f.set_faults({.delay = 200ms, .downlink = false, .until = s.now() + 10s});
  const std::vector<uint8_t> frame{1};
  ASSERT_TRUE(f.send(frame, {}));
  m->inject(frame);
  EXPECT_EQ(rx, 1);  // downlink unaffected
  EXPECT_TRUE(m->sent.empty());
  s.advance(250ms);
  EXPECT_EQ(m->sent.size(), 1u);
}

TEST(FaultyAdapter, LossRateIsRoughlyConfigured) {
  ManualScheduler s;
  auto mock = std::make_unique<MockAdapter>();
  MockAdapter* m = mock.get();
  FaultyAdapter f(std::move(mock), s, 7);
  ASSERT_TRUE(f.start([](std::span<const uint8_t>, const TransportAddress&, const RxMeta&) {}));
  f.set_faults({.loss_pct = 30, .until = s.now() + 1000s});
  const std::vector<uint8_t> frame{1};
  for (int i = 0; i < 2000; ++i) ASSERT_TRUE(f.send(frame, {}));
  EXPECT_NEAR(static_cast<double>(m->sent.size()) / 2000.0, 0.7, 0.05);
}

}  // namespace rs::comms
