#include <gtest/gtest.h>

#include "rs/comms/link_health.hpp"
#include "test_util.hpp"

namespace rs::comms {
using namespace std::chrono_literals;

class LinkHealthTest : public ::testing::Test {
 protected:
  CommsPolicy pol;
  TimePoint t0{std::chrono::seconds(100)};
  mavlink_message_t msg(uint8_t seq) {
    mavlink_message_t m{};
    m.sysid = 11;
    m.compid = 1;
    m.seq = seq;
    return m;
  }
};

TEST_F(LinkHealthTest, DownUntilHeardContinuouslyThenUpThenDownOnSilence) {
  LinkHealthMonitor h(pol, Transport::kIp, "udp");
  EXPECT_EQ(h.evaluate(t0), TransportState::kDown);
  uint8_t seq = 0;
  TimePoint t = t0;
  for (int i = 0; i < 10; ++i, t += 100ms) h.on_rx(t, msg(seq++));
  EXPECT_EQ(h.evaluate(t), TransportState::kDown);  // only 1 s heard, link_up_after_s = 2
  for (int i = 0; i < 15; ++i, t += 100ms) h.on_rx(t, msg(seq++));
  EXPECT_EQ(h.evaluate(t), TransportState::kUp);
  EXPECT_NEAR(h.loss_pct(t), 0.0, 1e-9);
  EXPECT_EQ(h.evaluate(t + 3500ms), TransportState::kDown);
}

TEST_F(LinkHealthTest, LoraStaysUpThroughSilenceShorterThanItsOwnThreshold) {
  pol.lora_link_down_after_s = 8.0;
  LinkHealthMonitor h(pol, Transport::kLora, "lora");
  uint8_t seq = 0;
  TimePoint t = t0;
  for (int i = 0; i < 25; ++i, t += 100ms) h.on_rx(t, msg(seq++));

  EXPECT_EQ(h.evaluate(t + 5s), TransportState::kUp);
  EXPECT_EQ(h.evaluate(t + 9s), TransportState::kDown);
}

TEST_F(LinkHealthTest, SequenceGapsGiveLossAndDegradedState) {
  LinkHealthMonitor h(pol, Transport::kIp, "udp");
  TimePoint t = t0;
  uint8_t seq = 0;
  for (int i = 0; i < 30; ++i, t += 100ms) h.on_rx(t, msg(seq++));
  ASSERT_EQ(h.evaluate(t), TransportState::kUp);
  for (int i = 0; i < 40; ++i, t += 100ms) {
    seq = static_cast<uint8_t>(seq + 2);  // every second message lost
    h.on_rx(t, msg(seq));
  }
  EXPECT_GT(h.loss_pct(t), 40.0);
  EXPECT_EQ(h.evaluate(t), TransportState::kDegraded);
}

TEST_F(LinkHealthTest, UplinkIsBlockedWhenTelemetryFlowsButProbesGoUnanswered) {
  LinkHealthMonitor h(pol, Transport::kIp, "udp");
  TimePoint t = t0;
  uint8_t seq = 0;
  auto run = [&](Duration d, bool answered) {
    for (const TimePoint end = t + d; t < end; t += 100ms) {
      h.on_rx(t, msg(seq++));
      h.on_probe(t);
      if (answered) h.on_rtt_sample(t, 20);
      h.evaluate(t);
    }
  };

  run(4s, false);
  EXPECT_EQ(h.uplink(t), UplinkState::kUnknown);  // not asked for uplink_timeout_s yet
  run(2s, false);
  EXPECT_EQ(h.uplink(t), UplinkState::kBlocked);
  run(1s, true);
  EXPECT_EQ(h.uplink(t), UplinkState::kOk);
  EXPECT_TRUE(h.rtt_ms());
  run(6s, false);
  EXPECT_EQ(h.uplink(t), UplinkState::kBlocked);
  EXPECT_FALSE(h.rtt_ms());                       // a stale round trip must not look healthy
  EXPECT_EQ(h.evaluate(t), TransportState::kUp);  // the downlink itself is fine
  EXPECT_EQ(h.uplink(t + 10s), UplinkState::kUnknown);  // silent vehicle: link loss, not an uplink fault
}

TEST(CompositeLinkState, RecoveringHoldsThenHealthy) {
  CommsPolicy pol;
  CompositeLinkStateMachine c(pol);
  TimePoint t{std::chrono::seconds(10)};
  EXPECT_EQ(c.update(t, TransportState::kDown, std::nullopt), CompositeLinkState::kNoLink);
  EXPECT_EQ(c.update(t, TransportState::kUp, std::nullopt), CompositeLinkState::kIpRecovering);
  EXPECT_EQ(c.update(t + 2s, TransportState::kUp, std::nullopt), CompositeLinkState::kIpRecovering);
  EXPECT_EQ(c.update(t + 6s, TransportState::kUp, std::nullopt), CompositeLinkState::kIpHealthy);
  EXPECT_EQ(c.update(t + 7s, TransportState::kDegraded, std::nullopt), CompositeLinkState::kIpDegraded);
  EXPECT_EQ(c.update(t + 8s, TransportState::kDown, TransportState::kUp), CompositeLinkState::kLoraOnly);
  EXPECT_EQ(c.update(t + 9s, TransportState::kDown, TransportState::kDown), CompositeLinkState::kNoLink);
}

}  // namespace rs::comms
