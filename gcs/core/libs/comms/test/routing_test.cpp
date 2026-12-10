#include <gtest/gtest.h>

#include "rs/comms/routing.hpp"

namespace rs::comms {

using C = MessageClass;
using S = CompositeLinkState;

const std::vector<Transport> kIpOnly{Transport::kIp};
const std::vector<Transport> kIpLora{Transport::kIp, Transport::kLora};

RouteDecision r(C c, S s, const std::vector<Transport>& a, bool reliable = false) {
  return DefaultRoutingPolicy{}.route(c, s, a, reliable);
}

TEST(Routing, StageAIpOnlyHealthySendsEverythingOnIp) {
  for (C c : {C::kSafetyAlert, C::kSafetyCommand, C::kTaskCommand, C::kResponse, C::kStatus, C::kTargetReport,
              C::kTelemetry, C::kConfig, C::kDiagnostics}) {
    const auto d = r(c, S::kIpHealthy, kIpOnly);
    EXPECT_EQ(d.mode, RouteMode::kSend) << to_string(c);
    EXPECT_EQ(d.transports, kIpOnly) << to_string(c);
  }
}

TEST(Routing, SafetyIsReplicatedWhenLoraExists) {
  EXPECT_EQ(r(C::kSafetyCommand, S::kIpHealthy, kIpLora).mode, RouteMode::kReplicate);
  EXPECT_EQ(r(C::kTaskCommand, S::kIpHealthy, kIpLora).transports, kIpOnly);
  EXPECT_EQ(r(C::kTaskCommand, S::kIpDegraded, kIpLora).mode, RouteMode::kReplicate);
}

TEST(Routing, LoraOnlyCarriesC0toC5ButNotConfigOrTelemetry) {
  EXPECT_EQ(r(C::kTaskCommand, S::kLoraOnly, kIpLora).transports, std::vector<Transport>{Transport::kLora});
  EXPECT_EQ(r(C::kConfig, S::kLoraOnly, kIpLora).mode, RouteMode::kNoRoute);
  EXPECT_EQ(r(C::kTelemetry, S::kLoraOnly, kIpLora).mode, RouteMode::kDrop);
}

TEST(Routing, NoLinkSendsSafetyBlindQueuesReliableAndRefusesConfig) {
  EXPECT_EQ(r(C::kSafetyCommand, S::kNoLink, kIpOnly).mode, RouteMode::kSend);
  EXPECT_EQ(r(C::kStatus, S::kNoLink, kIpOnly).mode, RouteMode::kSend);
  EXPECT_EQ(r(C::kTaskCommand, S::kNoLink, kIpOnly, true).mode, RouteMode::kQueue);
  EXPECT_EQ(r(C::kTargetReport, S::kNoLink, kIpOnly).mode, RouteMode::kQueue);
  EXPECT_EQ(r(C::kConfig, S::kNoLink, kIpOnly).mode, RouteMode::kNoRoute);
  EXPECT_EQ(r(C::kTelemetry, S::kNoLink, kIpOnly).mode, RouteMode::kDrop);
}

TEST(Routing, RecoveringPrefersLoraForTasksUntilReconciled) {
  EXPECT_EQ(r(C::kTaskCommand, S::kIpRecovering, kIpLora).transports, std::vector<Transport>{Transport::kLora});
  EXPECT_EQ(r(C::kTaskCommand, S::kIpRecovering, kIpOnly).transports, kIpOnly);
}

}  // namespace rs::comms

#include "rs/comms/codecs.hpp"
namespace rs::comms {
// Regression: re-encoding an already finalised, zero-trimmed frame must not pull CRC bytes into the payload.
TEST(RawCodec, ReencodeOfTrimmedFramePreservesPayloadAndSplitStreamDecodes) {
  mavlink_message_t m;
  mavlink_msg_timesync_pack(255, 190, &m, 0, 1000100000000LL);
  RawMavlinkCodec a, b;
  auto bytes = a.encode(m);
  ASSERT_TRUE(bytes);
  std::vector<mavlink_message_t> out;
  // feed one byte at a time, twice
  for (int rep = 0; rep < 2; ++rep)
    for (uint8_t c : *bytes) b.decode(std::span<const uint8_t>(&c, 1), [&](const mavlink_message_t& x) { out.push_back(x); });
  ASSERT_EQ(out.size(), 2u);
  mavlink_timesync_t ts;
  mavlink_msg_timesync_decode(&out[0], &ts);
  EXPECT_EQ(ts.ts1, 1000100000000LL);
  EXPECT_EQ(ts.tc1, 0);
  EXPECT_EQ(b.decode_errors(), 0u);
  EXPECT_EQ(static_cast<uint8_t>(out[1].seq - out[0].seq), 0);  // same bytes fed twice
}
TEST(RawCodec, CorruptFrameCountsDecodeError) {
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(11, 1, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, 0);
  RawMavlinkCodec a, b;
  auto bytes = *a.encode(m);
  bytes[12] ^= 0xFF;
  int n = 0;
  b.decode(bytes, [&](const mavlink_message_t&) { ++n; });
  EXPECT_EQ(n, 0);
  EXPECT_EQ(b.decode_errors(), 1u);
}
}  // namespace rs::comms
