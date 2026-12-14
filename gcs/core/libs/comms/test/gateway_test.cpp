#include <gtest/gtest.h>

#include "rs/comms/adapters.hpp"
#include "rs/comms/gateway.hpp"
#include "test_util.hpp"

namespace rs::comms {
using namespace std::chrono_literals;
using test::FakeVehicle;

class GatewayTest : public ::testing::Test {
 protected:
  void make(int bindings = 1) {
    gw = std::make_unique<CommsGateway>(sched, pol, std::make_unique<DefaultRoutingPolicy>(),
                                        std::make_shared<NullLogger>(), bus, 255, 190);
    std::vector<AdapterBinding> bs;
    for (int i = 0; i < bindings; ++i) {
      auto m = std::make_unique<MockAdapter>(i == 0 ? Transport::kIp : Transport::kLora, i == 0 ? "udp" : "lora");
      mocks.push_back(m.get());
      bs.push_back({std::move(m), std::make_unique<RawMavlinkCodec>()});
    }
    ASSERT_TRUE(gw->add_peer({11}, "D1", std::move(bs)));
    ASSERT_TRUE(gw->start());
  }
  // Feed heartbeats at 10 Hz over `dur` on mock `idx`.
  void feed(Duration dur, size_t idx = 0) {
    for (auto t = Duration::zero(); t < dur; t += 100ms) {
      mocks[idx]->inject(veh.heartbeat());
      sched.advance(100ms);
    }
  }
  mavlink_message_t cmd() {
    mavlink_message_t m;
    mavlink_msg_command_long_pack(255, 190, &m, 11, 1, MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0);
    return m;
  }

  ManualScheduler sched;
  CommsPolicy pol;
  EventBus bus{std::make_shared<NullLogger>(), 1000};
  std::unique_ptr<CommsGateway> gw;
  std::vector<MockAdapter*> mocks;
  FakeVehicle veh{11};
};

TEST_F(GatewayTest, DispatchesToMatchingSubscribersOnly) {
  make();
  int hb = 0, other = 0;
  auto s1 = gw->subscribe({.sysid = 11, .msgids = {MAVLINK_MSG_ID_HEARTBEAT}}, [&](const InboundMessage& in) {
    EXPECT_EQ(in.from.sysid, 11);
    ++hb;
  });
  auto s2 = gw->subscribe({.sysid = 11, .msgids = {MAVLINK_MSG_ID_SYS_STATUS}}, [&](const InboundMessage&) { ++other; });
  mocks[0]->inject(veh.heartbeat());
  EXPECT_EQ(hb, 1);
  EXPECT_EQ(other, 0);
  s1.reset();
  mocks[0]->inject(veh.heartbeat());
  EXPECT_EQ(hb, 1);
}

TEST_F(GatewayTest, UnexpectedSysidIsDroppedAndReportedOnce) {
  make();
  int n = 0;
  auto s = gw->subscribe({}, [&](const InboundMessage&) { ++n; });
  FakeVehicle intruder{12};
  mocks[0]->inject(intruder.heartbeat());
  mocks[0]->inject(intruder.heartbeat());
  EXPECT_EQ(n, 0);
  int events = 0;
  for (const auto& e : bus.last(100)) events += e.type == "UnexpectedSysid";
  EXPECT_EQ(events, 1);
}

TEST_F(GatewayTest, LinkComesUpThenGoesDownOnSilence) {
  make();
  std::vector<CompositeLinkState> seen;
  auto s = gw->on_link_state([&](PeerId, CompositeLinkState st, const LinkReport&) { seen.push_back(st); });
  EXPECT_EQ(gw->link_state({11}), CompositeLinkState::kNoLink);
  feed(10s);
  EXPECT_EQ(gw->link_state({11}), CompositeLinkState::kIpHealthy);
  sched.advance(4s);
  EXPECT_EQ(gw->link_state({11}), CompositeLinkState::kNoLink);
  ASSERT_GE(seen.size(), 3u);
  EXPECT_EQ(seen.front(), CompositeLinkState::kIpRecovering);
  EXPECT_EQ(seen.back(), CompositeLinkState::kNoLink);
}

TEST_F(GatewayTest, SendsCommandOnIpAndReportsSent) {
  make();
  feed(10s);
  mocks[0]->sent.clear();
  std::vector<DeliveryStatus> ds;
  auto s = gw->on_delivery([&](MsgHandle, DeliveryStatus d) { ds.push_back(d); });
  auto h = gw->send({11}, cmd(), {.cls = MessageClass::kTaskCommand});
  ASSERT_TRUE(h);
  sched.run_pending();
  const auto msgs = test::parse({mocks[0]->sent.begin(), mocks[0]->sent.end()});
  ASSERT_EQ(msgs.size(), 1u);
  EXPECT_EQ(msgs[0].msgid, MAVLINK_MSG_ID_COMMAND_LONG);
  EXPECT_EQ(msgs[0].sysid, 255);
  ASSERT_EQ(ds.size(), 1u);
  EXPECT_EQ(ds[0], DeliveryStatus::kSent);
}

TEST_F(GatewayTest, NoLinkConfigIsRefusedReliableTaskQueuedAndFlushedOnRecovery) {
  make();
  mavlink_message_t p;
  const char id[16] = "FS_GCS_ENABLE";  // the pack function copies the whole field
  mavlink_msg_param_request_read_pack(255, 190, &p, 11, 1, id, -1);
  auto r = gw->send({11}, p, {.cls = MessageClass::kConfig});
  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kNoRoute);

  ASSERT_TRUE(gw->send({11}, cmd(), {.cls = MessageClass::kTaskCommand, .ttl = 30s, .reliable = true}));
  const auto only_cmds = [&] {
    int n = 0;
    for (const auto& m : test::parse({mocks[0]->sent.begin(), mocks[0]->sent.end()})) n += m.msgid == MAVLINK_MSG_ID_COMMAND_LONG;
    return n;
  };
  EXPECT_EQ(only_cmds(), 0);
  feed(3s);  // link -> IP_RECOVERING flushes the queue
  EXPECT_EQ(only_cmds(), 1);
}

TEST_F(GatewayTest, QueuedMessagesExpire) {
  make();
  std::vector<DeliveryStatus> ds;
  auto s = gw->on_delivery([&](MsgHandle, DeliveryStatus d) { ds.push_back(d); });
  ASSERT_TRUE(gw->send({11}, cmd(), {.cls = MessageClass::kTaskCommand, .ttl = 1s, .reliable = true}));
  sched.advance(2s);
  ASSERT_EQ(ds.size(), 2u);
  EXPECT_EQ(ds[0], DeliveryStatus::kQueued);
  EXPECT_EQ(ds[1], DeliveryStatus::kExpired);
}

TEST_F(GatewayTest, SendFailureIsReportedWithCause) {
  make();
  feed(10s);
  mocks[0]->fail_sends = true;
  auto r = gw->send({11}, cmd(), {.cls = MessageClass::kTaskCommand});
  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kLinkDown);
  EXPECT_FALSE(r.error().cause == nullptr);
}

TEST_F(GatewayTest, UnknownPeerIsNotFound) {
  make();
  auto r = gw->send({99}, cmd(), {});
  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kNotFound);
}

// UT-COM-09: the same frame arriving on two transports is delivered once.
TEST_F(GatewayTest, CrossTransportDuplicatesAreSuppressed) {
  make(2);
  int n = 0;
  auto s = gw->subscribe({.sysid = 11, .msgids = {MAVLINK_MSG_ID_HEARTBEAT}}, [&](const InboundMessage&) { ++n; });
  const auto f = veh.heartbeat();
  mocks[0]->inject(f);
  mocks[1]->inject(f);
  EXPECT_EQ(n, 1);
  mocks[1]->inject(veh.heartbeat());  // a new frame (new seq) passes
  EXPECT_EQ(n, 2);
  EXPECT_EQ(gw->dump()["D1"]["dup_cross_transport"], 1);
}

TEST_F(GatewayTest, TimesyncReplyGivesRttSample) {
  make();
  feed(1500ms);
  // Find the TIMESYNC request we sent and answer it 40 ms later.
  mavlink_message_t req{};
  bool found = false;
  for (const auto& m : test::parse({mocks[0]->sent.begin(), mocks[0]->sent.end()})) {
    if (m.msgid == MAVLINK_MSG_ID_TIMESYNC) {
      req = m;
      found = true;
    }
  }
  ASSERT_TRUE(found);
  mavlink_timesync_t ts;
  mavlink_msg_timesync_decode(&req, &ts);
  sched.advance(40ms);
  mavlink_message_t reply;
  mavlink_msg_timesync_pack(11, 1, &reply, 12345, ts.tc1 == 0 ? ts.ts1 : 0);
  mocks[0]->inject(veh.frame(reply));
  const auto rep = gw->link_report({11});
  ASSERT_EQ(rep.transports.size(), 1u);
  EXPECT_GT(rep.transports[0].rtt_ms, 0.0);
}

TEST_F(GatewayTest, AnswerToAnOlderTimesyncStillCounts) {
  make();
  feed(3500ms);
  std::vector<int64_t> asked;
  for (const auto& m : test::parse({mocks[0]->sent.begin(), mocks[0]->sent.end()})) {
    if (m.msgid == MAVLINK_MSG_ID_TIMESYNC) asked.push_back(mavlink_msg_timesync_get_ts1(&m));
  }
  ASSERT_GE(asked.size(), 3u);

  mavlink_message_t reply;
  mavlink_msg_timesync_pack(11, 1, &reply, 12345, asked[asked.size() - 2]);  // round trip > one period
  mocks[0]->inject(veh.frame(reply));

  EXPECT_GT(gw->link_report({11}).transports[0].rtt_ms, 1000.0);
  EXPECT_EQ(gw->link_report({11}).uplink, UplinkState::kOk);
}

TEST_F(GatewayTest, BlockedUplinkIsReportedOnceWhileTelemetryStaysHealthy) {
  make();

  feed(12s);

  EXPECT_EQ(gw->link_state({11}), CompositeLinkState::kIpHealthy);
  EXPECT_EQ(gw->link_report({11}).uplink, UplinkState::kBlocked);
  int events = 0;
  for (const auto& e : bus.last(100)) events += e.type == "UplinkStateChanged" && e.severity == Severity::kError;
  EXPECT_EQ(events, 1);
}

TEST_F(GatewayTest, AnotherGcsWithOurSysidIsCalledOut) {
  make();
  FakeVehicle mission_planner(255, 190);

  mocks[0]->inject(mission_planner.heartbeat());

  bool seen = false;
  for (const auto& e : bus.last(100)) seen |= e.type == "DuplicateGcs" && e.vehicle == "D1";
  EXPECT_TRUE(seen);
  EXPECT_EQ(gw->peer_diagnostics({11})["duplicate_gcs"], true);
  sched.advance(31s);
  EXPECT_EQ(gw->peer_diagnostics({11})["duplicate_gcs"], false);  // switched off or reconfigured
}

}  // namespace rs::comms

namespace rs::comms {
TEST_F(GatewayTest, ConfigClassIsSentWhenHealthy) {
  make();
  feed(10s);
  ASSERT_EQ(gw->link_state({11}), CompositeLinkState::kIpHealthy);
  mavlink_message_t p;
  const char id[16] = "RTL_ALT";
  mavlink_msg_param_request_read_pack(255, 190, &p, 11, 1, id, -1);
  auto r = gw->send({11}, p, {.cls = MessageClass::kConfig});
  ASSERT_TRUE(r) << r.error().describe();
}

TEST_F(GatewayTest, PeerAddedAfterStartReceivesImmediately) {
  make();
  auto m = std::make_unique<MockAdapter>(Transport::kIp, "udp2");
  auto* mock = m.get();
  std::vector<AdapterBinding> bs;
  bs.push_back({std::move(m), std::make_unique<RawMavlinkCodec>()});
  FakeVehicle d2{12};
  int hb = 0;
  auto sub = gw->subscribe({.sysid = 12, .msgids = {MAVLINK_MSG_ID_HEARTBEAT}}, [&](const InboundMessage&) { ++hb; });

  ASSERT_TRUE(gw->add_peer({12}, "D2", std::move(bs)));
  mock->inject(d2.heartbeat());

  EXPECT_EQ(hb, 1);
}

TEST_F(GatewayTest, DuplicatePeerIsAConflict) {
  make();
  std::vector<AdapterBinding> bs;
  bs.push_back({std::make_unique<MockAdapter>(), std::make_unique<RawMavlinkCodec>()});

  EXPECT_EQ(gw->add_peer({11}, "D1", std::move(bs)).error().code, ErrorCode::kConflict);
}

TEST_F(GatewayTest, DisabledPeerIsSilentUnreachableAndNoLink) {
  make();
  feed(3s);
  int hb = 0;
  auto sub = gw->subscribe({.sysid = 11, .msgids = {MAVLINK_MSG_ID_HEARTBEAT}}, [&](const InboundMessage&) { ++hb; });

  ASSERT_TRUE(gw->set_peer_enabled({11}, false));
  mocks[0]->inject(veh.heartbeat());

  EXPECT_EQ(hb, 0);
  EXPECT_EQ(gw->send({11}, cmd(), {}).error().code, ErrorCode::kVehicleUnavailable);
  EXPECT_EQ(gw->link_state({11}), CompositeLinkState::kNoLink);
  EXPECT_FALSE(gw->peer_enabled({11}));
  EXPECT_EQ(gw->peer_diagnostics({11})["enabled"], false);
}

TEST_F(GatewayTest, ReenabledPeerReceivesAgain) {
  make();
  ASSERT_TRUE(gw->set_peer_enabled({11}, false));
  int hb = 0;
  auto sub = gw->subscribe({.sysid = 11, .msgids = {MAVLINK_MSG_ID_HEARTBEAT}}, [&](const InboundMessage&) { ++hb; });

  ASSERT_TRUE(gw->set_peer_enabled({11}, true));
  mocks[0]->inject(veh.heartbeat());

  EXPECT_EQ(hb, 1);
}

TEST_F(GatewayTest, DiagnosticsListUnexpectedSysids) {
  make();
  FakeVehicle stranger{42};

  mocks[0]->inject(stranger.heartbeat());

  EXPECT_EQ(gw->peer_diagnostics({11})["unexpected_sysids"], nlohmann::json::array({42}));
  EXPECT_TRUE(gw->peer_diagnostics({99}).empty());
}

TEST_F(GatewayTest, RenumberedPeerHearsTheNewSysidOnTheSameAdapter) {
  make();
  FakeVehicle renamed{42};
  mocks[0]->inject(renamed.heartbeat());
  EXPECT_TRUE(gw->stranger_heard({11}, 42, 5s));
  EXPECT_FALSE(gw->stranger_heard({11}, 43, 5s));
  sched.advance(6s);
  EXPECT_FALSE(gw->stranger_heard({11}, 42, 5s));
  int hb = 0;
  auto sub = gw->subscribe({.sysid = 42, .msgids = {MAVLINK_MSG_ID_HEARTBEAT}}, [&](const InboundMessage& in) { hb += in.from.sysid; });

  ASSERT_TRUE(gw->renumber_peer({11}, {42}));
  mocks[0]->inject(renamed.heartbeat());

  EXPECT_EQ(hb, 42);
  EXPECT_FALSE(gw->peer_enabled({11}));
  EXPECT_TRUE(gw->peer_enabled({42}));
  EXPECT_EQ(gw->renumber_peer({11}, {50}).error().code, ErrorCode::kNotFound);
  EXPECT_EQ(gw->renumber_peer({42}, {42}).error().code, ErrorCode::kConflict);
}

}  // namespace rs::comms
