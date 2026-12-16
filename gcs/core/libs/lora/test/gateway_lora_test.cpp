// The GCS side of the LoRa link end to end in one process: CommsGateway with an IP binding and a LoRa binding
// (LoraHub adapter + LoraCodec), a fake ROOT radio standing in for the module.
#include <gtest/gtest.h>

#include "rs/comms/adapters.hpp"
#include "rs/comms/codecs.hpp"
#include "rs/comms/gateway.hpp"
#include "rs/lora/codec.hpp"
#include "rs/lora/hub.hpp"

namespace rs::lora {
namespace {

using namespace std::chrono_literals;

const Key kKey(16, 0x5A);
const Eui kDrone{1, 2, 3, 4, 5, 6, 7, 11};

class FakeRadio final : public ILoraRadio {
 public:
  Status start(RxHandler on_rx) override {
    on_rx_ = std::move(on_rx);
    return ok();
  }
  void send(std::vector<uint8_t> frame, std::optional<Eui> dest) override { sent.push_back({std::move(frame), dest}); }
  RadioStatus status() const override { return {true, "FAKE", 0, 0, 0}; }
  void stop() override {}
  void hear(const Frame& f) { on_rx_(LoraRx{*seal(kKey, *encode(f)), kDrone, -70.0F, 8.0F}); }
  template <class T>
  std::vector<T> sent_of() const {
    std::vector<T> out;
    for (const auto& s : sent) {
      const auto f = decode(*open_sealed(kKey, s.first));
      if (f && std::holds_alternative<T>(*f)) out.push_back(std::get<T>(*f));
    }
    return out;
  }
  std::vector<Command> commands() const {
    std::vector<Command> out;
    for (const auto& s : sent) {
      const auto f = decode(*open_sealed(kKey, s.first));
      if (f && std::holds_alternative<Command>(*f)) out.push_back(std::get<Command>(*f));
    }
    return out;
  }

  std::vector<std::pair<std::vector<uint8_t>, std::optional<Eui>>> sent;

 private:
  RxHandler on_rx_;
};

class GatewayLoraTest : public ::testing::Test {
 protected:
  void SetUp() override {
    auto r = std::make_unique<FakeRadio>();
    radio = r.get();
    hub = std::make_unique<LoraHub>(sched, std::move(r), kKey, lora_pol, std::make_shared<NullLogger>());
    hub->set_slots(1);
    ASSERT_TRUE(hub->start());
    gw = std::make_unique<comms::CommsGateway>(sched, pol, std::make_unique<comms::DefaultRoutingPolicy>(),
                                               std::make_shared<NullLogger>(), bus, 255, 190);
    std::vector<comms::AdapterBinding> b;
    auto m = std::make_unique<comms::MockAdapter>(comms::Transport::kIp, "udp");
    ip = m.get();
    b.push_back({std::move(m), std::make_unique<comms::RawMavlinkCodec>()});
    b.push_back({hub->make_adapter(11, "lora:D1"), std::make_unique<LoraCodec>(geo::LatLon{-35.363262, 149.165237}, 255, 190)});
    ASSERT_TRUE(gw->add_peer({11}, "D1", std::move(b)));
    ASSERT_TRUE(gw->start());
  }
  void ip_heartbeats(Duration dur) {
    comms::RawMavlinkCodec c;
    for (auto t = Duration::zero(); t < dur; t += 100ms) {
      mavlink_message_t m;
      mavlink_msg_heartbeat_pack(11, 1, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 5,
                                 MAV_STATE_ACTIVE);
      ip->inject(*c.encode(m));
      sched.advance(100ms);
    }
  }
  // One status frame per LoRa cycle (1 s with the policy below), the IP link silent.
  void lora_only(Duration dur) {
    for (auto t = Duration::zero(); t < dur; t += hub->cycle()) {
      radio->hear(StatusPos{{11, seq++, drone_flags::kArmed, 5}, 70, 10.0, 20.0});
      sched.advance(hub->cycle());
    }
  }
  static mavlink_message_t rtl() {
    mavlink_message_t m;
    mavlink_msg_command_long_pack(255, 190, &m, 11, 1, MAV_CMD_DO_SET_MODE, 0, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6, 0, 0, 0, 0, 0);
    return m;
  }

  static CommsPolicy policy() {
    CommsPolicy p;
    p.lora_link_down_after_s = 8.0;
    return p;
  }
  static LoraPolicy lora_policy() {
    LoraPolicy p;
    p.slot_ms = 250;
    p.window_ms = 750;
    return p;
  }

  ManualScheduler sched;
  CommsPolicy pol = policy();
  LoraPolicy lora_pol = lora_policy();
  EventBus bus{std::make_shared<NullLogger>(), 1000};
  FakeRadio* radio{nullptr};
  comms::MockAdapter* ip{nullptr};
  std::unique_ptr<LoraHub> hub;
  std::unique_ptr<comms::CommsGateway> gw;
  uint8_t seq{1};
};

TEST_F(GatewayLoraTest, IpSilenceWithLoraStatusIsLoraOnly) {
  ip_heartbeats(5s);

  lora_only(15s);

  EXPECT_EQ(gw->link_state({11}), comms::CompositeLinkState::kLoraOnly);
}

TEST_F(GatewayLoraTest, LoraStatusArrivesAsHeartbeatAndCompactStatus) {
  std::vector<uint32_t> ids;
  auto sub = gw->subscribe({.sysid = 11, .msgids = {}}, [&](const comms::InboundMessage& in) {
    if (in.via == comms::Transport::kLora) ids.push_back(in.msg.msgid);
  });

  lora_only(1s);

  EXPECT_EQ(ids, (std::vector<uint32_t>{MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_MSG_ID_RS_VEHICLE_STATUS_COMPACT}));
}

TEST_F(GatewayLoraTest, RtlWhileLoraOnlyGoesOutAsACmdFrame) {
  ip_heartbeats(5s);
  lora_only(15s);

  ASSERT_TRUE(gw->send({11}, rtl(), {.cls = comms::MessageClass::kSafetyCommand}));
  sched.advance(hub->cycle());

  ASSERT_FALSE(radio->commands().empty());
  EXPECT_EQ(radio->commands().back().cmd, Cmd::kRtl);
  EXPECT_EQ(radio->commands().back().target, 11);
}

TEST_F(GatewayLoraTest, LoraAckBecomesCommandAckForTheGcs) {
  ip_heartbeats(5s);
  lora_only(15s);
  ASSERT_TRUE(gw->send({11}, rtl(), {.cls = comms::MessageClass::kSafetyCommand}));
  sched.advance(hub->cycle());
  ASSERT_FALSE(radio->commands().empty());
  std::optional<mavlink_command_ack_t> ack;
  auto sub = gw->subscribe({.sysid = 11, .msgids = {MAVLINK_MSG_ID_COMMAND_ACK}}, [&](const comms::InboundMessage& in) {
    mavlink_command_ack_t a;
    mavlink_msg_command_ack_decode(&in.msg, &a);
    ack = a;
  });

  radio->hear(Ack{{11, seq++, drone_flags::kArmed, 6}, Cmd::kRtl, CmdResult::kOk, radio->commands().back().cmd_id});

  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->command, MAV_CMD_DO_SET_MODE);
  EXPECT_EQ(ack->result, MAV_RESULT_ACCEPTED);
  EXPECT_EQ(ack->target_system, 255);
}

TEST_F(GatewayLoraTest, DeliveryTaskWhileLoraOnlyGoesOutAsATaskFrame) {
  ip_heartbeats(5s);
  lora_only(15s);
  mavlink_message_t m;
  const auto drop = geo::offset({-35.363262, 149.165237}, 30, 40);
  mavlink_msg_rs_delivery_task_pack(255, 190, &m, 7, static_cast<int32_t>(std::lround(drop.lat_deg * 1e7)),
                                    static_cast<int32_t>(std::lround(drop.lon_deg * 1e7)), 3, 80, 300, 0, 11, 255, 0);

  ASSERT_TRUE(gw->send({11}, m, {.cls = comms::MessageClass::kTaskCommand}));
  sched.advance(hub->cycle());

  const auto tasks = radio->sent_of<Task>();
  ASSERT_EQ(tasks.size(), 1U);
  EXPECT_EQ(tasks[0].task_id, 7);
  EXPECT_NEAR(tasks[0].east_m, 30, 0.051);
  EXPECT_NEAR(tasks[0].north_m, 40, 0.051);
}

TEST_F(GatewayLoraTest, GotoWhileLoraOnlyGoesOutAsAGotoFrame) {
  ip_heartbeats(5s);
  lora_only(15s);
  mavlink_message_t m;
  mavlink_msg_set_position_target_global_int_pack(255, 190, &m, 0, 11, 1, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0x0FF8, -353630000,
                                                  1491650000, 20, 0, 0, 0, 0, 0, 0, 0, 0);

  ASSERT_TRUE(gw->send({11}, m, {.cls = comms::MessageClass::kTaskCommand}));
  sched.advance(hub->cycle());

  ASSERT_FALSE(radio->sent_of<Goto>().empty());
  EXPECT_DOUBLE_EQ(radio->sent_of<Goto>().front().alt_m, 20.0);
}

TEST_F(GatewayLoraTest, LoraReportReachesTheMissionDeskAsATargetReport) {
  std::optional<mavlink_rs_target_report_t> report;
  auto sub = gw->subscribe({.sysid = 11, .msgids = {MAVLINK_MSG_ID_RS_TARGET_REPORT}}, [&](const comms::InboundMessage& in) {
    mavlink_rs_target_report_t r;
    mavlink_msg_rs_target_report_decode(&in.msg, &r);
    report = r;
  });

  radio->hear(Report{{11, seq++, drone_flags::kArmed, 4}, 300, 2, 48.3, -12.5, 1.2, 87, 14, 1, 0});

  ASSERT_TRUE(report.has_value());
  EXPECT_EQ(report->report_seq, 300U);
  EXPECT_EQ(report->n_obs, 14);
}

}  // namespace
}  // namespace rs::lora
