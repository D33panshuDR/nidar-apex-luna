#include <gtest/gtest.h>

#include "rs/lora/hub.hpp"

namespace rs::lora {
namespace {

using namespace std::chrono_literals;

const Key kKey(16, 0x5A);

struct Sent {
  std::vector<uint8_t> frame;
  std::optional<Eui> dest;
};

class FakeRadio final : public ILoraRadio {
 public:
  Status start(RxHandler on_rx) override {
    on_rx_ = std::move(on_rx);
    return start_ok ? Status{} : fail(ErrorCode::kLinkDown, "no module");
  }
  void send(std::vector<uint8_t> frame, std::optional<Eui> dest) override { sent.push_back({std::move(frame), dest}); }
  RadioStatus status() const override { return {ok, ok ? "FAKE" : "unplugged", 0, 0, 0}; }
  void stop() override {}
  void hear(const Frame& f, std::optional<Eui> src, const Key& key = kKey) {
    on_rx_(LoraRx{*seal(key, *encode(f)), src, -70.0F, 8.5F});
  }
  Frame frame(size_t i) const { return *decode(*open_sealed(kKey, sent.at(i).frame)); }

  std::vector<Sent> sent;
  bool start_ok{true};
  bool ok{true};

 private:
  RxHandler on_rx_;
};

const Eui kEui11{1, 2, 3, 4, 5, 6, 7, 11};

class HubTest : public ::testing::Test {
 protected:
  void SetUp() override {
    auto r = std::make_unique<FakeRadio>();
    radio = r.get();
    pol.slot_ms = 250;
    pol.window_ms = 750;
    hub = std::make_unique<LoraHub>(sched, std::move(r), kKey, pol, std::make_shared<NullLogger>());
    hub->set_slots(4);
    ASSERT_TRUE(hub->start());
  }
  comms::ITransportAdapter& adapter(uint8_t sysid) {
    adapters.push_back(hub->make_adapter(sysid, "lora"));
    auto& a = *adapters.back();
    (void)a.start([this, sysid](std::span<const uint8_t> b, const comms::TransportAddress& from, const comms::RxMeta& meta) {
      rx[sysid].emplace_back(b.begin(), b.end());
      last_from = from.value;
      last_meta = meta;
    });
    return a;
  }
  std::vector<uint8_t> cmd_body(uint8_t target, Cmd c) { return *encode(Command{0, target, c, 1}); }
  static StatusPos status(uint8_t sysid, uint8_t seq) { return StatusPos{{sysid, seq, 0, 4}, 80, 0.0, 0.0}; }

  ManualScheduler sched;
  LoraPolicy pol;
  FakeRadio* radio{nullptr};
  std::unique_ptr<LoraHub> hub;
  std::vector<std::unique_ptr<comms::ITransportAdapter>> adapters;
  std::map<uint8_t, std::vector<std::vector<uint8_t>>> rx;
  std::string last_from;
  comms::RxMeta last_meta;
};

TEST_F(HubTest, CycleIsTheWindowPlusOneSlotPerDrone) { EXPECT_EQ(hub->cycle(), 1750ms); }

TEST_F(HubTest, MutedHubSendsNoBeaconUntilTheMuteEnds) {
  hub->mute_beacons_until(sched.now() + 3s);

  sched.advance(1750ms);
  const size_t while_muted = radio->sent.size();
  sched.advance(1750ms);  // cycle at 3.5 s, after the mute

  EXPECT_EQ(while_muted, 0U);
  EXPECT_EQ(radio->sent.size(), 1U);
}

TEST_F(HubTest, BeaconIsBroadcastEveryCycle) {
  sched.advance(1750ms * 2);

  ASSERT_EQ(radio->sent.size(), 2U);
  EXPECT_FALSE(radio->sent[0].dest);
  EXPECT_EQ(std::get<Beacon>(radio->frame(1)), (Beacon{2, true, 250, 750, 4}));
}

TEST_F(HubTest, StartFailsWhenTheRadioCannotStart) {
  auto r = std::make_unique<FakeRadio>();
  r->start_ok = false;
  LoraHub h(sched, std::move(r), kKey, pol, std::make_shared<NullLogger>());

  EXPECT_FALSE(h.start());
}

TEST_F(HubTest, DroneFrameReachesItsAdapterWithSignalQuality) {
  adapter(11);

  radio->hear(status(11, 1), kEui11);

  ASSERT_EQ(rx[11].size(), 1U);
  EXPECT_EQ(rx[11][0], *encode(status(11, 1)));
  EXPECT_EQ(last_from, "lora:01:02:03:04:05:06:07:0B");
  EXPECT_FLOAT_EQ(last_meta.rssi_dbm.value_or(0), -70.0F);
}

TEST_F(HubTest, FrameWithAnotherKeyIsDropped) {
  adapter(11);

  radio->hear(status(11, 1), kEui11, Key(16, 0x01));

  EXPECT_TRUE(rx[11].empty());
  EXPECT_EQ(hub->dump()["rejected_mac"], 1);
}

TEST_F(HubTest, ReplayedFrameIsDropped) {
  adapter(11);
  radio->hear(status(11, 5), kEui11);

  radio->hear(status(11, 5), kEui11);

  EXPECT_EQ(rx[11].size(), 1U);
  EXPECT_EQ(hub->dump()["rejected_replay"], 1);
}

TEST_F(HubTest, FrameFromASysidNotInTheFleetIsDropped) {
  adapter(11);

  radio->hear(status(42, 1), std::nullopt);

  EXPECT_TRUE(rx[11].empty());
  EXPECT_EQ(hub->dump()["strangers"]["42"], 1);
}

TEST_F(HubTest, CommandWaitsForTheWindowAfterTheBeacon) {
  auto& a = adapter(11);
  ASSERT_TRUE(a.send(cmd_body(11, Cmd::kRtl), {}));
  EXPECT_TRUE(radio->sent.empty());

  sched.advance(1750ms);

  ASSERT_EQ(radio->sent.size(), 2U);
  EXPECT_TRUE(std::holds_alternative<Beacon>(radio->frame(0)));
  const auto c = std::get<Command>(radio->frame(1));
  EXPECT_EQ(c.cmd, Cmd::kRtl);
  EXPECT_EQ(c.target, 11);
  EXPECT_EQ(c.seq, 2);  // the hub's own frame counter, after the beacon's
}

TEST_F(HubTest, CommandGoesToTheLearnedAddress) {
  auto& a = adapter(11);
  radio->hear(status(11, 1), kEui11);
  ASSERT_TRUE(a.send(cmd_body(11, Cmd::kLand), {}));

  sched.advance(1750ms);

  EXPECT_EQ(radio->sent.at(1).dest, kEui11);
}

TEST_F(HubTest, CommandBeforeTheAddressIsKnownIsBroadcast) {
  auto& a = adapter(11);
  ASSERT_TRUE(a.send(cmd_body(11, Cmd::kLand), {}));

  sched.advance(1750ms);

  EXPECT_FALSE(radio->sent.at(1).dest);
  EXPECT_EQ(std::get<Command>(radio->frame(1)).target, 11);
}

TEST_F(HubTest, RetryReplacesTheQueuedCommand) {
  auto& a = adapter(11);
  ASSERT_TRUE(a.send(cmd_body(11, Cmd::kRtl), {}));
  ASSERT_TRUE(a.send(cmd_body(11, Cmd::kRtl), {}));

  sched.advance(1750ms * 2);

  EXPECT_EQ(radio->sent.size(), 3U);  // two beacons, one command
}

TEST_F(HubTest, SameCommandForEveryVehicleGoesOutOnceToAll) {
  auto& a = adapter(11);
  auto& b = adapter(12);
  ASSERT_TRUE(a.send(cmd_body(11, Cmd::kRtl), {}));
  ASSERT_TRUE(b.send(cmd_body(12, Cmd::kRtl), {}));

  sched.advance(1750ms);

  ASSERT_EQ(radio->sent.size(), 2U);
  EXPECT_EQ(std::get<Command>(radio->frame(1)).target, 0);
}

TEST_F(HubTest, WindowCarriesAtMostTwoCommands) {
  auto& a = adapter(11);
  auto& b = adapter(12);
  auto& c = adapter(13);
  ASSERT_TRUE(a.send(cmd_body(11, Cmd::kRtl), {}));
  ASSERT_TRUE(b.send(cmd_body(12, Cmd::kLand), {}));
  ASSERT_TRUE(c.send(cmd_body(13, Cmd::kLand), {}));

  sched.advance(1750ms);

  EXPECT_EQ(radio->sent.size(), 3U);  // beacon + 2 (window 750 ms / slot 250 ms - 1)
}

TEST_F(HubTest, DroneFrameCannotBeQueued) {
  auto& a = adapter(11);

  EXPECT_FALSE(a.send(*encode(status(11, 1)), {}));
}

TEST_F(HubTest, SafetyCommandGoesBeforeQueuedMissionFrames) {
  auto& a = adapter(11);
  auto& b = adapter(12);
  ASSERT_TRUE(a.send(*encode(Goto{0, 11, 1, 10, 10, 20}), {}));
  ASSERT_TRUE(b.send(*encode(TargetAck{0, 12, 5, 1, 1, 0}), {}));
  ASSERT_TRUE(b.send(cmd_body(12, Cmd::kLand), {}));

  sched.advance(1750ms);

  ASSERT_EQ(radio->sent.size(), 3U);
  EXPECT_TRUE(std::holds_alternative<Command>(radio->frame(1)));
  EXPECT_TRUE(std::holds_alternative<Goto>(radio->frame(2)));
}

TEST_F(HubTest, GotoIsSentAgainUntilAcknowledged) {
  auto& a = adapter(11);
  ASSERT_TRUE(a.send(*encode(Goto{0, 11, 7, 10, 10, 20}), {}));

  sched.advance(1750ms * 4);

  EXPECT_EQ(radio->sent.size(), 7U);  // four beacons, the goto three times
}

TEST_F(HubTest, AcknowledgedGotoIsNotSentAgain) {
  auto& a = adapter(11);
  ASSERT_TRUE(a.send(*encode(Goto{0, 11, 7, 10, 10, 20}), {}));
  sched.advance(1750ms);

  radio->hear(Ack{{11, 1, 0, 4}, Cmd::kGoto, CmdResult::kOk, 7}, kEui11);
  sched.advance(1750ms * 2);

  EXPECT_EQ(radio->sent.size(), 4U);  // three beacons, the goto once
}

TEST_F(HubTest, NewerTaskReplacesTheQueuedOne) {
  auto& a = adapter(12);
  ASSERT_TRUE(a.send(*encode(Task{0, 12, false, 1, 1, 0, 0, 8, 0}), {}));
  ASSERT_TRUE(a.send(*encode(Task{0, 12, true, 1, 1, 0, 0, 8, 0}), {}));

  sched.advance(1750ms);

  ASSERT_EQ(radio->sent.size(), 2U);
  EXPECT_TRUE(std::get<Task>(radio->frame(1)).abort);
}

TEST_F(HubTest, StoppedAdapterNoLongerReceives) {
  auto& a = adapter(11);
  a.stop();

  radio->hear(status(11, 1), kEui11);

  EXPECT_TRUE(rx[11].empty());
}

TEST_F(HubTest, AdapterReportsAFaultWhenTheRadioIsDown) {
  auto& a = adapter(11);
  radio->ok = false;

  EXPECT_EQ(a.status().health, comms::AdapterHealth::kFault);
  EXPECT_EQ(a.capabilities().transport, comms::Transport::kLora);
}

}  // namespace
}  // namespace rs::lora
