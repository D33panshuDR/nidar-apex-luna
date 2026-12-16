// Radios against the real thing they wrap: localhost UDP for the simulation, and tarang_core's module simulator
// for TarangRadio (its worker thread is real, so these tests wait with a bounded deadline).

#include <thread>

#include <asio.hpp>
#include <gtest/gtest.h>
#include <tarang/sim_transport.hpp>

#include "rs/lora/tarang_radio.hpp"

namespace rs::lora {
namespace {

using namespace std::chrono_literals;

constexpr uint16_t kBase = 47800;

TEST(UdpSimRadio, DroneDatagramArrivesWithItsAddress) {
  asio::io_context io;
  auto radio = make_udp_sim_radio(io, kBase, [] { return std::vector<uint8_t>{}; }, std::make_shared<NullLogger>());
  std::vector<LoraRx> got;
  ASSERT_TRUE(radio->start([&](LoraRx rx) { got.push_back(std::move(rx)); }));
  asio::ip::udp::socket drone(io, {asio::ip::make_address_v4("127.0.0.1"), kBase + 11});
  const Eui src = sim_eui(11);
  std::vector<uint8_t> dgram(src.begin(), src.end());
  dgram.push_back(0x15);

  drone.send_to(asio::buffer(dgram), {asio::ip::make_address_v4("127.0.0.1"), kBase});
  io.run_for(200ms);

  ASSERT_EQ(got.size(), 1U);
  EXPECT_EQ(got[0].data, std::vector<uint8_t>{0x15});
  EXPECT_EQ(got[0].source, sim_eui(11));
}

TEST(UdpSimRadio, BroadcastReachesEveryPeerPort) {
  asio::io_context io;
  auto radio = make_udp_sim_radio(io, kBase, [] { return std::vector<uint8_t>{11, 12}; }, std::make_shared<NullLogger>());
  ASSERT_TRUE(radio->start([](LoraRx) {}));
  asio::ip::udp::socket d11(io, {asio::ip::make_address_v4("127.0.0.1"), kBase + 11});
  asio::ip::udp::socket d12(io, {asio::ip::make_address_v4("127.0.0.1"), kBase + 12});

  radio->send({0x80, 0, 1}, std::nullopt);
  std::array<uint8_t, 64> buf{};
  const size_t n11 = d11.receive(asio::buffer(buf));
  const size_t n12 = d12.receive(asio::buffer(buf));

  EXPECT_EQ(n11, 11U);  // 8-byte sender EUI + 3-byte frame
  EXPECT_EQ(n12, 11U);
  EXPECT_EQ(radio->status().tx_frames, 2U);
}

TEST(UdpSimRadio, PortInUseFailsToStart) {
  asio::io_context io;
  asio::ip::udp::socket squatter(io, {asio::ip::make_address_v4("127.0.0.1"), kBase});
  auto radio = make_udp_sim_radio(io, kBase, [] { return std::vector<uint8_t>{}; }, std::make_shared<NullLogger>());

  EXPECT_FALSE(radio->start([](LoraRx) {}));
}

class TarangRadioTest : public ::testing::Test {
 protected:
  std::unique_ptr<ILoraRadio> make(std::map<std::string, std::string> settings = {}) {
    TransportFactory t = [this] {
      auto s = std::make_unique<tarang::SimulatedTransport>();
      sim = s.get();
      return s;
    };
    return make_tarang_radio(sched, t, "sim", std::move(settings), log);
  }
  // Runs posted callbacks until `pred` holds or 3 s pass.
  bool wait(const std::function<bool()>& pred) {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < end) {
      sched.advance(10ms);
      if (pred()) return true;
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  ManualScheduler sched;
  tarang::SimulatedTransport* sim{nullptr};
  std::shared_ptr<CapturingLogger> log = std::make_shared<CapturingLogger>();
};

TEST_F(TarangRadioTest, StartMakesTheModuleARootWithoutConfirmAndAppliesSettings) {
  auto radio = make({{"channel", "866.1"}});

  ASSERT_TRUE(radio->start([](LoraRx) {}));

  EXPECT_EQ(sim->flashed_value(tarang::CommandId::Role), static_cast<uint32_t>(tarang::Role::Root));
  EXPECT_EQ(sim->flashed_value(tarang::CommandId::ConfirmMessage), 0U);
  EXPECT_TRUE(radio->status().ok);
  radio->stop();
}

TEST_F(TarangRadioTest, StopClosesThePortWithoutReportingAFault) {
  auto radio = make();
  ASSERT_TRUE(radio->start([](LoraRx) {}));

  radio->stop();

  EXPECT_EQ(log->count(Level::kError), 0U);
}

TEST_F(TarangRadioTest, UnknownSettingFailsToStart) {
  auto radio = make({{"no_such_setting", "1"}});

  EXPECT_FALSE(radio->start([](LoraRx) {}));
}

TEST_F(TarangRadioTest, SentFrameIsEchoedBackOnTheExecutorWithItsSender) {
  auto radio = make();
  std::vector<LoraRx> got;
  ASSERT_TRUE(radio->start([&](LoraRx rx) { got.push_back(std::move(rx)); }));

  radio->send({0x90, 11, 1, 1, 7}, Eui{0x3C, 0xC1, 0xF6, 0x05, 0, 0, 0, 0x02});

  ASSERT_TRUE(wait([&] { return !got.empty(); }));
  EXPECT_EQ(got[0].data, (std::vector<uint8_t>{0x90, 11, 1, 1, 7}));
  EXPECT_EQ(got[0].source, (Eui{0x3C, 0xC1, 0xF6, 0x05, 0, 0, 0, 0x02}));
  EXPECT_FLOAT_EQ(got[0].rssi_dbm.value_or(0), -57.0F);  // read after the frame, like on hardware
  EXPECT_TRUE(wait([&] { return radio->status().tx_frames == 1; }));
  radio->stop();
}

}  // namespace
}  // namespace rs::lora
