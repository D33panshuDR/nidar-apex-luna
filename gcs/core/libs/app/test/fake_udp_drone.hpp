// A fake drone on real loopback UDP: sends MAVLink to a running GcsApp and reads what it sends back.
#pragma once

#include <asio.hpp>
#include <array>
#include <span>
#include <vector>

#include "rs/comms/codecs.hpp"

namespace rs::app {

class FakeUdpDrone {
 public:
  FakeUdpDrone(uint8_t sysid, uint16_t gcs_port) : sysid_(sysid), sock_(io_, asio::ip::udp::endpoint(asio::ip::udp::v4(), 0)),
                                                   gcs_(asio::ip::make_address("127.0.0.1"), gcs_port) {
    sock_.non_blocking(true);
  }
  void heartbeat(uint32_t mode = 0, bool armed = false) {
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(sysid_, 1, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA,
                               static_cast<uint8_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0)),
                               mode, MAV_STATE_STANDBY);
    send(m);
  }
  void send(const mavlink_message_t& m) {
    auto b = *codec_.encode(m);
    sock_.send_to(asio::buffer(b), gcs_);
  }
  std::vector<mavlink_message_t> receive() {
    std::vector<mavlink_message_t> out;
    std::array<uint8_t, 2048> buf{};
    asio::ip::udp::endpoint from;
    std::error_code ec;
    for (;;) {
      const size_t n = sock_.receive_from(asio::buffer(buf), from, 0, ec);
      if (ec) break;
      rx_.decode(std::span<const uint8_t>(buf.data(), n), [&](const mavlink_message_t& m) { out.push_back(m); });
    }
    return out;
  }

 private:
  uint8_t sysid_;
  asio::io_context io_;
  asio::ip::udp::socket sock_;
  asio::ip::udp::endpoint gcs_;
  comms::RawMavlinkCodec codec_, rx_;
};

}  // namespace rs::app
