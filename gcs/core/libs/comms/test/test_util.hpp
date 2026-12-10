#pragma once
#include <vector>

#include "rs/comms/codecs.hpp"
#include "rs/mavlink/util.hpp"

namespace rs::comms::test {

// A vehicle-side "codec" producing frames with a running sequence number.
class FakeVehicle {
 public:
  explicit FakeVehicle(uint8_t sysid, uint8_t compid = 1) : sysid_(sysid), compid_(compid) {}
  std::vector<uint8_t> heartbeat(uint32_t custom_mode = 0, bool armed = false) {
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(sysid_, compid_, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA,
                               static_cast<uint8_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0)),
                               custom_mode, MAV_STATE_STANDBY);
    return frame(m);
  }
  std::vector<uint8_t> frame(const mavlink_message_t& m) { return *codec_.encode(m); }
  uint8_t sysid() const { return sysid_; }

 private:
  uint8_t sysid_;
  uint8_t compid_;
  RawMavlinkCodec codec_;
};

inline std::vector<mavlink_message_t> parse(const std::vector<std::vector<uint8_t>>& frames) {
  RawMavlinkCodec c;
  std::vector<mavlink_message_t> out;
  for (const auto& f : frames) c.decode(f, [&](const mavlink_message_t& m) { out.push_back(m); });
  return out;
}

}  // namespace rs::comms::test
