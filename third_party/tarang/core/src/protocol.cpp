#include "tarang/protocol.hpp"

#include "tarang/bytes.hpp"

namespace tarang {

bool is_known_packet_type(std::uint8_t type) noexcept {
  switch (static_cast<PacketType>(type)) {
    case PacketType::AtCommand:
    case PacketType::SlaveTx:
    case PacketType::RootTx:
    case PacketType::HhuWakeOnRadio:
    case PacketType::HhuData:
    case PacketType::UnicastRx:
    case PacketType::SentStatus:
    case PacketType::AtResponse:
    case PacketType::MulticastRx:
    case PacketType::SleepResponse:
    case PacketType::InvalidResponse:
      return true;
  }
  return false;
}

std::string to_string(PacketType type) {
  switch (type) {
    case PacketType::AtCommand: return "AT_COMMAND";
    case PacketType::SlaveTx: return "SLAVE_TX";
    case PacketType::RootTx: return "ROOT_TX";
    case PacketType::HhuWakeOnRadio: return "HHU_WOR";
    case PacketType::HhuData: return "HHU_DATA";
    case PacketType::UnicastRx: return "UNICAST_RX";
    case PacketType::SentStatus: return "SENT_STATUS";
    case PacketType::AtResponse: return "AT_RESPONSE";
    case PacketType::MulticastRx: return "MULTICAST_RX";
    case PacketType::SleepResponse: return "SLEEP_RESPONSE";
    case PacketType::InvalidResponse: return "INVALID_RESPONSE";
  }
  return "TYPE_0x" + to_hex(static_cast<std::uint8_t>(type));
}

std::string to_string(AtStatus status) {
  switch (status) {
    case AtStatus::Success: return "success";
    case AtStatus::InvalidValue: return "invalid value (0x01)";
    case AtStatus::InvalidCommand: return "invalid command ID (0x02)";
  }
  return "unknown status 0x" + to_hex(static_cast<std::uint8_t>(status));
}

std::string command_label(CommandId id) { return to_hex(msb(id)) + " " + to_hex(lsb(id)); }

std::string to_string(Role role) { return role == Role::Root ? "ROOT" : "SLAVE"; }

}  // namespace tarang
