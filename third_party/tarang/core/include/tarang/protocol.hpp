/// @file protocol.hpp
/// @brief Wire-level constants of the TarangConnect-LN UART API (API doc v1.0, §4.5–4.22).
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace tarang {

/// Start byte of host->module frames and of module AT/status responses.
inline constexpr std::uint8_t kStartByte = 0x2B;
/// Start byte the module uses for over-the-air data pushed to the host.
inline constexpr std::uint8_t kRxStartByte = 0x2D;
/// Largest value the one-byte length field can hold (length excludes the start byte).
inline constexpr std::size_t kMaxLengthField = 0xFF;
/// Bytes of the frame body preceding the payload: length byte + packet type.
inline constexpr std::size_t kFrameHeaderInLength = 2;

/// ASCII banner the module pushes ~1 s after boot, inside a `2B .. 05` frame
/// (observed on TarangConnect_LoRaNET_v0_0_9: `2B 10 05 "TarangNetStart"`).
inline constexpr char kBootBanner[] = "TarangNetStart";

/// Packet/frame type byte (third byte of every frame).
enum class PacketType : std::uint8_t {
  AtCommand = 0x02,        ///< Host -> module: read/write a parameter.
  SlaveTx = 0x04,          ///< Host -> module: slave data to its pre-configured peer.
  RootTx = 0x05,           ///< Host -> module: root data with an explicit destination EUI.
  HhuWakeOnRadio = 0x06,   ///< Host -> module: HHU wake-on-radio (not used by LoRaNET).
  HhuData = 0x07,          ///< Host -> module: HHU data (not used by LoRaNET).
  UnicastRx = 0x80,        ///< Module -> host: unicast data received over the air.
  SentStatus = 0x81,       ///< Module -> host: transmission result (ACK/NACK).
  AtResponse = 0x82,       ///< Module -> host: AT command response.
  MulticastRx = 0x83,      ///< Module -> host: multicast data received over the air.
  SleepResponse = 0x84,    ///< Module -> host: sleep response.
  InvalidResponse = 0x88,  ///< Module -> host: the previous packet was invalid.
};

/// True for every packet type defined by the API document.
bool is_known_packet_type(std::uint8_t type) noexcept;

/// Human readable packet-type name, e.g. "AT_RESPONSE".
std::string to_string(PacketType type);

/// Read/Write selector byte inside AT command frames.
///
/// Note: the system-control commands (Restore Defaults, Restart, Flash Write)
/// are issued with the *Read* selector (0x00), exactly as in the vendor
/// examples (`2B 05 02 00 00 02` = Save). Sending 0x01 makes the module reply
/// with status 0x01 (Invalid value).
enum class AtAccess : std::uint8_t { Read = 0x00, Write = 0x01 };

/// Execution status returned in AT responses.
enum class AtStatus : std::uint8_t {
  Success = 0x00,
  InvalidValue = 0x01,
  InvalidCommand = 0x02,
};

std::string to_string(AtStatus status);

/// Status byte carried in a 0x81 Sent Status frame.
enum class SendStatus : std::uint8_t {
  Ack = 0x00,          ///< Documented success code.
  Nack = 0x01,         ///< Documented failure code.
  ObservedOk = 0x07,   ///< Success code actually sent by firmware v0_0_9.
};

/// Two-byte AT command identifiers (API doc §4.8).
enum class CommandId : std::uint16_t {
  RestoreDefaults = 0x0000,
  Restart = 0x0001,
  FlashWrite = 0x0002,
  BaudRate = 0x0003,
  DeviceEui = 0x0004,
  HardwareVersion = 0x000A,
  FirmwareVersion = 0x000B,
  ConfirmMessage = 0x000D,
  DataRate = 0x0013,
  MaxPower = 0x0020,
  RssiSnr = 0x0030,
  Channel = 0x0034,
  Role = 0x0061,
  PanId = 0x0062,
};

inline std::uint8_t msb(CommandId id) { return static_cast<std::uint8_t>(static_cast<std::uint16_t>(id) >> 8); }
inline std::uint8_t lsb(CommandId id) { return static_cast<std::uint8_t>(static_cast<std::uint16_t>(id) & 0xFF); }

/// "00 13" style label for logs and error messages.
std::string command_label(CommandId id);

/// Network role (Connection Type, command 00 61).
enum class Role : std::uint8_t { Slave = 0x00, Root = 0x01 };

std::string to_string(Role role);

}  // namespace tarang
