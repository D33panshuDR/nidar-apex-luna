#include "tarang/parameters.hpp"

#include "tarang/errors.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace tarang {
namespace {

constexpr int kBaudRates[] = {1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200};
constexpr std::uint16_t kBandwidths[] = {125, 250, 500};
// Channel table exactly as documented (§4.19): note the jump 866.9 -> 867.3 MHz.
constexpr double kChannelsMhz[] = {865.1, 865.3, 865.5, 865.7, 865.9, 866.1, 866.3,
                                   866.5, 866.7, 866.9, 867.3, 867.5, 867.7, 867.9};
constexpr std::size_t kDataRateCount = 18;

std::string fmt(const char* format, double value) {
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), format, value);
  return buffer;
}

/// Lower-cases and strips separators so "SF9 / BW125" == "sf9bw125".
std::string normalize(std::string_view text) {
  std::string out;
  for (const char c : text) {
    if (std::isalnum(static_cast<unsigned char>(c)) || c == '.') {
      out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
  }
  return out;
}

std::optional<std::uint32_t> parse_unsigned(std::string_view text, int base) {
  std::string s(text);
  s.erase(std::remove_if(s.begin(), s.end(), [](unsigned char c) { return std::isspace(c); }), s.end());
  if (s.empty()) return std::nullopt;
  if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
    s = s.substr(2);
    base = 16;
  }
  if (s.empty()) return std::nullopt;
  std::size_t consumed = 0;
  unsigned long value = 0;
  try {
    value = std::stoul(s, &consumed, base);
  } catch (const std::exception&) {
    return std::nullopt;
  }
  if (consumed != s.size() || value > 0xFFFFFFFFUL) return std::nullopt;
  return static_cast<std::uint32_t>(value);
}

std::vector<Option> baud_options() {
  std::vector<Option> options;
  for (std::uint32_t i = 0; i < std::size(kBaudRates); ++i) {
    const int rate = kBaudRates[i];
    const double bytes_per_s = rate / 10.0;
    options.push_back({i, std::to_string(rate),
                       std::to_string(rate) + " bps 8N1 ≈ " + fmt("%.0f", bytes_per_s) +
                           " bytes/s; a 255-byte frame takes " + fmt("%.0f", 255.0 / bytes_per_s * 1000.0) +
                           " ms on the wire." + (rate == 9600 ? " Factory default." : "")});
  }
  return options;
}

std::vector<Option> data_rate_options() {
  std::vector<Option> options;
  for (std::uint32_t i = 0; i < kDataRateCount; ++i) {
    const auto rate = data_rate_for_index(static_cast<std::uint8_t>(i));
    const std::string label = "SF" + std::to_string(rate.spreading_factor) + " / BW" +
                              std::to_string(rate.bandwidth_khz);
    std::string detail = label + ": ≈ " + fmt("%.0f", rate.bit_rate_bps()) + " bps raw LoRa rate. ";
    if (rate.spreading_factor >= 11) {
      detail += "Maximum range and sensitivity, very long time-on-air; best for deep penetration and long links.";
    } else if (rate.spreading_factor >= 9) {
      detail += "Balanced range and throughput.";
    } else {
      detail += "Short range, highest throughput and lowest time-on-air (least energy per packet).";
    }
    if (rate.bandwidth_khz > 125) {
      detail += " Wider bandwidth trades ≈3 dB sensitivity per doubling for speed.";
    }
    if (i == 0) detail += " Factory default.";
    options.push_back({i, label, detail});
  }
  return options;
}

std::vector<Option> channel_options() {
  std::vector<Option> options;
  for (std::uint32_t i = 0; i < std::size(kChannelsMhz); ++i) {
    options.push_back({i, fmt("%.1f MHz", kChannelsMhz[i]),
                       "Channel " + std::to_string(i) + " centred at " + fmt("%.1f MHz", kChannelsMhz[i]) +
                           (i == 0 ? ". Factory default." : ".")});
  }
  return options;
}

std::vector<ParamSpec> build_registry() {
  std::vector<ParamSpec> r;

  auto action = [&r](CommandId id, std::string key, std::string name, std::string summary, std::string help) {
    ParamSpec s;
    s.id = id;
    s.key = std::move(key);
    s.name = std::move(name);
    s.kind = ValueKind::Action;
    s.writable = true;
    s.summary = std::move(summary);
    s.help = std::move(help);
    r.push_back(std::move(s));
  };

  action(CommandId::RestoreDefaults, "restore_defaults", "Restore defaults",
         "Reset every parameter to factory defaults.",
         "Takes up to 2 s. Must be followed by Flash Write and Restart to take effect.");
  action(CommandId::Restart, "restart", "Restart module", "Software reboot of the module.",
         "Allow about 2 s for the module to boot before issuing the next command.");
  action(CommandId::FlashWrite, "flash_write", "Flash write", "Save the current parameters to non-volatile memory.",
         "Mandatory after changing parameters, otherwise they are lost on reset/power cycle.");

  {
    ParamSpec s;
    s.id = CommandId::BaudRate;
    s.key = "baud";
    s.name = "UART baud rate";
    s.kind = ValueKind::Enum;
    s.readable = s.writable = true;
    s.width = 1;
    s.max_value = 7;
    s.default_value = 3;
    s.options = baud_options();
    s.needs_restart = true;
    s.summary = "Host serial speed (8N1).";
    s.help = "Speed of the UART between this computer and the module. After saving, the module restarts at "
             "the new rate and the host port is switched automatically. Default 9600. If contact is ever "
             "lost, reconnect with auto-baud enabled.";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::DeviceEui;
    s.key = "eui";
    s.name = "Device EUI";
    s.kind = ValueKind::Eui;
    s.readable = true;
    s.width = 8;
    s.summary = "Factory-programmed 64-bit address (read-only).";
    s.help = "Unique MAC address of this module. A ROOT node uses it as the destination when sending to it.";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::HardwareVersion;
    s.key = "hw_version";
    s.name = "Hardware version";
    s.kind = ValueKind::Ascii;
    s.readable = true;
    s.summary = "Module hardware revision (read-only).";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::FirmwareVersion;
    s.key = "fw_version";
    s.name = "Firmware version";
    s.kind = ValueKind::Ascii;
    s.readable = true;
    s.summary = "Firmware running on the module (read-only).";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::ConfirmMessage;
    s.key = "confirm";
    s.name = "Confirm message";
    s.kind = ValueKind::Enum;
    s.readable = s.writable = true;
    s.width = 1;
    s.max_value = 1;
    s.options = {{0, "Disabled", "The 0x81 status only reports that the packet left the radio. Factory default."},
                 {1, "Enabled", "The receiver acknowledges over the air; 0x81 00 = ACK, 0x81 01 = NACK. "
                                "Costs an extra RF exchange per packet. Broadcasts are never acknowledged."}};
    s.summary = "Request over-the-air acknowledgements.";
    s.help = "When enabled the remote node confirms reception and the module reports ACK (2B 03 81 00) or "
             "NACK (2B 03 81 01). Use it to measure real delivery ratio during range tests.";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::DataRate;
    s.key = "data_rate";
    s.name = "Data rate (SF/BW)";
    s.kind = ValueKind::Enum;
    s.readable = s.writable = true;
    s.width = 1;
    s.max_value = kDataRateCount - 1;
    s.options = data_rate_options();
    s.needs_restart = true;
    s.summary = "LoRa spreading factor and bandwidth.";
    s.help = "Higher SF and narrower bandwidth increase range and sensitivity (≈2.5 dB per SF step) but "
             "lower the bit rate and lengthen time-on-air (more energy, more collisions). Every node in a "
             "network must use the same data rate.";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::MaxPower;
    s.key = "power";
    s.name = "Max TX power";
    s.unit = "dBm";
    s.kind = ValueKind::Integer;
    s.readable = s.writable = true;
    s.width = 1;
    s.max_value = 0x16;  // v0_0_9 accepts 0x00..0x16 and rejects 0x17+ (verified on hardware)
    s.default_value = 0x16;
    s.needs_restart = true;
    s.summary = "Maximum RF output power index.";
    s.help = "Maximum transmit power in dBm (0..22; factory default 22 = 0x16, ~130 mA TX current). "
             "Each 6 dB roughly doubles line-of-sight range. Lower it for bench tests, battery life or "
             "regulatory limits.";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::RssiSnr;
    s.key = "rssi_snr";
    s.name = "RSSI / SNR";
    s.kind = ValueKind::LinkQuality;
    s.readable = true;
    s.summary = "Signal quality of the last received packet (read-only).";
    s.help = "RSSI: stronger than -80 dBm is good, below -110 dBm is near the limit. SNR: positive is "
             "comfortable; LoRa still decodes down to about -7 dB (SF7) .. -20 dB (SF12).";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::Channel;
    s.key = "channel";
    s.name = "Channel / frequency";
    s.kind = ValueKind::Enum;
    s.readable = s.writable = true;
    s.width = 1;
    s.max_value = static_cast<std::uint32_t>(std::size(kChannelsMhz) - 1);
    s.options = channel_options();
    s.summary = "RF centre frequency (865–867 MHz band).";
    s.help = "Transmitter and receiver must use the same channel. Put co-located networks on different "
             "channels to avoid interfering with each other.";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::Role;
    s.key = "role";
    s.name = "Role (connection type)";
    s.kind = ValueKind::Enum;
    s.readable = s.writable = true;
    s.width = 1;
    s.max_value = 1;
    s.options = {{0, "SLAVE", "Sends with packet type 0x04 to its pre-configured peer only. Factory default."},
                 {1, "ROOT", "Master: sends with packet type 0x05 to any node by putting the 8-byte "
                             "destination EUI in front of every payload."}};
    s.needs_restart = true;
    s.summary = "Master (ROOT) or SLAVE.";
    s.help = "A ROOT node addresses every packet explicitly and can talk to any node; a SLAVE can only "
             "send to its pre-configured peer. Received packets always carry the sender's EUI.";
    r.push_back(std::move(s));
  }
  {
    ParamSpec s;
    s.id = CommandId::PanId;
    s.key = "pan_id";
    s.name = "PAN ID";
    s.kind = ValueKind::Hex;
    s.readable = s.writable = true;
    s.width = 2;
    s.max_value = 0xFFFF;
    s.default_value = 0xFFFF;
    s.needs_restart = true;
    s.summary = "16-bit network isolation ID.";
    s.help = "A module ignores packets carrying a different PAN ID. Give every node of one network the "
             "same value (factory default FFFF) and different networks different values.";
    r.push_back(std::move(s));
  }
  return r;
}

}  // namespace

// --- ParamSpec ---------------------------------------------------------------

const Option* ParamSpec::option(std::uint32_t value) const noexcept {
  for (const auto& o : options) {
    if (o.value == value) return &o;
  }
  return nullptr;
}

std::string ParamSpec::format(std::uint32_t value) const {
  switch (kind) {
    case ValueKind::Enum: {
      if (const auto* o = option(value)) return o->label;
      return "unknown (0x" + to_hex(static_cast<std::uint8_t>(value)) + ")";
    }
    case ValueKind::Hex: {
      char buffer[16];
      std::snprintf(buffer, sizeof(buffer), "%0*X", static_cast<int>(width * 2), value);
      return buffer;
    }
    case ValueKind::Integer: {
      char buffer[32];
      std::snprintf(buffer, sizeof(buffer), "%u dBm (0x%02X)", value, value);
      return buffer;
    }
    default:
      return std::to_string(value);
  }
}

std::uint32_t ParamSpec::parse(std::string_view text) const {
  if (kind == ValueKind::Enum) {
    const auto wanted = normalize(text);
    for (const auto& o : options) {
      if (normalize(o.label) == wanted) return o.value;
    }
    // Also accept frequency without unit ("866.1") and plain indexes.
    for (const auto& o : options) {
      if (!wanted.empty() && normalize(o.label) == wanted + "mhz") return o.value;
    }
    static const std::pair<const char*, std::uint32_t> booleans[] = {
        {"on", 1}, {"off", 0}, {"true", 1}, {"false", 0}, {"yes", 1}, {"no", 0}, {"enable", 1}, {"disable", 0}};
    if (max_value == 1) {
      for (const auto& [word, value] : booleans) {
        if (wanted == word) return value;
      }
    }
  }
  const auto value = parse_unsigned(text, kind == ValueKind::Hex ? 16 : 10);
  if (!value) {
    std::string expected;
    if (kind == ValueKind::Enum) {
      for (const auto& o : options) expected += (expected.empty() ? "" : ", ") + o.label;
    } else {
      expected = kind == ValueKind::Hex ? "hex digits" : "a decimal or 0x-hex number";
    }
    throw std::invalid_argument(name + ": cannot parse '" + std::string(text) + "'; expected " + expected);
  }
  validate(*value);
  return *value;
}

void ParamSpec::validate(std::uint32_t value) const {
  if (!writable || kind == ValueKind::Action) {
    throw std::invalid_argument(name + " is not a writable value");
  }
  if (value < min_value || value > max_value) {
    throw std::invalid_argument(name + ": value " + std::to_string(value) + " is outside " +
                                std::to_string(min_value) + ".." + std::to_string(max_value));
  }
  if (kind == ValueKind::Enum && option(value) == nullptr) {
    throw std::invalid_argument(name + ": value " + std::to_string(value) + " is not a documented option");
  }
}

Bytes ParamSpec::encode(std::uint32_t value) const {
  validate(value);
  Bytes out(width);
  for (std::size_t i = 0; i < width; ++i) {
    out[width - 1 - i] = static_cast<std::uint8_t>(value >> (8 * i));
  }
  return out;
}

std::uint32_t ParamSpec::decode(const Bytes& bytes) const {
  if (width == 0 || bytes.size() != width) {
    throw ProtocolError(name + ": expected " + std::to_string(width) + " value byte(s), got " +
                        std::to_string(bytes.size()) + " [" + to_hex(bytes) + "]");
  }
  std::uint32_t value = 0;
  for (const auto b : bytes) value = value << 8 | b;
  return value;
}

// --- Registry ----------------------------------------------------------------

const std::vector<ParamSpec>& all_params() {
  static const std::vector<ParamSpec> registry = build_registry();
  return registry;
}

std::vector<const ParamSpec*> config_params() {
  // Radio settings first (most commonly changed), host UART last.
  static const CommandId order[] = {CommandId::Role,          CommandId::DataRate, CommandId::Channel,
                                    CommandId::MaxPower,      CommandId::PanId,    CommandId::ConfirmMessage,
                                    CommandId::BaudRate};
  std::vector<const ParamSpec*> out;
  for (const auto id : order) out.push_back(&spec_for(id));
  return out;
}

const ParamSpec& spec_for(CommandId id) {
  for (const auto& s : all_params()) {
    if (s.id == id) return s;
  }
  throw std::out_of_range("unknown command " + command_label(id));
}

const ParamSpec* find_param(std::string_view key) {
  const auto wanted = normalize(key);
  static const std::pair<const char*, const char*> aliases[] = {
      {"sf", "data_rate"},       {"datarate", "data_rate"}, {"dr", "data_rate"},
      {"frequency", "channel"},  {"freq", "channel"},       {"pan", "pan_id"},
      {"panid", "pan_id"},       {"txpower", "power"},      {"maxpower", "power"},
      {"baudrate", "baud"},      {"mode", "role"},          {"connectiontype", "role"},
      {"confirmmessage", "confirm"}, {"ack", "confirm"},    {"rssi", "rssi_snr"},
      {"snr", "rssi_snr"},       {"firmware", "fw_version"}, {"hardware", "hw_version"},
      {"save", "flash_write"},   {"defaults", "restore_defaults"}, {"reset", "restart"},
  };
  std::string resolved = wanted;
  for (const auto& [alias, target] : aliases) {
    if (wanted == alias) resolved = normalize(target);
  }
  for (const auto& s : all_params()) {
    if (normalize(s.key) == resolved) return &s;
  }
  return nullptr;
}

// --- Tables ------------------------------------------------------------------

double DataRate::bit_rate_bps() const {
  return spreading_factor * (bandwidth_khz * 1000.0 / std::pow(2.0, spreading_factor)) * 4.0 / 5.0;
}

DataRate data_rate_for_index(std::uint8_t index) {
  if (index >= kDataRateCount) {
    throw std::out_of_range("data rate index 0x" + to_hex(index) + " is not documented");
  }
  DataRate rate;
  rate.spreading_factor = static_cast<std::uint8_t>(12 - index / 3);
  rate.bandwidth_khz = kBandwidths[index % 3];
  return rate;
}

double channel_frequency_mhz(std::uint8_t index) {
  if (index >= std::size(kChannelsMhz)) {
    throw std::out_of_range("channel index 0x" + to_hex(index) + " is not documented");
  }
  return kChannelsMhz[index];
}

int baud_rate_for_index(std::uint8_t index) {
  if (index >= std::size(kBaudRates)) {
    throw std::out_of_range("baud index 0x" + to_hex(index) + " is not documented");
  }
  return kBaudRates[index];
}

std::optional<std::uint8_t> baud_index_for_rate(int baud_rate) {
  for (std::size_t i = 0; i < std::size(kBaudRates); ++i) {
    if (kBaudRates[i] == baud_rate) return static_cast<std::uint8_t>(i);
  }
  return std::nullopt;
}

const std::vector<int>& supported_baud_rates() {
  static const std::vector<int> rates(std::begin(kBaudRates), std::end(kBaudRates));
  return rates;
}

// --- ModuleConfig --------------------------------------------------------------

ModuleConfig ModuleConfig::factory_defaults() {
  ModuleConfig config;
  for (const auto* spec : config_params()) config.values_[spec->id] = spec->default_value;
  return config;
}

std::optional<std::uint32_t> ModuleConfig::find(CommandId id) const {
  const auto it = values_.find(id);
  if (it == values_.end()) return std::nullopt;
  return it->second;
}

std::uint32_t ModuleConfig::get(CommandId id) const {
  const auto it = values_.find(id);
  if (it == values_.end()) {
    throw std::out_of_range(spec_for(id).name + " has not been read from the module");
  }
  return it->second;
}

void ModuleConfig::set(CommandId id, std::uint32_t value) {
  spec_for(id).validate(value);
  values_[id] = value;
}

void ModuleConfig::assign_unchecked(CommandId id, std::uint32_t value) { values_[id] = value; }

std::vector<CommandId> ModuleConfig::diff(const ModuleConfig& base) const {
  std::vector<CommandId> changed;
  for (const auto* spec : config_params()) {
    const auto mine = find(spec->id);
    if (mine && base.find(spec->id) != mine) changed.push_back(spec->id);
  }
  return changed;
}

}  // namespace tarang
