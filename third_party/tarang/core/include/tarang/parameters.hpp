/// @file parameters.hpp
/// @brief Declarative registry of every module parameter (API doc §4.8–4.22).
///
/// Each ParamSpec describes how a parameter is encoded on the wire, how it is
/// presented to humans, its valid values and guidance text. Front-ends (TUI,
/// CLI, ROS node, ...) iterate this registry instead of hard-coding
/// parameters, so supporting a new firmware parameter means adding one entry.
#pragma once

#include "tarang/bytes.hpp"
#include "tarang/protocol.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace tarang {

/// How a parameter's value is interpreted.
enum class ValueKind {
  Enum,         ///< Index into a documented table (baud, data rate, channel, role, confirm).
  Integer,      ///< Unsigned integer shown in decimal and hex (power index).
  Hex,          ///< Unsigned integer shown in hex (PAN ID).
  Ascii,        ///< Read-only ASCII text (versions).
  Eui,          ///< Read-only 8-byte address.
  LinkQuality,  ///< Read-only ASCII RSSI/SNR report.
  Action,       ///< Write-only command without a value (restart, flash write, ...).
};

/// One allowed value of an Enum parameter.
struct Option {
  std::uint32_t value = 0;
  std::string label;   ///< Short label, e.g. "SF9 / BW125".
  std::string detail;  ///< Extra explanation shown when the option is focused.
};

/// Static description of one module parameter.
struct ParamSpec {
  CommandId id{};
  std::string key;      ///< Stable machine name ("data_rate"), used by CLI/ROS.
  std::string name;     ///< Human name ("Data rate").
  std::string unit;     ///< Unit of Integer values ("dBm"), empty if none.
  ValueKind kind = ValueKind::Integer;
  bool readable = false;
  bool writable = false;
  std::size_t width = 0;  ///< Encoded size in bytes for integer values (big-endian).
  std::uint32_t min_value = 0;
  std::uint32_t max_value = 0;
  std::uint32_t default_value = 0;
  std::vector<Option> options;
  std::string summary;  ///< One-line description.
  std::string help;     ///< Guidance about the effect of changing the value.
  bool needs_restart = false;  ///< Takes effect only after Flash Write + Restart.

  /// Readable and writable value parameter (shown in configuration forms).
  bool is_config() const noexcept { return readable && writable && kind != ValueKind::Action; }

  /// The matching option, or nullptr for non-enum values / unknown indexes.
  const Option* option(std::uint32_t value) const noexcept;

  /// Human formatting, e.g. "SF9 / BW125", "FFFF", "22 (0x16)".
  std::string format(std::uint32_t value) const;

  /// Parses user text: an option label, decimal, or 0x-prefixed hex.
  /// Hex parameters also accept bare hex digits.
  /// @throws std::invalid_argument when the text is not a valid value.
  std::uint32_t parse(std::string_view text) const;

  /// @throws std::invalid_argument when value is outside the documented range.
  void validate(std::uint32_t value) const;

  /// Encodes an integer value as `width` big-endian bytes (validated).
  Bytes encode(std::uint32_t value) const;

  /// Decodes `width` big-endian bytes. @throws ProtocolError on a size mismatch.
  std::uint32_t decode(const Bytes& bytes) const;
};

/// Every documented parameter, in API-document order.
const std::vector<ParamSpec>& all_params();

/// Readable+writable configuration parameters in recommended display order.
std::vector<const ParamSpec*> config_params();

/// Looks up the spec of a command. @throws std::out_of_range if unknown.
const ParamSpec& spec_for(CommandId id);

/// Looks up a parameter by key or alias ("sf", "frequency"); nullptr if unknown.
const ParamSpec* find_param(std::string_view key);

// --- Decoded views of the documented tables -------------------------------

/// LoRa modulation selected by a Data Rate index (0x00..0x11).
struct DataRate {
  std::uint8_t spreading_factor = 12;
  std::uint16_t bandwidth_khz = 125;
  /// Raw LoRa bit rate with coding rate 4/5: SF * BW / 2^SF * 4/5.
  double bit_rate_bps() const;
};

/// @throws std::out_of_range for indexes above 0x11.
DataRate data_rate_for_index(std::uint8_t index);

/// Centre frequency of a channel index. @throws std::out_of_range above 0x0D.
double channel_frequency_mhz(std::uint8_t index);

/// UART rate for a baud index. @throws std::out_of_range above 0x07.
int baud_rate_for_index(std::uint8_t index);

/// Baud index for a UART rate, or std::nullopt if unsupported.
std::optional<std::uint8_t> baud_index_for_rate(int baud_rate);

/// All UART rates supported by the module, ascending.
const std::vector<int>& supported_baud_rates();

// --- Configuration snapshot ----------------------------------------------

/// A (possibly partial) set of configuration parameter values.
class ModuleConfig {
 public:
  /// Vendor factory defaults for every configuration parameter.
  static ModuleConfig factory_defaults();

  bool has(CommandId id) const { return values_.count(id) != 0; }
  std::optional<std::uint32_t> find(CommandId id) const;
  /// @throws std::out_of_range when the value is not present.
  std::uint32_t get(CommandId id) const;
  /// Validates the value against the parameter spec before storing it.
  /// @throws std::invalid_argument for read-only parameters or invalid values.
  void set(CommandId id, std::uint32_t value);
  /// Stores a value exactly as reported by the module (no range validation),
  /// so undocumented values remain visible instead of failing the read.
  void assign_unchecked(CommandId id, std::uint32_t value);
  void erase(CommandId id) { values_.erase(id); }

  /// Parameters present in *this whose value differs from (or is missing in) `base`,
  /// in config_params() order.
  std::vector<CommandId> diff(const ModuleConfig& base) const;

  const std::map<CommandId, std::uint32_t>& values() const noexcept { return values_; }
  bool empty() const noexcept { return values_.empty(); }

  // Typed convenience accessors (throw std::out_of_range when absent).
  Role role() const { return static_cast<Role>(get(CommandId::Role)); }
  int baud_rate() const { return baud_rate_for_index(static_cast<std::uint8_t>(get(CommandId::BaudRate))); }
  DataRate data_rate() const { return data_rate_for_index(static_cast<std::uint8_t>(get(CommandId::DataRate))); }
  bool confirm_messages() const { return get(CommandId::ConfirmMessage) != 0; }
  std::uint16_t pan_id() const { return static_cast<std::uint16_t>(get(CommandId::PanId)); }

  friend bool operator==(const ModuleConfig& a, const ModuleConfig& b) { return a.values_ == b.values_; }
  friend bool operator!=(const ModuleConfig& a, const ModuleConfig& b) { return !(a == b); }

 private:
  std::map<CommandId, std::uint32_t> values_;
};

/// Read-only identity of a module.
struct DeviceInfo {
  Eui eui;
  std::string hardware_version;
  std::string firmware_version;
};

}  // namespace tarang
