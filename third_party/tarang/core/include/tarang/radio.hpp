/// @file radio.hpp
/// @brief Radio helpers: RSSI/SNR report parsing and LoRa time-on-air estimation.
#pragma once

#include "tarang/parameters.hpp"

#include <chrono>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace tarang {

/// Signal quality of the last received packet (command 00 30).
struct LinkQuality {
  std::optional<int> rssi_dbm;
  std::optional<double> snr_db;
  std::string raw;  ///< Exact ASCII text returned by the module.

  /// False until a packet has been received: the module reports "0,0" then.
  bool valid() const noexcept { return rssi_dbm.has_value() && !(*rssi_dbm == 0 && snr_db.value_or(0) == 0); }
};

/// Parses the module's ASCII RSSI/SNR report.
///
/// The API document only states that the values are ASCII (e.g. "-45 dBm");
/// firmware v0_0_9 answers "<rssi>,<snr>" (e.g. "-45,9"; "0,0" before the
/// first packet).
/// The parser therefore accepts labelled forms ("RSSI: -45 dBm, SNR: 12 dB")
/// as well as bare number sequences ("-45,12"): the first number is RSSI and
/// the second SNR. Missing values are left empty instead of guessed.
LinkQuality parse_link_quality(std::string_view text);

/// Qualitative rating for display: 0 = poor .. 3 = excellent.
int rssi_grade(int rssi_dbm) noexcept;

/// Over-the-air overhead the firmware adds around the user payload (addresses,
/// PAN ID, control). Not documented; used only for time-on-air estimates.
inline constexpr std::size_t kAssumedAirOverheadBytes = 20;

/// Semtech LoRa time-on-air for a PHY payload (explicit header, CRC on,
/// coding rate 4/5, 8-symbol preamble, low-data-rate optimisation when the
/// symbol time exceeds 16 ms).
std::chrono::microseconds lora_time_on_air(const DataRate& rate, std::size_t phy_payload_bytes);

/// Estimated time-on-air of an application payload including firmware overhead.
inline std::chrono::microseconds estimate_time_on_air(const DataRate& rate, std::size_t app_payload_bytes) {
  return lora_time_on_air(rate, app_payload_bytes + kAssumedAirOverheadBytes);
}

}  // namespace tarang
