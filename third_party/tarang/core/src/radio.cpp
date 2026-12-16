#include "tarang/radio.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <vector>

namespace tarang {
namespace {

struct Number {
  double value;
  std::size_t position;
};

std::vector<Number> extract_numbers(std::string_view text) {
  std::vector<Number> numbers;
  std::size_t i = 0;
  while (i < text.size()) {
    const bool sign = (text[i] == '-' || text[i] == '+') && i + 1 < text.size() &&
                      std::isdigit(static_cast<unsigned char>(text[i + 1]));
    if (sign || std::isdigit(static_cast<unsigned char>(text[i]))) {
      const std::string token(text.substr(i, 32));
      char* end = nullptr;
      const double value = std::strtod(token.c_str(), &end);
      const auto consumed = static_cast<std::size_t>(end - token.c_str());
      numbers.push_back({value, i});
      i += std::max<std::size_t>(consumed, 1);
    } else {
      ++i;
    }
  }
  return numbers;
}

std::string lower(std::string_view text) {
  std::string out(text);
  std::transform(out.begin(), out.end(), out.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return out;
}

/// First number located after `label`, if the label is present.
std::optional<double> labelled(const std::string& text, const std::vector<Number>& numbers,
                               const char* label) {
  const auto at = text.find(label);
  if (at == std::string::npos) return std::nullopt;
  for (const auto& n : numbers) {
    if (n.position > at) return n.value;
  }
  return std::nullopt;
}

}  // namespace

LinkQuality parse_link_quality(std::string_view text) {
  LinkQuality q;
  q.raw = std::string(text);
  const auto numbers = extract_numbers(text);
  const auto lowered = lower(text);

  auto rssi = labelled(lowered, numbers, "rssi");
  auto snr = labelled(lowered, numbers, "snr");
  if (!rssi && !snr) {
    if (!numbers.empty()) rssi = numbers[0].value;
    if (numbers.size() > 1) snr = numbers[1].value;
  } else if (rssi && !snr) {
    // "RSSI -45 ... 12" without an SNR label: take the next number.
    for (std::size_t i = 0; i + 1 < numbers.size(); ++i) {
      if (numbers[i].value == *rssi) {
        snr = numbers[i + 1].value;
        break;
      }
    }
  }
  if (rssi) q.rssi_dbm = static_cast<int>(std::lround(*rssi));
  if (snr) q.snr_db = *snr;
  return q;
}

int rssi_grade(int rssi_dbm) noexcept {
  if (rssi_dbm >= -70) return 3;
  if (rssi_dbm >= -90) return 2;
  if (rssi_dbm >= -110) return 1;
  return 0;
}

std::chrono::microseconds lora_time_on_air(const DataRate& rate, std::size_t phy_payload_bytes) {
  const double sf = rate.spreading_factor;
  const double bw_hz = rate.bandwidth_khz * 1000.0;
  const double t_symbol = std::pow(2.0, sf) / bw_hz;  // seconds
  const int low_dr_optimise = t_symbol > 0.016 ? 1 : 0;
  const int coding_rate = 1;  // 4/5
  const double preamble_symbols = 8.0 + 4.25;
  const double numerator = 8.0 * static_cast<double>(phy_payload_bytes) - 4.0 * sf + 28.0 + 16.0;
  const double denominator = 4.0 * (sf - 2.0 * low_dr_optimise);
  const double payload_symbols =
      8.0 + std::max(std::ceil(numerator / denominator) * (coding_rate + 4), 0.0);
  const double seconds = (preamble_symbols + payload_symbols) * t_symbol;
  return std::chrono::microseconds(static_cast<long long>(seconds * 1e6));
}

}  // namespace tarang
