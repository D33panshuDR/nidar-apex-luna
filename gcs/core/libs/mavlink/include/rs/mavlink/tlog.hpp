#pragma once
// Raw telemetry log in the standard tlog format (8-byte big-endian UTC microseconds + MAVLink frame),
// readable by MAVExplorer / pymavlink. One file per vehicle, both directions.

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>

#include "rs/mavlink/mavlink.hpp"

namespace rs::mav {

class TlogWriter {
 public:
  explicit TlogWriter(std::filesystem::path dir);
  void write(uint8_t peer_sysid, const mavlink_message_t& msg);
  void flush();

 private:
  std::filesystem::path dir_;
  std::map<uint8_t, std::ofstream> files_;
  uint32_t since_flush_{0};
};

}  // namespace rs::mav
