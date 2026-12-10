#include "rs/mavlink/tlog.hpp"

#include <chrono>

#include <fmt/format.h>

#include "rs/mavlink/util.hpp"

namespace rs::mav {

TlogWriter::TlogWriter(std::filesystem::path dir) : dir_(std::move(dir)) { std::filesystem::create_directories(dir_); }

void TlogWriter::write(uint8_t peer_sysid, const mavlink_message_t& msg) {
  auto it = files_.find(peer_sysid);
  if (it == files_.end()) {
    it = files_.emplace(peer_sysid, std::ofstream(dir_ / fmt::format("mavlink_{}.tlog", peer_sysid), std::ios::binary)).first;
  }
  const uint64_t us = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                                                std::chrono::system_clock::now().time_since_epoch())
                                                .count());
  char ts[8];
  for (int i = 0; i < 8; ++i) ts[i] = static_cast<char>((us >> (56 - 8 * i)) & 0xffU);
  it->second.write(ts, 8);
  const auto bytes = to_bytes(msg);
  it->second.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
  if (++since_flush_ >= 200) flush();
}

void TlogWriter::flush() {
  for (auto& [id, f] : files_) f.flush();
  since_flush_ = 0;
}

}  // namespace rs::mav
