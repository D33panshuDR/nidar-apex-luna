#include "tarang/logger.hpp"

#include <cstdio>
#include <ctime>
#include <filesystem>
#include <stdexcept>

namespace tarang {
namespace {

std::string format_time(std::chrono::system_clock::time_point time, bool with_date) {
  const auto seconds = std::chrono::system_clock::to_time_t(time);
  const auto millis =
      std::chrono::duration_cast<std::chrono::milliseconds>(time.time_since_epoch()).count() % 1000;
  std::tm local{};
  localtime_r(&seconds, &local);
  char buffer[48];
  std::strftime(buffer, sizeof(buffer), with_date ? "%Y-%m-%d %H:%M:%S" : "%H:%M:%S", &local);
  char out[64];
  std::snprintf(out, sizeof(out), "%s.%03d", buffer, static_cast<int>(millis));
  return out;
}

std::string describe_payload(const Bytes& data) {
  std::string text = "[" + std::to_string(data.size()) + " B] " + to_hex(data);
  if (is_printable(data)) text += "  \"" + std::string(data.begin(), data.end()) + "\"";
  return text;
}

}  // namespace

std::string timestamp_now() { return format_time(std::chrono::system_clock::now(), true); }

std::string clock_time(std::chrono::system_clock::time_point time) { return format_time(time, false); }

RotatingFile::RotatingFile(std::string path, std::size_t max_bytes)
    : path_(std::move(path)), max_bytes_(max_bytes) {
  open();
}

void RotatingFile::open() noexcept {
  std::error_code ec;
  written_ = static_cast<std::size_t>(std::filesystem::exists(path_, ec) ? std::filesystem::file_size(path_, ec) : 0);
  stream_.open(path_, std::ios::app);
}

void RotatingFile::rotate() noexcept {
  stream_.close();
  std::error_code ec;
  std::filesystem::rename(path_, path_ + ".1", ec);
  written_ = 0;
  stream_.open(path_, std::ios::trunc);
}

void RotatingFile::write_line(const std::string& line) noexcept {
  try {
    std::lock_guard lock(mutex_);
    if (!stream_) return;
    if (written_ > max_bytes_) rotate();
    const std::string entry = timestamp_now() + "  " + line + "\n";
    stream_ << entry;
    stream_.flush();
    written_ += entry.size();
  } catch (...) {
    // Logging must never disturb the device.
  }
}

FileLogger::FileLogger(const std::string& directory, std::size_t max_bytes)
    : raw_((std::filesystem::create_directories(directory), directory + "/tarang_raw_hex.log"), max_bytes),
      app_(directory + "/tarang_app_data.log", max_bytes) {}

void FileLogger::note(const std::string& message) { app_.write_line("NOTE " + message); }

void FileLogger::on_bytes_sent(const Bytes& bytes) { raw_.write_line("TX  " + to_hex(bytes)); }

void FileLogger::on_frame_received(const Frame& frame) {
  raw_.write_line("RX  " + to_hex(frame.encode()) + "   (" + to_string(frame.type()) + ")");
}

void FileLogger::on_bytes_discarded(const Bytes& bytes) { raw_.write_line("DROP " + to_hex(bytes)); }

void FileLogger::on_data_received(const RxPacket& packet) {
  app_.write_line(std::string(packet.multicast ? "RX-MC " : "RX ") + "from " +
                  (packet.source ? packet.source->to_string() : std::string("peer")) + " " +
                  describe_payload(packet.data));
}

void FileLogger::on_send_completed(const TxRecord& record) {
  app_.write_line("TX " + (record.destination ? "to " + record.destination->to_string() + " " : std::string()) +
                  describe_payload(record.payload) + " -> " + to_string(record.result.outcome) + " in " +
                  std::to_string(record.result.latency.count()) + " ms");
}

void FileLogger::on_unsolicited_frame(const Frame& frame) {
  app_.write_line("UNSOLICITED " + to_string(frame.type()) + " " + to_hex(frame.encode()));
}

void FileLogger::on_connection_changed(bool connected, const std::string& reason) {
  app_.write_line(std::string(connected ? "LINK UP " : "LINK DOWN ") + reason);
}

}  // namespace tarang
