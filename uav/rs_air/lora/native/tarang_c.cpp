// C API over tarang_core (third_party/tarang) so rs_air can drive a TarangConnect-LN module through ctypes.
// Python side: uav/rs_air/lora/radio.py (TarangRadio). Build: `pixi run -e air lora-native`.
//
// Every function catches C++ exceptions: they must never cross the C boundary. Errors come back as a
// negative return value plus a message in the caller's buffer.

#include <tarang/tarang.hpp>

#include <chrono>
#include <condition_variable>
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <sstream>
#include <string>

namespace {

void copy_err(char* err, int errlen, const std::string& msg) {
  if (err == nullptr || errlen <= 0) return;
  const size_t n = std::min(msg.size(), static_cast<size_t>(errlen) - 1);
  std::memcpy(err, msg.data(), n);
  err[n] = '\0';
}

// Queues received packets for tarang_recv; runs on the device's reader thread.
class RxQueue final : public tarang::DeviceListener {
 public:
  void on_data_received(const tarang::RxPacket& p) override {
    {
      std::lock_guard lock(mutex_);
      if (packets_.size() >= kMax) packets_.pop_front();  // a stalled consumer loses the oldest frames
      packets_.push_back(p);
    }
    cv_.notify_one();
  }
  void on_connection_changed(bool connected, const std::string&) override {
    {
      std::lock_guard lock(mutex_);
      disconnected_ = !connected;
    }
    cv_.notify_one();
  }
  // 1 = packet, 0 = none within the timeout, -1 = link lost.
  int pop(tarang::RxPacket& out, std::chrono::milliseconds timeout) {
    std::unique_lock lock(mutex_);
    cv_.wait_for(lock, timeout, [this] { return !packets_.empty() || disconnected_; });
    if (!packets_.empty()) {
      out = std::move(packets_.front());
      packets_.pop_front();
      return 1;
    }
    return disconnected_ ? -1 : 0;
  }

 private:
  static constexpr size_t kMax = 64;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<tarang::RxPacket> packets_;
  bool disconnected_{false};
};

struct Handle {
  std::unique_ptr<tarang::TarangDevice> device;
  std::shared_ptr<RxQueue> rx = std::make_shared<RxQueue>();
};

}  // namespace

extern "C" {

// Opens `port` (or the built-in simulator when `simulate` is non-zero), detects the UART rate and reads the role.
// Returns nullptr on failure, with the reason in `err`.
void* tarang_open(const char* port, int simulate, char* err, int errlen) {
  try {
    auto h = std::make_unique<Handle>();
    std::unique_ptr<tarang::Transport> t;
    if (simulate != 0) {
      t = std::make_unique<tarang::SimulatedTransport>();
    } else {
      t = std::make_unique<tarang::SerialPort>(port == nullptr ? "" : port);
    }
    h->device = std::make_unique<tarang::TarangDevice>(std::move(t));
    h->device->add_listener(h->rx);
    h->device->connect(true);
    (void)h->device->read_config();  // also records the role, which decides how RX frames are decoded
    return h.release();  // owned by the caller until tarang_close: an opaque handle has to cross the C ABI
  } catch (const std::exception& e) {
    copy_err(err, errlen, e.what());
    return nullptr;
  }
}

void tarang_close(void* handle) {
  auto* h = static_cast<Handle*>(handle);
  if (h == nullptr) return;
  try {
    h->device->disconnect();
  } catch (...) {  // closing must not throw into Python; the port is released by the destructor anyway
  }
  delete h;  // pairs with the release() in tarang_open
}

// Applies "key=value;key=value" (keys as in `tarang_cli params`, e.g. role=SLAVE;confirm=0;data_rate=SF7 / BW125).
// Writes only what differs, then saves to flash, restarts and verifies. Returns 0, or -1 with the reason in `err`.
int tarang_apply(void* handle, const char* settings, char* err, int errlen) {
  auto* h = static_cast<Handle*>(handle);
  try {
    const auto current = h->device->read_config();
    auto desired = current;
    std::stringstream ss(settings == nullptr ? "" : settings);
    std::string item;
    while (std::getline(ss, item, ';')) {
      if (item.empty()) continue;
      const auto eq = item.find('=');
      if (eq == std::string::npos) throw std::invalid_argument("expected key=value, got '" + item + "'");
      const auto* spec = tarang::find_param(item.substr(0, eq));
      if (spec == nullptr || !spec->is_config()) throw std::invalid_argument("unknown setting '" + item.substr(0, eq) + "'");
      desired.set(spec->id, spec->parse(item.substr(eq + 1)));
    }
    const auto result = h->device->apply(desired, current);
    if (!result.ok()) throw std::runtime_error("module did not keep every setting after restart");
    return 0;
  } catch (const std::exception& e) {
    copy_err(err, errlen, e.what());
    return -1;
  }
}

// Sends `len` bytes. `dest_eui` (8 bytes) makes it a ROOT frame to that address; nullptr sends a SLAVE frame to
// the root. `timeout_ms` 0 returns right after the UART write. Returns 0 ack, 1 nack, 2 timeout, 3 sent, -1 error.
int tarang_send(void* handle, const uint8_t* data, int len, const uint8_t* dest_eui, int timeout_ms, char* err,
                int errlen) {
  auto* h = static_cast<Handle*>(handle);
  try {
    if (data == nullptr || len <= 0) throw std::invalid_argument("empty payload");
    std::optional<tarang::Eui> dest;
    if (dest_eui != nullptr) dest = tarang::Eui::from_bytes(tarang::Bytes(dest_eui, dest_eui + tarang::Eui::kSize));
    tarang::SendOptions opts;
    opts.wait_for_status = timeout_ms > 0;
    opts.timeout = std::chrono::milliseconds(timeout_ms);
    const auto r = h->device->send(tarang::Bytes(data, data + len), dest, opts);
    return static_cast<int>(r.outcome);
  } catch (const std::exception& e) {
    copy_err(err, errlen, e.what());
    return -1;
  }
}

// Waits up to `timeout_ms` for a received packet. Returns its length (truncated to `cap`), 0 if none, -1 if the
// module was disconnected. `*has_src` is 1 when `src_eui` (8 bytes) holds the sender (ROOT receivers only).
int tarang_recv(void* handle, uint8_t* buf, int cap, uint8_t* src_eui, int* has_src, int timeout_ms) {
  auto* h = static_cast<Handle*>(handle);
  try {
    tarang::RxPacket p;
    const int r = h->rx->pop(p, std::chrono::milliseconds(timeout_ms));
    if (r <= 0) return r;
    const int n = std::min(cap, static_cast<int>(p.data.size()));
    std::memcpy(buf, p.data.data(), static_cast<size_t>(n));
    *has_src = p.source ? 1 : 0;
    if (p.source) std::memcpy(src_eui, p.source->bytes().data(), tarang::Eui::kSize);
    return n;
  } catch (...) {
    return -1;
  }
}

// RSSI (dBm) and SNR (dB) of the last received packet. Returns 0, or -1 if unavailable.
int tarang_link_quality(void* handle, int* rssi, double* snr) {
  auto* h = static_cast<Handle*>(handle);
  try {
    const auto q = h->device->read_link_quality();
    if (!q.valid()) return -1;
    *rssi = *q.rssi_dbm;
    *snr = q.snr_db.value_or(0.0);
    return 0;
  } catch (...) {
    return -1;
  }
}

// "EUI firmware role" of the module, e.g. "3C:C1:F6:05:00:05:D9:69 TarangConnect_LoRaNET_v0_0_9 SLAVE".
int tarang_info(void* handle, char* buf, int len) {
  auto* h = static_cast<Handle*>(handle);
  try {
    const auto info = h->device->read_info();
    const auto role = h->device->role();
    copy_err(buf, len, info.eui.to_string() + " " + info.firmware_version + " " +
                           (role ? tarang::to_string(*role) : std::string("UNKNOWN")));
    return 0;
  } catch (const std::exception& e) {
    copy_err(buf, len, e.what());
    return -1;
  }
}

}  // extern "C"
