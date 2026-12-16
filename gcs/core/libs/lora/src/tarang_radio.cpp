// TarangRadio: ILoraRadio over tarang_core. Device calls block (UART round trips), so they run on a TaskQueue
// worker; results reach the executor through IScheduler::post.

#include <atomic>
#include <mutex>

#include <tarang/tarang.hpp>

#include "rs/lora/tarang_radio.hpp"

namespace rs::lora {
namespace {

using namespace std::chrono_literals;

class TarangRadio final : public ILoraRadio {
 public:
  TarangRadio(IScheduler& sched, TransportFactory transport, std::string port, std::map<std::string, std::string> settings,
              std::shared_ptr<ILogger> log)
      : sched_(sched), transport_(std::move(transport)), port_(std::move(port)), settings_(std::move(settings)), log_(std::move(log)) {}
  ~TarangRadio() override { stop(); }
  TarangRadio(const TarangRadio&) = delete;
  TarangRadio& operator=(const TarangRadio&) = delete;

  Status start(RxHandler on_rx) override {
    on_rx_ = std::move(on_rx);
    if (auto st = open(); !st) return st;
    queue_ = std::make_unique<tarang::TaskQueue>([this](const std::string& job, const std::string& err) {
      log_->warn("lora radio job failed", {{"job", job}, {"error", err}});
    });
    return ok();
  }

  void send(std::vector<uint8_t> frame, std::optional<Eui> dest) override {
    if (!queue_) return;
    queue_->post("send", [this, frame = std::move(frame), dest] {
      if (!ensure_open()) {
        ++tx_errors_;
        return;
      }
      const auto to = dest ? tarang::Eui(*dest) : tarang::Eui::broadcast();
      try {
        tarang::SendOptions opts;
        opts.timeout = 1000ms;
        const auto r = device_->send(tarang::Bytes(frame.begin(), frame.end()), to, opts);
        if (r.ok()) {
          ++tx_frames_;
        } else {
          ++tx_errors_;
          log_->warn("lora send not confirmed by the module", {{"outcome", tarang::to_string(r.outcome)}});
        }
      } catch (const tarang::Error& e) {
        ++tx_errors_;
        fault(e.what());
      }
    });
  }

  RadioStatus status() const override {
    RadioStatus s;
    s.ok = ok_.load();
    {
      std::lock_guard lock(detail_mutex_);
      s.detail = detail_;
    }
    s.rx_frames = rx_frames_.load();
    s.tx_frames = tx_frames_.load();
    s.tx_errors = tx_errors_.load();
    return s;
  }

  void stop() override {
    stopping_ = true;                   // the disconnect below is ours, not a module fault
    alive_.reset();                     // posted rx callbacks are dropped from now on
    if (device_) device_->disconnect();  // stops the reader thread, so on_packet no longer runs
    if (queue_) queue_->shutdown();      // waits for the running job
    queue_.reset();
  }

 private:
  // Forwards over-the-air data from the reader thread to the worker (which reads RSSI, then posts to the executor).
  struct Listener final : tarang::DeviceListener {
    explicit Listener(TarangRadio& r) : radio(r) {}
    void on_data_received(const tarang::RxPacket& p) override { radio.on_packet(p); }
    void on_connection_changed(bool connected, const std::string& reason) override {
      if (!connected) radio.fault(reason);
    }
    TarangRadio& radio;
  };

  Status open() {
    try {
      device_ = std::make_unique<tarang::TarangDevice>(transport_());
      listener_ = std::make_shared<Listener>(*this);
      device_->add_listener(listener_);
      device_->connect(true);
      const auto current = device_->read_config();
      auto desired = current;
      desired.set(tarang::CommandId::Role, static_cast<uint32_t>(tarang::Role::Root));
      desired.set(tarang::CommandId::ConfirmMessage, 0);  // the link has its own ACKs; module ACKs double the airtime
      for (const auto& [key, value] : settings_) {
        const auto* spec = tarang::find_param(key);
        if (spec == nullptr || !spec->is_config()) {
          return fail(make_error(ErrorCode::kConfig, "unknown LoRa module setting").with("setting", key));
        }
        if (spec->id == tarang::CommandId::Role || spec->id == tarang::CommandId::ConfirmMessage ||
            spec->id == tarang::CommandId::BaudRate) {
          return fail(make_error(ErrorCode::kConfig, "LoRa module setting is owned by rs_core").with("setting", key));
        }
        desired.set(spec->id, spec->parse(value));
      }
      const auto applied = device_->apply(desired, current);
      if (!applied.ok()) return fail(make_error(ErrorCode::kLinkDown, "LoRa module did not keep its settings").with("port", port_));
      const auto info = device_->read_info();
      {
        std::lock_guard lock(detail_mutex_);
        detail_ = info.eui.to_string() + " " + info.firmware_version;
      }
      ok_ = true;
      log_->info("lora module ready", {{"port", port_}, {"eui", info.eui.to_string()}, {"firmware", info.firmware_version},
                                       {"written", std::to_string(applied.written.size())}});
      return ok();
    } catch (const std::exception& e) {  // tarang::Error, or invalid_argument from a bad setting value
      ok_ = false;
      return fail(make_error(ErrorCode::kLinkDown, "cannot open the LoRa module").with("port", port_).with("error", e.what()));
    }
  }

  // Worker thread only.
  bool ensure_open() {
    if (device_ && device_->is_connected()) return true;
    const auto now = std::chrono::steady_clock::now();
    if (now - last_reopen_ < 2s) return false;
    last_reopen_ = now;
    if (device_) device_->disconnect();
    auto st = open();
    if (!st) log_->warn("lora module reopen failed", {{"error", st.error().describe()}});
    return st.has_value();
  }

  void fault(const std::string& why) {
    ok_ = false;
    if (stopping_) return;
    {
      std::lock_guard lock(detail_mutex_);
      detail_ = why;
    }
    log_->error("lora module fault", {{"port", port_}, {"error", why}});
  }

  void on_packet(const tarang::RxPacket& p) {
    ++rx_frames_;
    LoraRx rx;
    rx.data.assign(p.data.begin(), p.data.end());
    if (p.source) rx.source = p.source->bytes();
    if (!queue_) return;
    queue_->post("rx", [this, rx = std::move(rx)]() mutable {
      try {
        const auto q = device_->read_link_quality();
        if (q.valid()) {
          rx.rssi_dbm = static_cast<float>(*q.rssi_dbm);
          if (q.snr_db) rx.snr_db = static_cast<float>(*q.snr_db);
        }
      } catch (const tarang::Error&) {  // the frame matters more than its RSSI: deliver it anyway
      }
      std::weak_ptr<bool> alive = alive_;
      sched_.post([this, alive, rx = std::move(rx)]() mutable {
        if (!alive.expired() && on_rx_) on_rx_(std::move(rx));
      });
    });
  }

  IScheduler& sched_;
  TransportFactory transport_;
  std::string port_;
  std::map<std::string, std::string> settings_;
  std::shared_ptr<ILogger> log_;
  RxHandler on_rx_;
  std::unique_ptr<tarang::TarangDevice> device_;
  std::shared_ptr<Listener> listener_;
  std::unique_ptr<tarang::TaskQueue> queue_;
  std::chrono::steady_clock::time_point last_reopen_{};
  std::atomic<bool> ok_{false};
  std::atomic<bool> stopping_{false};
  std::atomic<uint64_t> rx_frames_{0};
  std::atomic<uint64_t> tx_frames_{0};
  std::atomic<uint64_t> tx_errors_{0};
  mutable std::mutex detail_mutex_;
  std::string detail_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace

std::unique_ptr<ILoraRadio> make_tarang_radio(IScheduler& sched, TransportFactory transport, std::string name,
                                              std::map<std::string, std::string> settings, std::shared_ptr<ILogger> log) {
  return std::make_unique<TarangRadio>(sched, std::move(transport), std::move(name), std::move(settings), std::move(log));
}

std::unique_ptr<ILoraRadio> make_tarang_radio(IScheduler& sched, std::string port, std::map<std::string, std::string> settings,
                                              std::shared_ptr<ILogger> log) {
  TransportFactory serial = [port] { return std::make_unique<tarang::SerialPort>(port); };
  return make_tarang_radio(sched, std::move(serial), port, std::move(settings), std::move(log));
}

}  // namespace rs::lora
