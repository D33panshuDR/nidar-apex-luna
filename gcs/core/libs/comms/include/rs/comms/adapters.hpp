#pragma once
// Concrete adapters: UDP (stage A/B), Mock (tests), Faulty (decorator for fault injection on any transport).

#include <deque>
#include <memory>
#include <random>
#include <string>

#include "rs/common/logger.hpp"
#include "rs/comms/adapter.hpp"

namespace asio {
class io_context;
}

namespace rs::comms {

// One UDP socket per peer. The GCS binds `bind_port`; the peer's address is fixed (`remote`, "host:port")
// or learned from the first datagram (the drone's mavlink-router / SITL are UDP clients).
class UdpAdapter final : public ITransportAdapter {
 public:
  UdpAdapter(asio::io_context& io, std::string name, std::string bind_host, uint16_t bind_port, std::string remote,
             std::shared_ptr<ILogger> log);
  ~UdpAdapter() override;
  TransportCapabilities capabilities() const override;
  Status start(FrameHandler on_rx) override;
  Status send(std::span<const uint8_t> frame, const TransportAddress& to) override;
  AdapterStatus status() const override;
  void stop() override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// In-memory adapter for tests: inject frames, inspect what was sent.
class MockAdapter final : public ITransportAdapter {
 public:
  explicit MockAdapter(Transport t = Transport::kIp, std::string name = "mock") : transport_(t), name_(std::move(name)) {}
  TransportCapabilities capabilities() const override { return {transport_, name_, 1200, 0, false, false}; }
  Status start(FrameHandler on_rx) override {
    on_rx_ = std::move(on_rx);
    started_ = true;
    return ok();
  }
  Status send(std::span<const uint8_t> frame, const TransportAddress&) override;
  AdapterStatus status() const override { return status_; }
  void stop() override { started_ = false; }

  void inject(std::span<const uint8_t> frame);
  std::deque<std::vector<uint8_t>> sent;
  bool fail_sends{false};

 private:
  Transport transport_;
  std::string name_;
  FrameHandler on_rx_;
  AdapterStatus status_;
  bool started_{false};
};

struct FaultConfig {
  double loss_pct{0};          // random drop, per frame
  Duration delay{};            // added latency
  Duration jitter{};           // +- uniform
  bool blackout{false};        // drop everything
  bool uplink{true};           // GCS -> vehicle affected
  bool downlink{true};         // vehicle -> GCS affected
  TimePoint until{};           // faults expire automatically at this time
};

// Decorator: applies loss / delay / blackout to any adapter. Used by DevService.InjectFault and tests.
class FaultyAdapter final : public ITransportAdapter {
 public:
  FaultyAdapter(std::unique_ptr<ITransportAdapter> inner, IScheduler& sched, uint32_t seed = 12345);
  TransportCapabilities capabilities() const override { return inner_->capabilities(); }
  Status start(FrameHandler on_rx) override;
  Status send(std::span<const uint8_t> frame, const TransportAddress& to) override;
  AdapterStatus status() const override;
  void stop() override { inner_->stop(); }

  void set_faults(const FaultConfig& f) { faults_ = f; }
  void clear_faults() { faults_.reset(); }
  std::optional<FaultConfig> faults() const;
  ITransportAdapter& inner() { return *inner_; }

 private:
  bool active(bool uplink) const;
  bool drop();
  Duration latency();
  std::unique_ptr<ITransportAdapter> inner_;
  IScheduler& sched_;
  std::mt19937 rng_;
  std::optional<FaultConfig> faults_;
  FrameHandler on_rx_;
  uint64_t dropped_{0};
};

}  // namespace rs::comms
