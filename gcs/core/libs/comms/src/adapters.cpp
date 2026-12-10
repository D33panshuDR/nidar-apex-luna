#include "rs/comms/adapters.hpp"

#include <array>

#include <asio.hpp>
#include <fmt/format.h>

namespace rs::comms {

std::string_view to_string(AdapterHealth h) {
  switch (h) {
    case AdapterHealth::kOk: return "OK";
    case AdapterHealth::kDegraded: return "DEGRADED";
    case AdapterHealth::kFault: return "FAULT";
    case AdapterHealth::kResetting: return "RESETTING";
  }
  return "?";
}

// ---------------------------------------------------------------- UdpAdapter
struct UdpAdapter::Impl {
  Impl(asio::io_context& io_ctx, std::string n, std::string host, uint16_t port, std::string rem,
       std::shared_ptr<ILogger> l)
      : io(io_ctx), socket(io_ctx), name(std::move(n)), bind_host(std::move(host)), bind_port(port),
        remote_cfg(std::move(rem)), log(std::move(l)) {}

  void receive() {
    socket.async_receive_from(asio::buffer(buf), sender, [this](const std::error_code& ec, size_t n) {
      if (ec == asio::error::operation_aborted || !running) return;
      if (ec) {
        log->warn("udp receive error", {{"adapter", name}, {"error", ec.message()}});
        status.health = AdapterHealth::kDegraded;
        status.detail = ec.message();
      } else {
        if (!remote || *remote != sender) {
          if (remote && remote_cfg.empty()) {
            log->warn("peer UDP endpoint changed", {{"adapter", name},
                                                    {"old", fmt::format("{}:{}", remote->address().to_string(), remote->port())},
                                                    {"new", fmt::format("{}:{}", sender.address().to_string(), sender.port())}});
          }
          if (remote_cfg.empty() || !remote) {
            remote = sender;
            status.remote = fmt::format("{}:{}", sender.address().to_string(), sender.port());
          }
        }
        status.rx_frames++;
        status.rx_bytes += n;
        status.health = AdapterHealth::kOk;
        if (on_rx) {
          on_rx(std::span<const uint8_t>(buf.data(), n),
                TransportAddress{fmt::format("udp:{}:{}", sender.address().to_string(), sender.port())}, RxMeta{});
        }
      }
      receive();
    });
  }

  asio::io_context& io;
  asio::ip::udp::socket socket;
  std::string name;
  std::string bind_host;
  uint16_t bind_port;
  std::string remote_cfg;
  std::shared_ptr<ILogger> log;
  std::optional<asio::ip::udp::endpoint> remote;
  asio::ip::udp::endpoint sender;
  std::array<uint8_t, 2048> buf{};
  FrameHandler on_rx;
  AdapterStatus status;
  bool running{false};
};

UdpAdapter::UdpAdapter(asio::io_context& io, std::string name, std::string bind_host, uint16_t bind_port,
                       std::string remote, std::shared_ptr<ILogger> log)
    : impl_(std::make_unique<Impl>(io, std::move(name), std::move(bind_host), bind_port, std::move(remote),
                                   std::move(log))) {}

UdpAdapter::~UdpAdapter() { stop(); }

TransportCapabilities UdpAdapter::capabilities() const {
  return {Transport::kIp, impl_->name, 1200, 10e6, false, false};
}

Status UdpAdapter::start(FrameHandler on_rx) {
  using asio::ip::udp;
  std::error_code ec;
  const auto addr = asio::ip::make_address(impl_->bind_host, ec);
  if (ec) return fail(make_error(ErrorCode::kConfig, "bad bind address").with("host", impl_->bind_host));
  impl_->socket.open(udp::v4(), ec);
  // No SO_REUSEADDR: a second GCS instance on the same port must fail loudly, not split the traffic.
  if (!ec) impl_->socket.bind(udp::endpoint(addr, impl_->bind_port), ec);
  if (ec) {
    return fail(make_error(ErrorCode::kLinkDown, "cannot bind UDP socket")
                    .with("adapter", impl_->name)
                    .with("port", std::to_string(impl_->bind_port))
                    .with("error", ec.message()));
  }
  if (!impl_->remote_cfg.empty()) {
    const auto pos = impl_->remote_cfg.rfind(':');
    if (pos == std::string::npos) return fail(make_error(ErrorCode::kConfig, "udp_remote must be host:port"));
    const auto raddr = asio::ip::make_address(impl_->remote_cfg.substr(0, pos), ec);
    if (ec) return fail(make_error(ErrorCode::kConfig, "bad udp_remote").with("value", impl_->remote_cfg));
    impl_->remote = udp::endpoint(raddr, static_cast<uint16_t>(std::stoi(impl_->remote_cfg.substr(pos + 1))));
  }
  impl_->on_rx = std::move(on_rx);
  impl_->running = true;
  impl_->receive();
  return ok();
}

Status UdpAdapter::send(std::span<const uint8_t> frame, const TransportAddress&) {
  if (!impl_->running) return fail(ErrorCode::kLinkDown, "adapter not started");
  if (!impl_->remote) return fail(make_error(ErrorCode::kLinkDown, "peer address not known yet").with("adapter", impl_->name));
  auto data = std::make_shared<std::vector<uint8_t>>(frame.begin(), frame.end());
  impl_->socket.async_send_to(asio::buffer(*data), *impl_->remote,
                              [this, data](const std::error_code& ec, size_t) {
                                if (ec && ec != asio::error::operation_aborted) {
                                  impl_->status.tx_errors++;
                                  impl_->log->warn("udp send error", {{"adapter", impl_->name}, {"error", ec.message()}});
                                }
                              });
  impl_->status.tx_frames++;
  impl_->status.tx_bytes += frame.size();
  return ok();
}

AdapterStatus UdpAdapter::status() const { return impl_->status; }

void UdpAdapter::stop() {
  if (!impl_ || !impl_->running) return;
  impl_->running = false;
  std::error_code ec;
  impl_->socket.close(ec);
}

// ---------------------------------------------------------------- MockAdapter
Status MockAdapter::send(std::span<const uint8_t> frame, const TransportAddress&) {
  if (fail_sends) {
    status_.tx_errors++;
    return fail(ErrorCode::kLinkDown, "mock send failure");
  }
  sent.emplace_back(frame.begin(), frame.end());
  status_.tx_frames++;
  return ok();
}

void MockAdapter::inject(std::span<const uint8_t> frame) {
  status_.rx_frames++;
  if (started_ && on_rx_) on_rx_(frame, TransportAddress{"mock"}, RxMeta{});
}

// ---------------------------------------------------------------- FaultyAdapter
FaultyAdapter::FaultyAdapter(std::unique_ptr<ITransportAdapter> inner, IScheduler& sched, uint32_t seed)
    : inner_(std::move(inner)), sched_(sched), rng_(seed) {}

bool FaultyAdapter::active(bool uplink) const {
  if (!faults_) return false;
  if (sched_.now() >= faults_->until) return false;
  return uplink ? faults_->uplink : faults_->downlink;
}

std::optional<FaultConfig> FaultyAdapter::faults() const {
  if (faults_ && sched_.now() < faults_->until) return faults_;
  return std::nullopt;
}

bool FaultyAdapter::drop() {
  if (faults_->blackout) return true;
  if (faults_->loss_pct <= 0) return false;
  std::uniform_real_distribution<double> d(0.0, 100.0);
  return d(rng_) < faults_->loss_pct;
}

Duration FaultyAdapter::latency() {
  Duration lat = faults_->delay;
  if (faults_->jitter.count() > 0) {
    std::uniform_int_distribution<int64_t> d(-faults_->jitter.count(), faults_->jitter.count());
    lat += Duration(d(rng_));
  }
  return lat.count() < 0 ? Duration::zero() : lat;
}

Status FaultyAdapter::start(FrameHandler on_rx) {
  on_rx_ = std::move(on_rx);
  return inner_->start([this](std::span<const uint8_t> frame, const TransportAddress& from, const RxMeta& meta) {
    if (!active(false)) {
      on_rx_(frame, from, meta);
      return;
    }
    if (drop()) {
      ++dropped_;
      return;
    }
    const Duration lat = latency();
    if (lat.count() == 0) {
      on_rx_(frame, from, meta);
      return;
    }
    auto copy = std::make_shared<std::vector<uint8_t>>(frame.begin(), frame.end());
    sched_.schedule_after(lat, [this, copy, from, meta] { on_rx_(*copy, from, meta); });
  });
}

Status FaultyAdapter::send(std::span<const uint8_t> frame, const TransportAddress& to) {
  if (!active(true)) return inner_->send(frame, to);
  if (drop()) {
    ++dropped_;
    return ok();  // looks sent, never arrives: exactly what a lossy link does
  }
  const Duration lat = latency();
  if (lat.count() == 0) return inner_->send(frame, to);
  auto copy = std::make_shared<std::vector<uint8_t>>(frame.begin(), frame.end());
  sched_.schedule_after(lat, [this, copy, to] { (void)inner_->send(*copy, to); });
  return ok();
}

AdapterStatus FaultyAdapter::status() const {
  AdapterStatus s = inner_->status();
  if (faults()) s.detail = fmt::format("fault injection active, {} frames dropped", dropped_);
  return s;
}

}  // namespace rs::comms
