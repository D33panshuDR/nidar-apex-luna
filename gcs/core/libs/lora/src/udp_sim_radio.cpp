// Simulated LoRa air for SITL: see make_udp_sim_radio in radio.hpp and uav/rs_air/lora/radio.py (UdpSimRadio).

#include <algorithm>
#include <array>

#include <asio.hpp>

#include "rs/lora/radio.hpp"

namespace rs::lora {
namespace {

class UdpSimRadio final : public ILoraRadio {
 public:
  UdpSimRadio(asio::io_context& io, uint16_t base_port, std::function<std::vector<uint8_t>()> peers, std::shared_ptr<ILogger> log)
      : sock_(io), base_port_(base_port), peers_(std::move(peers)), log_(std::move(log)) {}
  ~UdpSimRadio() override { stop(); }
  UdpSimRadio(const UdpSimRadio&) = delete;
  UdpSimRadio& operator=(const UdpSimRadio&) = delete;

  Status start(RxHandler on_rx) override {
    on_rx_ = std::move(on_rx);
    std::error_code ec;
    sock_.open(asio::ip::udp::v4(), ec);
    if (!ec) sock_.bind({asio::ip::make_address_v4("127.0.0.1"), base_port_}, ec);
    if (ec) {
      status_.detail = ec.message();
      return fail(make_error(ErrorCode::kLinkDown, "cannot bind the simulated LoRa radio")
                      .with("port", std::to_string(base_port_))
                      .with("error", ec.message()));
    }
    status_.ok = true;
    status_.detail = "sim:" + std::to_string(base_port_);
    running_ = true;
    receive();
    return ok();
  }

  void send(std::vector<uint8_t> frame, std::optional<Eui> dest) override {
    std::vector<uint8_t> dgram(kGcsEui.begin(), kGcsEui.end());
    dgram.insert(dgram.end(), frame.begin(), frame.end());
    if (dest) {
      sendto(dgram, (*dest)[7]);
      return;
    }
    for (uint8_t node : peers_()) sendto(dgram, node);
  }

  RadioStatus status() const override { return status_; }

  void stop() override {
    running_ = false;
    std::error_code ec;
    sock_.close(ec);
  }

 private:
  static constexpr Eui kGcsEui{0x52, 0x53, 0, 0, 0, 0, 0, 0};

  void sendto(const std::vector<uint8_t>& dgram, uint8_t node) {
    std::error_code ec;
    sock_.send_to(asio::buffer(dgram), {asio::ip::make_address_v4("127.0.0.1"), static_cast<uint16_t>(base_port_ + node)}, 0, ec);
    if (ec) {
      ++status_.tx_errors;
    } else {
      ++status_.tx_frames;
    }
  }

  void receive() {
    sock_.async_receive_from(asio::buffer(buf_), sender_, [this](const std::error_code& ec, size_t n) {
      if (!running_ || ec == asio::error::operation_aborted) return;
      if (!ec && n > kGcsEui.size()) {
        ++status_.rx_frames;
        LoraRx rx;
        Eui src{};
        std::copy_n(buf_.begin(), src.size(), src.begin());
        rx.source = src;
        rx.data.assign(buf_.begin() + static_cast<std::ptrdiff_t>(src.size()), buf_.begin() + static_cast<std::ptrdiff_t>(n));
        if (on_rx_) on_rx_(std::move(rx));
      }
      receive();
    });
  }

  asio::ip::udp::socket sock_;
  uint16_t base_port_;
  std::function<std::vector<uint8_t>()> peers_;
  std::shared_ptr<ILogger> log_;
  RxHandler on_rx_;
  RadioStatus status_;
  asio::ip::udp::endpoint sender_;
  std::array<uint8_t, 512> buf_{};
  bool running_{false};
};

}  // namespace

Eui sim_eui(uint8_t node) { return {0x52, 0x53, 0, 0, 0, 0, 0, node}; }

std::unique_ptr<ILoraRadio> make_udp_sim_radio(asio::io_context& io, uint16_t base_port,
                                               std::function<std::vector<uint8_t>()> peers, std::shared_ptr<ILogger> log) {
  return std::make_unique<UdpSimRadio>(io, base_port, std::move(peers), std::move(log));
}

}  // namespace rs::lora
