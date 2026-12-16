#include "tarang/sim_transport.hpp"

#include "tarang/errors.hpp"

#include <stdexcept>

namespace tarang {

SimulatedTransport::SimulatedTransport(Settings settings, int host_baud)
    : settings_(std::move(settings)), host_baud_(host_baud), module_baud_(settings_.module_baud) {
  const auto defaults = ModuleConfig::factory_defaults();
  flash_ = defaults.values();
  flash_[CommandId::BaudRate] = *baud_index_for_rate(module_baud_);
  volatile_ = flash_;
}

void SimulatedTransport::open() {
  std::lock_guard lock(mutex_);
  open_ = true;
  fail_ = false;
}

void SimulatedTransport::close() noexcept {
  std::lock_guard lock(mutex_);
  open_ = false;
  to_host_.clear();
}

bool SimulatedTransport::is_open() const noexcept {
  std::lock_guard lock(mutex_);
  return open_;
}

void SimulatedTransport::set_baud_rate(int baud_rate) {
  if (!baud_index_for_rate(baud_rate)) throw std::invalid_argument("unsupported baud rate");
  std::lock_guard lock(mutex_);
  host_baud_ = baud_rate;
  to_host_.clear();
}

int SimulatedTransport::baud_rate() const noexcept {
  std::lock_guard lock(mutex_);
  return host_baud_;
}

void SimulatedTransport::write(const Bytes& bytes) {
  std::unique_lock lock(mutex_);
  if (!open_) throw TransportError("sim: write on closed transport");
  if (host_baud_ != module_baud_) return;  // the module sees only noise
  auto out = from_host_.feed(bytes);
  for (const auto& frame : out.frames) {
    written_.push_back(frame.encode());
    handle(frame);
  }
  lock.unlock();
  cv_.notify_all();
}

Bytes SimulatedTransport::read_some(std::chrono::milliseconds timeout) {
  std::unique_lock lock(mutex_);
  cv_.wait_for(lock, timeout, [&] { return !to_host_.empty() || fail_ || !open_; });
  if (fail_) throw TransportError("sim: link failed");
  if (!open_) throw TransportError("sim: transport closed");
  Bytes out(to_host_.begin(), to_host_.end());
  to_host_.clear();
  return out;
}

void SimulatedTransport::flush_input() {
  std::lock_guard lock(mutex_);
  to_host_.clear();
}

void SimulatedTransport::inject(const Bytes& bytes) {
  {
    std::lock_guard lock(mutex_);
    to_host_.insert(to_host_.end(), bytes.begin(), bytes.end());
  }
  cv_.notify_all();
}

void SimulatedTransport::fail_link() {
  {
    std::lock_guard lock(mutex_);
    fail_ = true;
  }
  cv_.notify_all();
}

std::uint32_t SimulatedTransport::module_value(CommandId id) const {
  std::lock_guard lock(mutex_);
  return volatile_.at(id);
}

std::uint32_t SimulatedTransport::flashed_value(CommandId id) const {
  std::lock_guard lock(mutex_);
  return flash_.at(id);
}

std::vector<Bytes> SimulatedTransport::written_frames() const {
  std::lock_guard lock(mutex_);
  return written_;
}

void SimulatedTransport::set_peer_absent(bool absent) {
  std::lock_guard lock(mutex_);
  settings_.peer_absent = absent;
}

void SimulatedTransport::reply(const Bytes& bytes) { to_host_.insert(to_host_.end(), bytes.begin(), bytes.end()); }

void SimulatedTransport::reply_at(CommandId id, AtStatus status, const Bytes& value) {
  Bytes body{msb(id), lsb(id), static_cast<std::uint8_t>(status)};
  body.insert(body.end(), value.begin(), value.end());
  reply(encode_frame(kStartByte, PacketType::AtResponse, body));
}

void SimulatedTransport::boot() {
  volatile_ = flash_;
  module_baud_ = baud_rate_for_index(static_cast<std::uint8_t>(flash_[CommandId::BaudRate]));
}

void SimulatedTransport::handle(const Frame& frame) {
  switch (frame.type()) {
    case PacketType::AtCommand:
      handle_at(frame);
      return;
    case PacketType::SlaveTx:
    case PacketType::RootTx: {
      const bool root = frame.type() == PacketType::RootTx;
      const bool role_ok = (volatile_[CommandId::Role] == 1) == root;
      if (!role_ok || frame.body.size() < (root ? Eui::kSize + 1 : 1)) {
        reply(encode_frame(kStartByte, PacketType::InvalidResponse, {}));
        return;
      }
      // Mirrors firmware v0_0_9: success is 0x07; a confirmed unicast that
      // nobody acknowledges and a confirmed broadcast get no status at all.
      const bool confirm = volatile_[CommandId::ConfirmMessage] == 1;
      bool broadcast = false;
      if (root) {
        broadcast = Eui::from_bytes(Bytes(frame.body.begin(), frame.body.begin() + Eui::kSize)).is_broadcast();
      }
      const bool silent = confirm && (broadcast || settings_.peer_absent);
      if (!silent) reply(encode_frame(kStartByte, PacketType::SentStatus, {static_cast<std::uint8_t>(SendStatus::ObservedOk)}));
      if (settings_.echo_peer && !settings_.peer_absent) {
        Bytes body{0x00};
        if (root) {  // like firmware v0_0_9: only ROOT receivers get the source EUI
          const auto source = settings_.echo_peer->to_bytes();
          body.insert(body.end(), source.begin(), source.end());
        }
        body.insert(body.end(), frame.body.begin() + (root ? Eui::kSize : 0), frame.body.end());
        reply(encode_frame(kRxStartByte, PacketType::UnicastRx, body));
      }
      return;
    }
    default:
      reply(encode_frame(kStartByte, PacketType::InvalidResponse, {}));
  }
}

void SimulatedTransport::handle_at(const Frame& frame) {
  if (frame.body.size() < 3) {
    reply(encode_frame(kStartByte, PacketType::InvalidResponse, {}));
    return;
  }
  const auto access = frame.body[0];
  const auto id = static_cast<CommandId>(frame.body[1] << 8 | frame.body[2]);
  const Bytes value(frame.body.begin() + 3, frame.body.end());

  const ParamSpec* spec = nullptr;
  try {
    spec = &spec_for(id);
  } catch (const std::out_of_range&) {
    reply_at(id, AtStatus::InvalidCommand);
    return;
  }

  if (spec->kind == ValueKind::Action) {
    // Vendor examples issue system commands with the 0x00 selector.
    if (access != 0x00 || !value.empty()) {
      reply_at(id, AtStatus::InvalidValue);
      return;
    }
    if (id == CommandId::RestoreDefaults) {
      volatile_ = ModuleConfig::factory_defaults().values();
    } else if (id == CommandId::FlashWrite) {
      flash_ = volatile_;
    }
    reply_at(id, AtStatus::Success);
    if (id == CommandId::Restart) {
      boot();
      const std::string banner(kBootBanner);
      reply(encode_frame(kStartByte, PacketType::RootTx, Bytes(banner.begin(), banner.end())));
    }
    return;
  }

  if (access == static_cast<std::uint8_t>(AtAccess::Read)) {
    if (!spec->readable) {
      reply_at(id, AtStatus::InvalidCommand);
      return;
    }
    switch (spec->kind) {
      case ValueKind::Eui: reply_at(id, AtStatus::Success, settings_.eui.to_bytes()); return;
      case ValueKind::Ascii: {
        const auto& text = id == CommandId::FirmwareVersion ? settings_.firmware_version : settings_.hardware_version;
        reply_at(id, AtStatus::Success, Bytes(text.begin(), text.end()));
        return;
      }
      case ValueKind::LinkQuality:
        reply_at(id, AtStatus::Success, Bytes(settings_.rssi_snr.begin(), settings_.rssi_snr.end()));
        return;
      default: reply_at(id, AtStatus::Success, spec->encode(volatile_[id])); return;
    }
  }

  if (!spec->writable || value.size() != spec->width) {
    reply_at(id, spec->writable ? AtStatus::InvalidValue : AtStatus::InvalidCommand);
    return;
  }
  std::uint32_t decoded = 0;
  for (const auto b : value) decoded = decoded << 8 | b;
  try {
    spec->validate(decoded);
  } catch (const std::invalid_argument&) {
    reply_at(id, AtStatus::InvalidValue);
    return;
  }
  if (id == CommandId::MaxPower && decoded > settings_.max_power_index) {
    reply_at(id, AtStatus::InvalidValue);
    return;
  }
  volatile_[id] = decoded;
  reply_at(id, AtStatus::Success);
}

}  // namespace tarang
