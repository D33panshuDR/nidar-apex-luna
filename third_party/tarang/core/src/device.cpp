#include "tarang/device.hpp"

#include "tarang/errors.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>

namespace tarang {
namespace {

using Clock = std::chrono::steady_clock;

std::string ascii_value(const Bytes& value) {
  std::string text;
  for (const auto b : value) {
    if (b == 0) break;
    text.push_back(static_cast<char>(b));
  }
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.pop_back();
  return text;
}

std::string describe(PacketType expect, const std::optional<CommandId>& command) {
  if (command) return "command " + command_label(*command) + " (" + spec_for(*command).name + ")";
  return to_string(expect);
}

}  // namespace

std::string to_string(SendResult::Outcome outcome) {
  switch (outcome) {
    case SendResult::Outcome::Ack: return "ACK";
    case SendResult::Outcome::Nack: return "NACK";
    case SendResult::Outcome::Timeout: return "TIMEOUT";
    case SendResult::Outcome::Sent: return "SENT";
  }
  return "?";
}

SendResult::Outcome interpret_send_status(std::uint8_t code) noexcept {
  return code == 0x00 || code == 0x07 ? SendResult::Outcome::Ack : SendResult::Outcome::Nack;
}

bool expects_send_status(bool confirm_enabled, const std::optional<Eui>& destination) noexcept {
  return !(confirm_enabled && destination && destination->is_broadcast());
}

std::chrono::milliseconds recommended_send_timeout(const DataRate& rate, std::size_t payload_bytes,
                                                   bool confirm_enabled) {
  using namespace std::chrono;
  const auto air = duration_cast<milliseconds>(estimate_time_on_air(rate, payload_bytes));
  // Allow for the ACK frame, firmware processing and a possible retry.
  const auto factor = confirm_enabled ? 3 : 2;
  return air * factor + milliseconds(1500);
}

TarangDevice::TarangDevice(std::unique_ptr<Transport> transport, DeviceOptions options)
    : transport_(std::move(transport)), options_(options) {
  if (!transport_) throw std::invalid_argument("TarangDevice requires a transport");
}

TarangDevice::~TarangDevice() { disconnect(); }

// --- Observers -------------------------------------------------------------------

void TarangDevice::add_listener(std::shared_ptr<DeviceListener> listener) {
  if (!listener) return;
  std::lock_guard lock(listeners_mutex_);
  listeners_.push_back(std::move(listener));
}

void TarangDevice::remove_listener(const std::shared_ptr<DeviceListener>& listener) {
  std::lock_guard lock(listeners_mutex_);
  listeners_.erase(std::remove(listeners_.begin(), listeners_.end(), listener), listeners_.end());
}

template <typename Fn>
void TarangDevice::notify(Fn&& fn) {
  std::vector<std::shared_ptr<DeviceListener>> snapshot;
  {
    std::lock_guard lock(listeners_mutex_);
    snapshot = listeners_;
  }
  for (const auto& listener : snapshot) {
    try {
      fn(*listener);
    } catch (...) {
      // A faulty observer must never take down the reader thread.
    }
  }
}

// --- Connection ----------------------------------------------------------------------

int TarangDevice::connect(bool auto_baud) {
  std::lock_guard api(api_mutex_);
  disconnect();
  transport_->open();
  start_reader();

  std::vector<int> candidates{transport_->baud_rate()};
  if (auto_baud) {
    // Most likely rates first: factory default, then fastest.
    for (const int rate : {9600, 115200, 57600, 38400, 19200, 4800, 2400, 1200}) {
      if (std::find(candidates.begin(), candidates.end(), rate) == candidates.end()) {
        candidates.push_back(rate);
      }
    }
  }
  try {
    const int baud = detect_baud(candidates);
    read_value(CommandId::Role);  // needed to decode received frames correctly
    connected_ = true;
    notify([&](DeviceListener& l) {
      l.on_connection_changed(true, "connected to " + transport_->name() + " at " + std::to_string(baud) + " bps");
    });
    return baud;
  } catch (...) {
    stop_reader();
    transport_->close();
    throw;
  }
}

int TarangDevice::detect_baud(const std::vector<int>& candidates) {
  for (const int rate : candidates) {
    if (rate != transport_->baud_rate()) switch_host_baud(rate);
    if (probe(options_.probe_timeout)) return rate;
  }
  std::string tried;
  for (const int rate : candidates) tried += (tried.empty() ? "" : ", ") + std::to_string(rate);
  throw TimeoutError("module on " + transport_->name() + " did not answer (tried " + tried +
                     " bps). Check wiring/power, or press the module's RESET button.");
}

bool TarangDevice::probe(std::chrono::milliseconds timeout) {
  try {
    const auto reply = at_request(AtAccess::Read, CommandId::FirmwareVersion, {}, timeout);
    expect_success(reply, CommandId::FirmwareVersion);
    return true;
  } catch (const TimeoutError&) {
    return false;
  } catch (const ProtocolError&) {
    return false;  // garbage at the wrong baud rate
  } catch (const CommandRejected&) {
    return true;  // it answered with a valid frame, so the rate is right
  }
}

void TarangDevice::switch_host_baud(int baud_rate) {
  stop_reader();
  transport_->set_baud_rate(baud_rate);
  start_reader();
}

void TarangDevice::disconnect() noexcept {
  std::lock_guard api(api_mutex_);
  stop_reader();
  const bool was_connected = connected_.exchange(false);
  transport_->close();
  if (was_connected) notify([](DeviceListener& l) { l.on_connection_changed(false, "disconnected"); });
}

// --- Reader thread ---------------------------------------------------------------------

void TarangDevice::start_reader() {
  stop_reader();
  {
    std::lock_guard lock(pending_mutex_);
    link_failed_ = false;
  }
  parser_.reset();
  stop_reader_ = false;
  reader_ = std::thread([this] { reader_loop(); });
}

void TarangDevice::stop_reader() noexcept {
  stop_reader_ = true;
  if (reader_.joinable()) {
    if (reader_.get_id() == std::this_thread::get_id()) {
      reader_.detach();  // called from a listener callback; the loop exits on its own
    } else {
      reader_.join();
    }
  }
}

void TarangDevice::reader_loop() {
  while (!stop_reader_) {
    Bytes data;
    try {
      data = transport_->read_some(options_.read_poll);
    } catch (const std::exception& error) {
      handle_link_failure(error.what());
      return;
    }
    auto out = parser_.feed(data);
    if (!out.discarded.empty()) {
      notify([&](DeviceListener& l) { l.on_bytes_discarded(out.discarded); });
    }
    for (const auto& frame : out.frames) {
      notify([&](DeviceListener& l) { l.on_frame_received(frame); });
      dispatch(frame);
    }
  }
}

void TarangDevice::handle_link_failure(const std::string& reason) {
  {
    std::lock_guard lock(pending_mutex_);
    link_failed_ = true;
  }
  pending_cv_.notify_all();
  const bool was_connected = connected_.exchange(false);
  if (was_connected) notify([&](DeviceListener& l) { l.on_connection_changed(false, reason); });
}

namespace {
bool is_boot_banner(const Frame& frame) {
  static const std::string banner(kBootBanner);
  return frame.start == kStartByte && frame.type() == PacketType::RootTx &&
         std::string(frame.body.begin(), frame.body.end()) == banner;
}
}  // namespace

void TarangDevice::dispatch(const Frame& frame) {
  if (is_boot_banner(frame)) {
    {
      std::lock_guard lock(pending_mutex_);
      ++boot_count_;
    }
    pending_cv_.notify_all();
    notify([](DeviceListener& l) { l.on_module_started(); });
    return;
  }
  {
    std::lock_guard lock(pending_mutex_);
    if (pending_ != nullptr && !pending_->reply) {
      bool matches = frame.type() == PacketType::InvalidResponse;  // fails any request
      if (frame.type() == pending_->expect) {
        matches = true;
        if (pending_->command && frame.type() == PacketType::AtResponse) {
          matches = frame.body.size() >= 2 && frame.body[0] == msb(*pending_->command) &&
                    frame.body[1] == lsb(*pending_->command);
        }
      }
      if (matches) {
        pending_->reply = frame;
        pending_cv_.notify_all();
        return;
      }
    }
  }

  if ((frame.type() == PacketType::UnicastRx || frame.type() == PacketType::MulticastRx) && !frame.body.empty()) {
    // ROOT: [flags][8-byte source EUI][data...]   SLAVE: [flags][data...]
    // Unknown role: follow the API document (source present) when it fits.
    const auto role = this->role();
    const bool with_source = role ? *role == Role::Root : frame.body.size() >= 1 + Eui::kSize;
    if (!with_source || frame.body.size() >= 1 + Eui::kSize) {
      RxPacket packet;
      packet.flags = frame.body[0];
      auto data_begin = frame.body.begin() + 1;
      if (with_source) {
        packet.source = Eui::from_bytes(Bytes(data_begin, data_begin + Eui::kSize));
        data_begin += Eui::kSize;
      }
      packet.data.assign(data_begin, frame.body.end());
      packet.multicast = frame.type() == PacketType::MulticastRx;
      packet.time = std::chrono::system_clock::now();
      notify([&](DeviceListener& l) { l.on_data_received(packet); });
      return;
    }
  }
  notify([&](DeviceListener& l) { l.on_unsolicited_frame(frame); });
}

// --- Request / response ------------------------------------------------------------------

void TarangDevice::write_bytes(const Bytes& bytes) {
  transport_->write(bytes);
  notify([&](DeviceListener& l) { l.on_bytes_sent(bytes); });
}

Frame TarangDevice::request(const Bytes& frame, PacketType expect, std::optional<CommandId> command,
                            std::chrono::milliseconds timeout) {
  std::lock_guard api(api_mutex_);
  if (!transport_->is_open() || !reader_.joinable()) {
    throw TransportError("not connected to a module");
  }
  Pending pending{expect, command, std::nullopt};
  {
    std::lock_guard lock(pending_mutex_);
    if (link_failed_) throw TransportError("serial link to " + transport_->name() + " was lost");
    pending_ = &pending;
  }
  try {
    write_bytes(frame);
  } catch (...) {
    std::lock_guard lock(pending_mutex_);
    pending_ = nullptr;
    throw;
  }

  std::unique_lock lock(pending_mutex_);
  pending_cv_.wait_for(lock, timeout, [&] { return pending.reply.has_value() || link_failed_; });
  pending_ = nullptr;
  if (!pending.reply) {
    if (link_failed_) throw TransportError("serial link to " + transport_->name() + " was lost");
    throw TimeoutError("no response to " + describe(expect, command) + " within " +
                       std::to_string(timeout.count()) + " ms");
  }
  if (pending.reply->type() == PacketType::InvalidResponse) {
    throw ProtocolError("module rejected the packet as invalid (0x88" +
                        (pending.reply->body.empty() ? std::string() : " " + to_hex(pending.reply->body)) +
                        ") while waiting for " + describe(expect, command));
  }
  return *pending.reply;
}

Frame TarangDevice::at_request(AtAccess access, CommandId id, const Bytes& value,
                               std::chrono::milliseconds timeout) {
  Bytes body{static_cast<std::uint8_t>(access), msb(id), lsb(id)};
  body.insert(body.end(), value.begin(), value.end());
  return request(encode_frame(kStartByte, PacketType::AtCommand, body), PacketType::AtResponse, id, timeout);
}

void TarangDevice::expect_success(const Frame& reply, CommandId id) const {
  if (reply.body.size() < 3) {
    throw ProtocolError("truncated AT response for " + command_label(id) + ": " + to_hex(reply.encode()));
  }
  const auto status = static_cast<AtStatus>(reply.body[2]);
  if (status != AtStatus::Success) throw CommandRejected(id, status);
}

Bytes TarangDevice::read_raw(CommandId id) {
  const auto reply = at_request(AtAccess::Read, id, {}, options_.response_timeout);
  expect_success(reply, id);
  return Bytes(reply.body.begin() + 3, reply.body.end());
}

void TarangDevice::write_raw(CommandId id, const Bytes& value) {
  const auto reply = at_request(AtAccess::Write, id, value, options_.response_timeout);
  expect_success(reply, id);
}

std::uint32_t TarangDevice::read_value(CommandId id) {
  const auto value = spec_for(id).decode(read_raw(id));
  if (id == CommandId::Role) role_ = value <= 1 ? static_cast<int>(value) : -1;
  return value;
}

std::optional<Role> TarangDevice::role() const noexcept {
  const int role = role_.load();
  if (role < 0) return std::nullopt;
  return static_cast<Role>(role);
}

void TarangDevice::write_value(CommandId id, std::uint32_t value) { write_raw(id, spec_for(id).encode(value)); }

void TarangDevice::system_command(CommandId id, std::chrono::milliseconds timeout) {
  // System commands use the 0x00 selector, as in the vendor examples (§5.1).
  const auto reply = at_request(AtAccess::Read, id, {}, timeout);
  expect_success(reply, id);
}

DeviceInfo TarangDevice::read_info() {
  std::lock_guard api(api_mutex_);
  DeviceInfo info;
  info.eui = Eui::from_bytes(read_raw(CommandId::DeviceEui));
  info.hardware_version = ascii_value(read_raw(CommandId::HardwareVersion));
  info.firmware_version = ascii_value(read_raw(CommandId::FirmwareVersion));
  return info;
}

ModuleConfig TarangDevice::read_config() {
  std::lock_guard api(api_mutex_);
  ModuleConfig config;
  for (const auto* spec : config_params()) config.assign_unchecked(spec->id, read_value(spec->id));
  return config;
}

LinkQuality TarangDevice::read_link_quality() {
  return parse_link_quality(ascii_value(read_raw(CommandId::RssiSnr)));
}

void TarangDevice::flash_write() { system_command(CommandId::FlashWrite, options_.response_timeout); }

void TarangDevice::restart() {
  std::lock_guard api(api_mutex_);
  std::uint64_t boots_before = 0;
  {
    std::lock_guard lock(pending_mutex_);
    boots_before = boot_count_;
  }
  system_command(CommandId::Restart, options_.response_timeout);
  bool banner = false;
  {
    std::unique_lock lock(pending_mutex_);
    banner = pending_cv_.wait_for(lock, options_.restart_delay,
                                  [&] { return boot_count_ != boots_before || link_failed_; });
  }
  // Firmware without a banner: the full restart_delay has already elapsed.
  if (banner) std::this_thread::sleep_for(options_.boot_settle);
}

void TarangDevice::restore_defaults() { system_command(CommandId::RestoreDefaults, options_.restore_timeout); }

ModuleConfig TarangDevice::factory_reset(const ProgressCallback& progress) {
  std::lock_guard api(api_mutex_);
  auto report = [&](const std::string& message) {
    if (progress) progress(message);
  };
  report("Restoring factory defaults (up to 2 s)...");
  restore_defaults();
  report("Saving to flash...");
  flash_write();
  report("Restarting module...");
  restart();
  report("Re-detecting UART rate...");
  if (!probe(options_.response_timeout)) {
    detect_baud({9600, 115200, 57600, 38400, 19200, 4800, 2400, 1200});
  }
  return read_config();
}

ApplyResult TarangDevice::apply(const ModuleConfig& desired, const ModuleConfig& current,
                                const ProgressCallback& progress) {
  std::lock_guard api(api_mutex_);
  auto report = [&](const std::string& message) {
    if (progress) progress(message);
  };
  ApplyResult result;
  result.host_baud_rate = transport_->baud_rate();

  auto changes = desired.diff(current);
  if (changes.empty()) {
    result.verified = current;
    return result;
  }
  // Change the UART rate last so a surprise immediate switch cannot strand
  // the remaining writes.
  std::stable_partition(changes.begin(), changes.end(), [](CommandId id) { return id != CommandId::BaudRate; });
  for (const auto id : changes) {
    const auto& spec = spec_for(id);
    report("Writing " + spec.name + " = " + spec.format(desired.get(id)) + "...");
    write_value(id, desired.get(id));
    result.written.push_back(id);
  }

  const bool baud_changed = desired.find(CommandId::BaudRate) &&
                            desired.find(CommandId::BaudRate) != current.find(CommandId::BaudRate);
  const int new_baud = baud_changed ? desired.baud_rate() : transport_->baud_rate();

  report("Saving to flash...");
  try {
    flash_write();
  } catch (const TimeoutError&) {
    if (!baud_changed) throw;
    // Some firmware switches UART speed immediately; retry at the new rate.
    switch_host_baud(new_baud);
    flash_write();
  }

  report("Restarting module...");
  restart();
  if (new_baud != transport_->baud_rate()) {
    report("Switching host UART to " + std::to_string(new_baud) + " bps...");
    switch_host_baud(new_baud);
  }
  if (!probe(options_.response_timeout)) {
    report("Module silent at " + std::to_string(new_baud) + " bps, auto-detecting...");
    detect_baud({new_baud, 9600, 115200, 57600, 38400, 19200, 4800, 2400, 1200});
  }
  result.host_baud_rate = transport_->baud_rate();

  report("Verifying...");
  result.verified = read_config();
  for (const auto& [id, value] : desired.values()) {
    if (result.verified.find(id) != value) result.mismatched.push_back(id);
  }
  return result;
}

// --- Data layer ----------------------------------------------------------------------------

std::size_t TarangDevice::max_payload(bool root) noexcept {
  return kMaxBodySize - (root ? Eui::kSize : 0);
}

SendResult TarangDevice::send(const Bytes& payload, const std::optional<Eui>& destination,
                              const SendOptions& options) {
  if (payload.empty()) throw std::invalid_argument("payload is empty");
  if (payload.size() > max_payload(destination.has_value())) {
    throw std::invalid_argument("payload of " + std::to_string(payload.size()) + " bytes exceeds " +
                                std::to_string(max_payload(destination.has_value())) + " bytes");
  }
  Bytes body;
  if (destination) body = destination->to_bytes();
  body.insert(body.end(), payload.begin(), payload.end());
  const auto type = destination ? PacketType::RootTx : PacketType::SlaveTx;

  TxRecord record;
  record.destination = destination;
  record.payload = payload;
  record.time = std::chrono::system_clock::now();
  const auto started = Clock::now();
  const auto frame = encode_frame(kStartByte, type, body);
  if (!options.wait_for_status) {
    send_raw(frame);
    record.result.outcome = SendResult::Outcome::Sent;
  } else {
    try {
      const auto reply = request(frame, PacketType::SentStatus, std::nullopt, options.timeout);
      if (reply.body.empty()) throw ProtocolError("empty 0x81 sent-status frame");
      record.result.status_code = reply.body[0];
      record.result.outcome = interpret_send_status(reply.body[0]);
    } catch (const TimeoutError&) {
      record.result.outcome = SendResult::Outcome::Timeout;
    }
  }
  record.result.latency = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - started);
  notify([&](DeviceListener& l) { l.on_send_completed(record); });
  return record.result;
}

void TarangDevice::send_raw(const Bytes& bytes) {
  std::lock_guard api(api_mutex_);
  if (!transport_->is_open()) throw TransportError("not connected to a module");
  write_bytes(bytes);
}

}  // namespace tarang
