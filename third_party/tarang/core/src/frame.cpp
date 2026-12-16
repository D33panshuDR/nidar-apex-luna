#include "tarang/frame.hpp"

#include "tarang/errors.hpp"

#include <stdexcept>

namespace tarang {
namespace {

bool is_start_byte(std::uint8_t b) noexcept { return b == kStartByte || b == kRxStartByte; }

}  // namespace

Bytes Frame::encode() const {
  Bytes out;
  out.reserve(body.size() + 3);
  out.push_back(start);
  out.push_back(static_cast<std::uint8_t>(body.size() + kFrameHeaderInLength));
  out.push_back(type_byte);
  out.insert(out.end(), body.begin(), body.end());
  return out;
}

Bytes encode_frame(std::uint8_t start, PacketType type, const Bytes& body) {
  if (body.size() > kMaxBodySize) {
    throw std::invalid_argument("frame body of " + std::to_string(body.size()) +
                                " bytes exceeds the maximum of " + std::to_string(kMaxBodySize));
  }
  return Frame{start, static_cast<std::uint8_t>(type), body}.encode();
}

Frame decode_frame(const Bytes& bytes) {
  if (bytes.size() < 3) throw ProtocolError("frame is shorter than its 3-byte header");
  if (!is_start_byte(bytes[0])) {
    throw ProtocolError("invalid start byte 0x" + to_hex(bytes[0]));
  }
  const std::size_t length = bytes[1];
  if (length < kFrameHeaderInLength || bytes.size() != length + 1) {
    throw ProtocolError("length byte 0x" + to_hex(bytes[1]) + " does not match frame size " +
                        std::to_string(bytes.size()));
  }
  Frame frame;
  frame.start = bytes[0];
  frame.type_byte = bytes[2];
  frame.body.assign(bytes.begin() + 3, bytes.end());
  return frame;
}

FrameParser::Output FrameParser::feed(const std::uint8_t* data, std::size_t size,
                                      Clock::time_point now) {
  Output out;
  // A partial frame that has not progressed for too long is treated as noise:
  // drop its first byte so the remainder gets rescanned for a real frame.
  // Every buffered byte predates the stall, so keep rescanning until clean.
  while (!buffer_.empty() && now - last_byte_ > stall_timeout_) {
    out.discarded.push_back(buffer_.front());
    buffer_.pop_front();
    parse(out);
  }
  if (size > 0) {
    buffer_.insert(buffer_.end(), data, data + size);
    last_byte_ = now;
  }
  parse(out);
  return out;
}

void FrameParser::parse(Output& out) {
  for (;;) {
    while (!buffer_.empty() && !is_start_byte(buffer_.front())) {
      out.discarded.push_back(buffer_.front());
      buffer_.pop_front();
    }
    if (buffer_.size() < 2) return;

    const std::size_t length = buffer_[1];
    const bool bad_length = length < kFrameHeaderInLength;
    const bool bad_type = buffer_.size() >= 3 && !is_known_packet_type(buffer_[2]);
    if (bad_length || bad_type) {
      // Not a real frame start: skip it and rescan from the next byte.
      out.discarded.push_back(buffer_.front());
      buffer_.pop_front();
      continue;
    }
    if (buffer_.size() < length + 1) return;  // wait for the rest

    Frame frame;
    frame.start = buffer_[0];
    frame.type_byte = buffer_[2];
    frame.body.assign(buffer_.begin() + 3, buffer_.begin() + static_cast<long>(length + 1));
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(length + 1));
    out.frames.push_back(std::move(frame));
  }
}

}  // namespace tarang
