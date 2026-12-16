/// @file frame.hpp
/// @brief Frame encoding/decoding and the streaming FrameParser state machine.
///
/// Frame layout:  [start][length][type][body...]
/// `length` counts every byte after the start byte *including itself*, so a
/// complete frame is `length + 1` bytes long (API doc §4.5).
#pragma once

#include "tarang/bytes.hpp"
#include "tarang/protocol.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace tarang {

/// A decoded frame. `body` holds everything after the packet-type byte.
struct Frame {
  std::uint8_t start = kStartByte;
  std::uint8_t type_byte = 0;
  Bytes body;

  PacketType type() const noexcept { return static_cast<PacketType>(type_byte); }

  /// Re-encodes the frame to its exact wire bytes.
  Bytes encode() const;
};

/// Encodes a frame. @throws std::invalid_argument if the body is too long.
Bytes encode_frame(std::uint8_t start, PacketType type, const Bytes& body);

/// Maximum body size that still fits the one-byte length field.
inline constexpr std::size_t kMaxBodySize = kMaxLengthField - kFrameHeaderInLength;

/// Strictly decodes a single complete frame.
/// @throws ProtocolError when the bytes are not exactly one valid frame.
Frame decode_frame(const Bytes& bytes);

/// Incremental parser turning an arbitrary byte stream into frames.
///
/// The parser resynchronises after line noise, boot messages or truncated
/// frames: bytes that cannot start a valid frame are reported as discarded,
/// and a partial frame that stalls for longer than `stall_timeout` is
/// abandoned (its first byte is dropped and the rest rescanned).
class FrameParser {
 public:
  using Clock = std::chrono::steady_clock;

  struct Output {
    std::vector<Frame> frames;  ///< Frames completed by this call, in order.
    Bytes discarded;            ///< Bytes skipped while resynchronising.
  };

  explicit FrameParser(std::chrono::milliseconds stall_timeout = std::chrono::milliseconds(500))
      : stall_timeout_(stall_timeout) {}

  /// Feeds received bytes (may be empty, which only checks for a stalled frame).
  Output feed(const std::uint8_t* data, std::size_t size, Clock::time_point now = Clock::now());
  Output feed(const Bytes& data, Clock::time_point now = Clock::now()) {
    return feed(data.data(), data.size(), now);
  }

  /// Number of bytes buffered for an incomplete frame.
  std::size_t pending() const noexcept { return buffer_.size(); }

  /// Drops any buffered partial frame.
  void reset() noexcept { buffer_.clear(); }

 private:
  void parse(Output& out);

  std::chrono::milliseconds stall_timeout_;
  std::deque<std::uint8_t> buffer_;
  Clock::time_point last_byte_{};
};

}  // namespace tarang
