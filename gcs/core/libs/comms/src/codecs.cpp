#include "rs/comms/codecs.hpp"

#include "rs/mavlink/util.hpp"

namespace rs::comms {

RawMavlinkCodec::RawMavlinkCodec() = default;

Result<std::vector<uint8_t>> RawMavlinkCodec::encode(const mavlink_message_t& msg) {
  const mavlink_msg_entry_t* entry = mavlink_get_msg_entry(msg.msgid);
  if (entry == nullptr) {
    return fail(make_error(ErrorCode::kInvalidArgument, "message id not in the dialect")
                    .with("msgid", std::to_string(msg.msgid)));
  }
  // Re-finalise with this link's own sequence counter. Use the frame's own (already zero-trimmed) payload
  // length: finalize writes the CRC bytes just past the payload, so bytes beyond msg.len are not payload.
  mavlink_message_t m = msg;
  mavlink_finalize_message_buffer(&m, msg.sysid, msg.compid, &tx_status_, entry->min_msg_len, msg.len,
                                  entry->crc_extra);
  return mav::to_bytes(m);
}

void RawMavlinkCodec::decode(std::span<const uint8_t> bytes, const MessageSink& sink) {
  for (uint8_t b : bytes) {
    mavlink_message_t out{};
    mavlink_status_t out_status{};
    const uint8_t r = mavlink_frame_char_buffer(&rx_msg_, &rx_status_, b, &out, &out_status);
    if (r == MAVLINK_FRAMING_OK) {
      sink(out);
    } else if (r == MAVLINK_FRAMING_BAD_CRC || r == MAVLINK_FRAMING_BAD_SIGNATURE) {
      ++decode_errors_;
    }
  }
}

bool RawMavlinkCodec::can_encode(uint32_t msgid) const { return mavlink_get_msg_entry(msgid) != nullptr; }

}  // namespace rs::comms
