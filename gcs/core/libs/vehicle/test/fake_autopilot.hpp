#pragma once
// Test doubles: FakePipeline (ICommsPipeline in memory) + FakeArduCopter (scriptable autopilot behind it).

#include <cstring>
#include <map>
#include <set>
#include <memory>
#include <vector>

#include "rs/comms/pipeline.hpp"
#include "rs/mavlink/util.hpp"

namespace rs::vehicle::test {

using namespace std::chrono_literals;

class FakeArduCopter;

class FakePipeline final : public comms::ICommsPipeline {
 public:
  explicit FakePipeline(IScheduler& s) : sched(s) {}
  Result<comms::MsgHandle> send(comms::PeerId to, const mavlink_message_t& msg, const comms::SendOptions& o) override;
  comms::Subscription subscribe(comms::MessageFilter f, MessageHandler h) override {
    const uint64_t id = next++;
    subs.emplace(id, std::make_pair(std::move(f), std::move(h)));
    return comms::Subscription([this, id] { subs.erase(id); });
  }
  comms::Subscription on_delivery(DeliveryHandler) override { return {}; }
  comms::Subscription on_link_state(LinkHandler) override { return {}; }
  comms::CompositeLinkState link_state(comms::PeerId) const override { return state; }
  comms::LinkReport link_report(comms::PeerId) const override { return {state, {}}; }
  std::chrono::milliseconds expected_rtt(comms::PeerId, comms::MessageClass) const override { return 50ms; }
  bool can_route(comms::PeerId, comms::MessageClass c) const override {
    return state != comms::CompositeLinkState::kNoLink || c <= comms::MessageClass::kStatus;
  }
  void deliver(const mavlink_message_t& m) {
    comms::InboundMessage in{{m.sysid}, comms::Transport::kIp, m, sched.now(), {}};
    auto copy = subs;
    for (auto& [id, s] : copy) {
      if (subs.contains(id) && s.first.matches(m)) s.second(in);
    }
  }
  std::vector<mavlink_message_t> sent_of(uint32_t msgid) const {
    std::vector<mavlink_message_t> r;
    for (const auto& m : sent) if (m.msgid == msgid) r.push_back(m);
    return r;
  }
  std::vector<uint16_t> commands_sent() const {
    std::vector<uint16_t> r;
    for (const auto& m : sent_of(MAVLINK_MSG_ID_COMMAND_LONG)) r.push_back(mavlink_msg_command_long_get_command(&m));
    return r;
  }

  IScheduler& sched;
  std::map<uint64_t, std::pair<comms::MessageFilter, MessageHandler>> subs;
  uint64_t next{1};
  std::vector<mavlink_message_t> sent;
  comms::CompositeLinkState state{comms::CompositeLinkState::kIpHealthy};
  FakeArduCopter* autopilot{nullptr};
  bool fail_sends{false};
};

// Minimal ArduCopter behaviour: modes, arming, takeoff, servo, params; knobs for failure injection.
class FakeArduCopter {
 public:
  FakeArduCopter(FakePipeline& p, uint8_t id) : pipe(p), sysid(id) { p.autopilot = this; }

  void heartbeat() {
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(sysid, 1, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA,
                               static_cast<uint8_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0)),
                               mode, armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
    pipe.deliver(m);
  }
  void position(float rel_alt_m, uint32_t boot_ms = 20000) {
    mavlink_message_t m;
    mavlink_msg_global_position_int_pack(sysid, 1, &m, boot_ms, -353632620, 1491652370, 584000 + static_cast<int32_t>(rel_alt_m * 1000),
                                         static_cast<int32_t>(rel_alt_m * 1000), 0, 0, 0, 0);
    pipe.deliver(m);
  }

  void on_command(const mavlink_message_t& msg) {
    mavlink_command_long_t c;
    mavlink_msg_command_long_decode(&msg, &c);
    received.push_back(c.command);
    if (drop_acks > 0) {
      --drop_acks;
      return;
    }
    uint8_t result = MAV_RESULT_ACCEPTED;
    if (auto it = scripted.find(c.command); it != scripted.end() && !it->second.empty()) {
      result = it->second.front();
      it->second.erase(it->second.begin());
    } else {
      switch (c.command) {
        case MAV_CMD_COMPONENT_ARM_DISARM:
          if (c.param1 > 0.5f) {
            if (!arm_ok && c.param2 != 21196.f) result = MAV_RESULT_FAILED;
            else armed = true;
          } else {
            armed = false;
          }
          break;
        case MAV_CMD_DO_SET_MODE:
          if (!ignore_mode_change) mode = static_cast<uint32_t>(c.param2);
          break;
        case MAV_CMD_NAV_TAKEOFF:
          if (!armed || mode != 4) result = MAV_RESULT_FAILED;
          else target_alt = c.param7;
          break;
        default: break;
      }
    }
    // ArduPilot reports state changes in its next heartbeat; emulate it right after the ACK.
    if (result == MAV_RESULT_ACCEPTED && !(c.command == MAV_CMD_DO_SET_MODE && ignore_mode_change)) heartbeat_after_ack = true;
    ack(c.command, result);
  }
  void ack(uint16_t cmd, uint8_t result) {
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(sysid, 1, &m, cmd, result, 0, 0, 255, 190);
    const bool hb = heartbeat_after_ack;
    heartbeat_after_ack = false;
    pipe.sched.schedule_after(ack_latency, [this, m, hb] {
      pipe.deliver(m);
      if (hb) heartbeat();
    });
  }
  void on_param(const mavlink_message_t& msg) {
    std::string name;
    float value = 0;
    if (msg.msgid == MAVLINK_MSG_ID_PARAM_SET) {
      mavlink_param_set_t ps;
      mavlink_msg_param_set_decode(&msg, &ps);
      name.assign(ps.param_id, strnlen(ps.param_id, 16));
      if (!read_only.contains(name)) params[name] = ps.param_value;
    } else {
      mavlink_param_request_read_t pr;
      mavlink_msg_param_request_read_decode(&msg, &pr);
      if (pr.param_index >= 0) {
        if (drop_params > 0) --drop_params;
        else send_indexed(static_cast<size_t>(pr.param_index));
        return;
      }
      name.assign(pr.param_id, strnlen(pr.param_id, 16));
    }
    if (!params.contains(name) || drop_params > 0) {
      if (drop_params > 0) --drop_params;
      return;
    }
    value = params[name];
    mavlink_message_t m;
    char id[16] = {};
    std::memcpy(id, name.data(), std::min<size_t>(16, name.size()));
    mavlink_msg_param_value_pack(sysid, 1, &m, id, value, MAV_PARAM_TYPE_REAL32, static_cast<uint16_t>(params.size()), 0xffff);
    pipe.sched.schedule_after(ack_latency, [this, m] { pipe.deliver(m); });
  }
  void send_indexed(size_t index) {
    if (index >= params.size()) return;
    const auto& [name, value] = *std::next(params.begin(), static_cast<std::ptrdiff_t>(index));
    mavlink_message_t m;
    char id[16] = {};
    std::memcpy(id, name.data(), std::min<size_t>(16, name.size()));
    mavlink_msg_param_value_pack(sysid, 1, &m, id, value, MAV_PARAM_TYPE_REAL32, static_cast<uint16_t>(params.size()),
                                 static_cast<uint16_t>(index));
    pipe.sched.schedule_after(ack_latency, [this, m] { pipe.deliver(m); });
  }
  void on_param_list() {
    if (drop_lists > 0) {
      --drop_lists;
      return;
    }
    for (size_t i = 0; i < params.size(); ++i) {
      if (!lose_from_list.contains(i)) send_indexed(i);
    }
  }

  FakePipeline& pipe;
  uint8_t sysid;
  uint32_t mode{0};  // STABILIZE
  bool armed{false};
  bool arm_ok{true};
  bool ignore_mode_change{false};
  bool heartbeat_after_ack{false};
  int drop_acks{0};
  int drop_params{0};
  int drop_lists{0};                  // ignore this many PARAM_REQUEST_LIST
  std::set<size_t> lose_from_list;    // indices lost on the way when the list is streamed
  float target_alt{0};
  Duration ack_latency{30ms};
  std::map<uint16_t, std::vector<uint8_t>> scripted;  // command -> results to return (in order)
  std::vector<uint16_t> received;
  std::map<std::string, float> params{{"FS_GCS_ENABLE", 1}, {"RTL_ALT", 1500}, {"STAT_RUNTIME", 100}};
  std::set<std::string> read_only{"STAT_RUNTIME"};
};

inline Result<comms::MsgHandle> FakePipeline::send(comms::PeerId, const mavlink_message_t& msg, const comms::SendOptions& o) {
  if (state == comms::CompositeLinkState::kNoLink && o.cls == comms::MessageClass::kConfig)
    return fail(ErrorCode::kNoRoute, "no route");
  if (fail_sends) return fail(ErrorCode::kLinkDown, "fake send failure");
  sent.push_back(msg);
  if (autopilot && state != comms::CompositeLinkState::kNoLink) {
    if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) autopilot->on_command(msg);
    if (msg.msgid == MAVLINK_MSG_ID_COMMAND_INT) {
      mavlink_message_t same;  // acknowledged the same way
      mavlink_msg_command_long_pack(msg.sysid, msg.compid, &same, 11, 1, mavlink_msg_command_int_get_command(&msg), 0, 0, 0, 0, 0, 0, 0, 0);
      autopilot->on_command(same);
    }
    if (msg.msgid == MAVLINK_MSG_ID_PARAM_SET || msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) autopilot->on_param(msg);
    if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) autopilot->on_param_list();
  }
  return sent.size();
}

}  // namespace rs::vehicle::test
