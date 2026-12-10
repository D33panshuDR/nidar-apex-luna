#include "rs/app/console.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <optional>

#include <fmt/format.h>

#include "rs/mavlink/util.hpp"

namespace rs::app::console {
namespace {

std::vector<std::string> split(std::string_view s) {
  std::vector<std::string> out;
  size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
    const size_t start = i;
    while (i < s.size() && !std::isspace(static_cast<unsigned char>(s[i]))) ++i;
    if (i > start) out.emplace_back(s.substr(start, i - start));
  }
  return out;
}

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

std::string upper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return s;
}

std::optional<float> to_float(std::string_view s) {
  float v = 0;
  const auto* end = s.data() + s.size();
  auto [p, ec] = std::from_chars(s.data(), end, v);
  if (ec != std::errc{} || p != end || !std::isfinite(v)) return std::nullopt;
  return v;
}

std::optional<long> to_int(std::string_view s) {
  long v = 0;
  const auto* end = s.data() + s.size();
  auto [p, ec] = std::from_chars(s.data(), end, v);
  if (ec != std::errc{} || p != end) return std::nullopt;
  return v;
}

Error bad(std::string msg) { return make_error(ErrorCode::kInvalidArgument, std::move(msg)); }

Result<uint32_t> message_id(const std::string& name) {
  if (auto id = mav::msg_id(upper(name))) return *id;
  return fail(bad(fmt::format("unknown message '{}' (use the MAVLink name, e.g. ATTITUDE)", name)));
}

bool valid_param_name(const std::string& n) {
  return !n.empty() && n.size() <= 16 &&
         std::all_of(n.begin(), n.end(), [](unsigned char c) { return std::isalnum(c) || c == '_'; });
}

}  // namespace

Result<Command> parse(std::string_view line) {
  if (line.size() > kMaxLine) return fail(bad(fmt::format("line longer than {} characters", kMaxLine)));
  const auto t = split(line);
  if (t.empty()) return fail(bad("empty line; type 'help'"));
  const std::string verb = lower(t[0]);
  const size_t n = t.size() - 1;  // arguments
  Command c;
  auto want = [&](size_t lo, size_t hi, std::string_view usage) -> Status {
    if (n < lo || n > hi) return fail(bad(fmt::format("usage: {}", usage)));
    return ok();
  };

  if (verb == "help" || verb == "?") return c;
  if (verb == "arm" || verb == "disarm") {
    if (auto st = want(0, 1, verb + " [force]"); !st) return fail(st.error());
    if (n == 1 && lower(t[1]) != "force") return fail(bad(fmt::format("usage: {} [force]", verb)));
    c.verb = verb == "arm" ? Verb::kArm : Verb::kDisarm;
    c.force = n == 1;
    return c;
  }
  if (verb == "mode") {
    if (auto st = want(1, 1, "mode <NAME>   e.g. mode GUIDED"); !st) return fail(st.error());
    if (!mav::copter_mode_number(t[1])) return fail(bad(fmt::format("unknown ArduCopter mode '{}'", t[1])));
    c.verb = Verb::kMode;
    c.text = upper(t[1]);
    return c;
  }
  if (verb == "takeoff") {
    if (auto st = want(1, 1, "takeoff <altitude_m>"); !st) return fail(st.error());
    auto alt = to_float(t[1]);
    if (!alt || *alt < 1 || *alt > 1000) return fail(bad("takeoff altitude must be a number of metres, 1 to 1000"));
    c.verb = Verb::kTakeoff;
    c.value = *alt;
    return c;
  }
  if (verb == "hold" || verb == "rtl" || verb == "land") {
    if (auto st = want(0, 0, verb); !st) return fail(st.error());
    c.verb = verb == "rtl" ? Verb::kRtl : verb == "land" ? Verb::kLand : Verb::kHold;
    return c;
  }
  if (verb == "servo") {
    if (auto st = want(2, 2, "servo <channel 1-16> <pwm 800-2200>"); !st) return fail(st.error());
    auto ch = to_int(t[1]);
    auto pwm = to_int(t[2]);
    if (!ch || *ch < 1 || *ch > 16 || !pwm || *pwm < 800 || *pwm > 2200) {
      return fail(bad("usage: servo <channel 1-16> <pwm 800-2200>"));
    }
    c.verb = Verb::kServo;
    c.channel = static_cast<uint8_t>(*ch);
    c.pwm = static_cast<uint16_t>(*pwm);
    return c;
  }
  if (verb == "param") {
    const std::string sub = n >= 1 ? lower(t[1]) : "";
    if (sub == "get" && n == 2) {
      c.verb = Verb::kParamGet;
    } else if (sub == "set" && n == 3) {
      auto v = to_float(t[3]);
      if (!v) return fail(bad(fmt::format("'{}' is not a number", t[3])));
      c.verb = Verb::kParamSet;
      c.value = *v;
    } else {
      return fail(bad("usage: param get <NAME> | param set <NAME> <value>"));
    }
    c.text = upper(t[2]);
    if (!valid_param_name(c.text)) return fail(bad("parameter names are 1-16 letters, digits or _"));
    return c;
  }
  if (verb == "long") {
    if (n < 1 || n > 8) return fail(bad("usage: long <MAV_CMD name or number> [p1 ... p7]"));
    auto cmd = mav::command_by_name(t[1]);
    if (!cmd) return fail(bad(fmt::format("unknown MAV_CMD '{}'", t[1])));
    for (size_t i = 2; i < t.size(); ++i) {
      auto v = to_float(t[i]);
      if (!v) return fail(bad(fmt::format("param {} '{}' is not a number", i - 1, t[i])));
      c.params[i - 2] = *v;
    }
    c.verb = Verb::kLong;
    c.mav_cmd = *cmd;
    return c;
  }
  if (verb == "request") {
    if (auto st = want(1, 1, "request <MESSAGE>   e.g. request AUTOPILOT_VERSION"); !st) return fail(st.error());
    auto id = message_id(t[1]);
    if (!id) return fail(id.error());
    c.verb = Verb::kRequest;
    c.mav_cmd = MAV_CMD_REQUEST_MESSAGE;
    c.msgids = {*id};
    c.params[0] = static_cast<float>(*id);
    return c;
  }
  if (verb == "rate") {
    if (auto st = want(2, 2, "rate <MESSAGE> <hz>   (0 = stop the message)"); !st) return fail(st.error());
    auto id = message_id(t[1]);
    if (!id) return fail(id.error());
    auto hz = to_float(t[2]);
    if (!hz || *hz < 0 || *hz > 50) return fail(bad("rate must be 0 to 50 Hz"));
    c.verb = Verb::kRate;
    c.mav_cmd = MAV_CMD_SET_MESSAGE_INTERVAL;
    c.msgids = {*id};
    c.rate_hz = *hz;
    c.params[0] = static_cast<float>(*id);
    c.params[1] = *hz > 0 ? 1e6F / *hz : -1.0F;  // interval in microseconds; -1 = disable
    return c;
  }
  if (verb == "watch") {
    c.verb = Verb::kWatch;
    for (size_t i = 1; i < t.size(); ++i) {
      const std::string& a = t[i];
      if (a == "--rate" || a == "--for") {
        if (i + 1 >= t.size()) return fail(bad(fmt::format("{} needs a number", a)));
        auto v = to_float(t[++i]);
        if (a == "--rate") {
          if (!v || *v < 0.1F || *v > 50) return fail(bad("--rate must be 0.1 to 50 lines per second per message"));
          c.rate_hz = *v;
        } else {
          if (!v || *v <= 0 || *v > 3600) return fail(bad("--for must be more than 0 and at most 3600 seconds"));
          c.duration_s = *v;
        }
        continue;
      }
      auto id = message_id(a);
      if (!id) return fail(id.error());
      c.msgids.push_back(*id);
    }
    return c;
  }
  return fail(bad(fmt::format("unknown command '{}'; type 'help'", t[0])));
}

std::string help_text() {
  return R"(Commands for the selected drone (one per line, words not case-sensitive):
  arm [force] | disarm [force]       arm or disarm (force skips the autopilot's checks)
  mode <NAME>                        ArduCopter mode, e.g. GUIDED, LOITER, RTL, LAND, BRAKE
  takeoff <altitude_m>               GUIDED, arm and take off, checked against the fence ceiling
  hold | rtl | land                  brake and hold, return to launch, land here
  servo <channel> <pwm>              set a servo output (channel 1-16, pwm 800-2200)
  param get <NAME>                   read a parameter
  param set <NAME> <value>           write a parameter (verified by reading it back)
  long <MAV_CMD> [p1 ... p7]         send any COMMAND_LONG by name or number, show the COMMAND_ACK   [dev]
  request <MESSAGE>                  ask for one message now (MAV_CMD_REQUEST_MESSAGE)               [dev]
  rate <MESSAGE> <hz>                set a message's stream rate, 0 stops it                        [dev]
  watch [MESSAGE ...] [--rate N] [--for S]
                                     print incoming messages (all types if none named), at most
                                     N lines per second per type (default 2), for S seconds or
                                     until stopped
  help                               this text
[dev] = only with a profile that enables the developer service (dev, sitl). Every command is audited.)";
}

}  // namespace rs::app::console
