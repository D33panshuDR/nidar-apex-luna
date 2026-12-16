#include <fstream>
#include <random>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "rs/lora/frames.hpp"

namespace rs::lora {
namespace {

using namespace std::chrono_literals;

nlohmann::json vectors() {
  std::ifstream f(RS_LORA_VECTORS);
  return nlohmann::json::parse(f);
}

std::vector<uint8_t> unhex(const std::string& s) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i + 1 < s.size(); i += 2) out.push_back(static_cast<uint8_t>(std::stoi(s.substr(i, 2), nullptr, 16)));
  return out;
}

template <class T>
std::optional<T> opt(const nlohmann::json& v) {
  return v.is_null() ? std::nullopt : std::optional<T>(v.get<T>());
}

Cmd cmd_named(const std::string& s) {
  static const std::map<std::string, Cmd> m{{"RTL", Cmd::kRtl}, {"HOLD", Cmd::kHold}, {"LAND", Cmd::kLand}, {"RESUME", Cmd::kResume},
                                               {"GOTO", Cmd::kGoto}};
  return m.at(s);
}

Frame frame_from(const nlohmann::json& v) {
  const std::string t = v["type"];
  if (t == "BEACON") return Beacon{v["seq"], v["app_ok"], v["slot_ms"], v["window_ms"], v["n_slots"]};
  if (t == "CMD") return Command{v["seq"], v["target"], cmd_named(v["cmd"]), v["cmd_id"]};
  if (t == "GOTO") return Goto{v["seq"], v["target"], v["cmd_id"], v["east_m"], v["north_m"], v["alt_m"]};
  if (t == "TASK") {
    return Task{v["seq"], v["target"], v["abort"], v["task_id"], v["target_id"], v["east_m"], v["north_m"], v["drop_alt_m"], v["expiry_s"]};
  }
  if (t == "TARGET_ACK") return TargetAck{v["seq"], v["target"], v["report_seq"], v["target_id"], v["ack_state"], v["reason"]};
  const DroneState s{v["sysid"], v["seq"], v["flags"], v["mode"]};
  if (t == "STATUS_POS") return StatusPos{s, opt<uint8_t>(v["battery_pct"]), opt<double>(v["east_m"]), opt<double>(v["north_m"])};
  if (t == "STATUS_AUX") {
    return StatusAux{s, opt<uint8_t>(v["battery_pct"]), opt<double>(v["alt_m"]), v["gps_fix"], opt<double>(v["hdop"]), v["phase"], v["kits"]};
  }
  if (t == "ACK") {
    static const std::map<std::string, CmdResult> r{{"OK", CmdResult::kOk}, {"FAILED", CmdResult::kFailed},
                                                    {"UNSUPPORTED", CmdResult::kUnsupported}, {"NO_FC", CmdResult::kNoFc}};
    return Ack{s, cmd_named(v["cmd"]), r.at(v["result"]), v["cmd_id"]};
  }
  if (t == "TASK_STATUS") return TaskStatus{s, v["task_id"], v["phase"], v["reason"], v["kits"]};
  if (t == "REPORT") {
    return Report{s, v["report_seq"], v["track_id"], v["east_m"], v["north_m"], v["sigma_m"], v["confidence"], v["n_obs"],
                  v["multiplicity"], v["age_s"]};
  }
  return Alert{s, v["code"], v["arg"]};
}

std::string VectorName(const ::testing::TestParamInfo<nlohmann::json>& p) { return p.param["name"].get<std::string>(); }

class SharedVector : public ::testing::TestWithParam<nlohmann::json> {};

TEST_P(SharedVector, EncodesToTheSharedBytes) {
  const auto key = unhex(vectors()["key"]);
  const auto body = encode(frame_from(GetParam()));
  ASSERT_TRUE(body);

  const auto sealed = seal(key, *body);

  ASSERT_TRUE(sealed);
  EXPECT_EQ(*sealed, unhex(GetParam()["sealed"]));
}

TEST_P(SharedVector, DecodesToTheSharedFields) {
  const auto key = unhex(vectors()["key"]);

  const auto body = open_sealed(key, unhex(GetParam()["sealed"]));

  ASSERT_TRUE(body);
  const auto f = decode(*body);
  ASSERT_TRUE(f);
  EXPECT_EQ(*f, frame_from(GetParam()));
}

INSTANTIATE_TEST_SUITE_P(Vectors, SharedVector, ::testing::ValuesIn(vectors()["frames"].get<std::vector<nlohmann::json>>()),
                         VectorName);

class InvalidVector : public ::testing::TestWithParam<nlohmann::json> {};

TEST_P(InvalidVector, IsRejected) {
  const auto key = unhex(vectors()["key"]);

  const auto body = open_sealed(key, unhex(GetParam()["sealed"]));
  const bool decoded = body && decode(*body).has_value();

  EXPECT_FALSE(decoded);
}

INSTANTIATE_TEST_SUITE_P(Vectors, InvalidVector, ::testing::ValuesIn(vectors()["invalid"].get<std::vector<nlohmann::json>>()),
                         VectorName);

TEST(Frames, RandomBytesNeverCrashTheDecoder) {
  std::mt19937 rng(7);
  std::uniform_int_distribution<int> byte(0, 255);
  std::uniform_int_distribution<size_t> len(0, 20);
  size_t decoded = 0;
  for (int i = 0; i < 100000; ++i) {
    std::vector<uint8_t> b(len(rng));
    for (auto& x : b) x = static_cast<uint8_t>(byte(rng));
    decoded += decode(b).has_value() ? 1 : 0;
  }
  EXPECT_GT(decoded, 0U);  // the generator does hit valid frames, so the parser paths were exercised
}

TEST(Frames, BodyLongerThanSixteenBytesCannotBeSealed) {
  const std::vector<uint8_t> key(16, 1);
  const std::vector<uint8_t> body(17, 0);

  EXPECT_FALSE(seal(key, body));
}

class OutOfRange : public ::testing::TestWithParam<std::pair<const char*, Frame>> {};

TEST_P(OutOfRange, IsRefused) { EXPECT_FALSE(encode(GetParam().second)); }

INSTANTIATE_TEST_SUITE_P(
    Frames, OutOfRange,
    ::testing::Values(std::pair<const char*, Frame>{"goto_east", Goto{1, 11, 1, 3276.8, 0, 10}},
                      std::pair<const char*, Frame>{"goto_north", Goto{1, 11, 1, 0, -3300, 10}},
                      std::pair<const char*, Frame>{"goto_alt", Goto{1, 11, 1, 0, 0, -1}},
                      std::pair<const char*, Frame>{"task_drop_alt", Task{1, 12, false, 1, 1, 0, 0, 7000, 0}},
                      std::pair<const char*, Frame>{"report_east", Report{{1, 1, 0, 4}, 1, 1, 5000, 0, 1, 50, 1, 1, 0}},
                      std::pair<const char*, Frame>{"cmd_goto", Command{1, 11, Cmd::kGoto, 1}}),
    [](const ::testing::TestParamInfo<std::pair<const char*, Frame>>& p) { return std::string(p.param.first); });

TEST(Frames, BeaconSlotAbove2550MsIsRefused) {
  EXPECT_FALSE(encode(Beacon{1, true, 2560, 500, 4}));
}

TEST(Frames, KeyNeedsSixteenHexBytes) {
  EXPECT_TRUE(parse_key(" 00112233445566778899aabbccddeeff\n"));
  EXPECT_FALSE(parse_key("00112233445566778899aabbccddee"));
  EXPECT_FALSE(parse_key("zz112233445566778899aabbccddeeff"));
  EXPECT_FALSE(parse_key(""));
}

TEST(SeqWindow, AcceptsUpTo127AheadAndRejectsTheRest) {
  const TimePoint t{};
  SeqWindow w;
  ASSERT_TRUE(w.accept(10, t));

  EXPECT_TRUE(w.accept(137, t + 1s));   // +127
  EXPECT_FALSE(w.accept(137, t + 2s));  // duplicate
  EXPECT_FALSE(w.accept(136, t + 2s));  // behind
  EXPECT_EQ(w.rejected(), 2U);
}

TEST(SeqWindow, WrapsAt256) {
  const TimePoint t{};
  SeqWindow w;
  ASSERT_TRUE(w.accept(250, t));

  EXPECT_TRUE(w.accept(3, t + 1s));
}

TEST(SeqWindow, ResyncsAfterSilence) {
  const TimePoint t{};
  SeqWindow w(10s);
  ASSERT_TRUE(w.accept(100, t));

  EXPECT_FALSE(w.accept(5, t + 9s));
  EXPECT_TRUE(w.accept(5, t + 20s));
}

}  // namespace
}  // namespace rs::lora
