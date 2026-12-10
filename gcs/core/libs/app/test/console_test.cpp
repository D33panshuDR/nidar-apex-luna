// Console grammar: every verb, its validation, and the dev-only flag.
#include <gtest/gtest.h>

#include "rs/app/console.hpp"
#include "rs/mavlink/mavlink.hpp"

namespace rs::app::console {

Command ok_parse(std::string_view line) {
  auto c = parse(line);
  EXPECT_TRUE(c) << line << ": " << (c ? "" : c.error().describe());
  return c ? *c : Command{};
}

std::string error_of(std::string_view line) {
  auto c = parse(line);
  EXPECT_FALSE(c) << line << " should be rejected";
  return c ? "" : c.error().message;
}

TEST(ConsoleParse, VerbsAreCaseInsensitiveAndSpacesAreFree) {
  auto c = ok_parse("  ARM   force ");

  EXPECT_EQ(c.verb, Verb::kArm);
  EXPECT_TRUE(c.force);
}

TEST(ConsoleParse, ModeIsUpperCasedAndChecked) {
  EXPECT_EQ(ok_parse("mode guided").text, "GUIDED");
  EXPECT_NE(error_of("mode warp").find("unknown ArduCopter mode"), std::string::npos);
}

TEST(ConsoleParse, TakeoffNeedsASaneAltitude) {
  EXPECT_FLOAT_EQ(ok_parse("takeoff 12.5").value, 12.5F);
  EXPECT_FALSE(parse("takeoff 0"));
  EXPECT_FALSE(parse("takeoff nan"));
  EXPECT_FALSE(parse("takeoff 10m"));
}

TEST(ConsoleParse, SimpleMovesTakeNoArguments) {
  EXPECT_EQ(ok_parse("rtl").verb, Verb::kRtl);
  EXPECT_EQ(ok_parse("land").verb, Verb::kLand);
  EXPECT_EQ(ok_parse("hold").verb, Verb::kHold);
  EXPECT_FALSE(parse("rtl now"));
}

TEST(ConsoleParse, ServoChecksChannelAndPwmRanges) {
  auto c = ok_parse("servo 9 1900");

  EXPECT_EQ(c.channel, 9);
  EXPECT_EQ(c.pwm, 1900);
  EXPECT_FALSE(parse("servo 17 1500"));
  EXPECT_FALSE(parse("servo 9 2500"));
}

TEST(ConsoleParse, ParamGetAndSet) {
  auto g = ok_parse("param get wpnav_speed");
  auto s = ok_parse("param set WPNAV_SPEED 750");

  EXPECT_EQ(g.verb, Verb::kParamGet);
  EXPECT_EQ(g.text, "WPNAV_SPEED");
  EXPECT_EQ(s.verb, Verb::kParamSet);
  EXPECT_FLOAT_EQ(s.value, 750.0F);
}

TEST(ConsoleParse, ParamNamesAreValidated) {
  EXPECT_FALSE(parse("param get SEVENTEEN_CHARS_XX"));
  EXPECT_FALSE(parse("param get A;B"));
  EXPECT_FALSE(parse("param set X abc"));
  EXPECT_FALSE(parse("param list"));
}

TEST(ConsoleParse, LongTakesANameOrNumberAndUpToSevenParams) {
  auto c = ok_parse("long do_set_servo 9 1900");

  EXPECT_EQ(c.verb, Verb::kLong);
  EXPECT_EQ(c.mav_cmd, MAV_CMD_DO_SET_SERVO);
  EXPECT_FLOAT_EQ(c.params[0], 9.0F);
  EXPECT_FLOAT_EQ(c.params[1], 1900.0F);
  EXPECT_TRUE(c.raw());
  EXPECT_EQ(ok_parse("long 400 1").mav_cmd, 400);
  EXPECT_FALSE(parse("long 400 1 2 3 4 5 6 7 8"));
  EXPECT_FALSE(parse("long NO_SUCH_CMD"));
}

TEST(ConsoleParse, RequestAndRateBuildTheirMavCmd) {
  auto r = ok_parse("request autopilot_version");
  auto s = ok_parse("rate ATTITUDE 4");
  auto off = ok_parse("rate ATTITUDE 0");

  EXPECT_EQ(r.mav_cmd, MAV_CMD_REQUEST_MESSAGE);
  EXPECT_FLOAT_EQ(r.params[0], static_cast<float>(MAVLINK_MSG_ID_AUTOPILOT_VERSION));
  EXPECT_EQ(s.mav_cmd, MAV_CMD_SET_MESSAGE_INTERVAL);
  EXPECT_FLOAT_EQ(s.params[1], 250000.0F);
  EXPECT_FLOAT_EQ(off.params[1], -1.0F);
  EXPECT_TRUE(r.raw() && s.raw());
}

TEST(ConsoleParse, WatchTakesMessagesRateAndDuration) {
  auto all = ok_parse("watch");
  auto some = ok_parse("watch heartbeat statustext --rate 5 --for 10");

  EXPECT_TRUE(all.msgids.empty());
  EXPECT_FALSE(all.raw());
  EXPECT_EQ(some.msgids, (std::vector<uint32_t>{MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_MSG_ID_STATUSTEXT}));
  EXPECT_FLOAT_EQ(some.rate_hz, 5.0F);
  EXPECT_FLOAT_EQ(some.duration_s, 10.0F);
}

TEST(ConsoleParse, WatchRejectsUnknownMessagesAndBadOptions) {
  EXPECT_NE(error_of("watch NOT_A_MESSAGE").find("unknown message"), std::string::npos);
  EXPECT_FALSE(parse("watch --rate"));
  EXPECT_FALSE(parse("watch --for 0"));
  EXPECT_FALSE(parse("watch --rate 100"));
}

TEST(ConsoleParse, EmptyUnknownAndOverlongLinesAreRejected) {
  EXPECT_FALSE(parse("   "));
  EXPECT_NE(error_of("fly away").find("unknown command"), std::string::npos);
  EXPECT_FALSE(parse(std::string(kMaxLine + 1, 'x')));
}

TEST(ConsoleParse, HelpListsEveryVerb) {
  const auto h = help_text();

  EXPECT_NE(h.find("arm [force]"), std::string::npos);
  EXPECT_NE(h.find("mode <NAME>"), std::string::npos);
  EXPECT_NE(h.find("takeoff <altitude_m>"), std::string::npos);
  EXPECT_NE(h.find("servo <channel> <pwm>"), std::string::npos);
  EXPECT_NE(h.find("param get <NAME>"), std::string::npos);
  EXPECT_NE(h.find("param set <NAME> <value>"), std::string::npos);
  EXPECT_NE(h.find("long <MAV_CMD>"), std::string::npos);
  EXPECT_NE(h.find("request <MESSAGE>"), std::string::npos);
  EXPECT_NE(h.find("rate <MESSAGE> <hz>"), std::string::npos);
  EXPECT_NE(h.find("watch [MESSAGE ...]"), std::string::npos);
}

}  // namespace rs::app::console
