#include <gtest/gtest.h>

#include <filesystem>

#include "rs/app/param_file.hpp"
#include "rs/common/text_file.hpp"

namespace rs::app {

TEST(ParamFile, ReadsMissionPlannerAndMavproxyLines) {
  const auto r = parse_params("\xEF\xBB\xBF#NOTE: 14-12-2026\r\nRTL_ALT,1500\r\nATC_RAT_RLL_P 0.135000 # tuned\n\n  FENCE_ENABLE\t1\nBARO1_GND_PRESS,-1e-3");
  ASSERT_TRUE(r) << r.error().describe();
  EXPECT_EQ(*r, (ParamValues{{"RTL_ALT", 1500.f}, {"ATC_RAT_RLL_P", 0.135f}, {"FENCE_ENABLE", 1.f}, {"BARO1_GND_PRESS", -0.001f}}));
}

TEST(ParamFile, NamesTheBadLine) {
  EXPECT_NE(parse_params("RTL_ALT,1500\nRTL_ALT\n").error().message.find("line 2"), std::string::npos);
  for (const auto* bad : {"RTL_ALT,abc", "RTL_ALT,1x", "RTL_ALT,nan", "RTL_ALT,1,2", "rtl,1", "SEVENTEEN_LETTERS,1", "", "# only\n"}) {
    EXPECT_FALSE(parse_params(bad)) << bad;
  }
}

TEST(ParamFile, WrittenValuesReadBackExactly) {
  const ParamValues v{{"A", 0.1f}, {"B", 1e-7f}, {"C", 16777215.f}, {"D", -3.f}};
  EXPECT_EQ(*parse_params(format_params(v, "S1")), v);
}

TEST(ParamFile, DiffListsChangedAndMissingAndMarksUnitParameters) {
  const ParamValues now{{"RTL_ALT", 1500}, {"WPNAV_SPEED", 500}, {"COMPASS_OFS_X", 12}, {"ANGLE_MAX", 3000}};
  const ParamValues want{{"RTL_ALT", 2000}, {"WPNAV_SPEED", 500.001f}, {"COMPASS_OFS_X", 40}, {"NEW_ONE", 1}};

  const auto d = diff_params(now, want);

  ASSERT_EQ(d.size(), 3u);
  EXPECT_EQ(d[0].name, "COMPASS_OFS_X");
  EXPECT_TRUE(d[0].unit_specific);
  EXPECT_EQ(d[1].name, "NEW_ONE");
  EXPECT_FALSE(d[1].current);
  EXPECT_EQ(d[2].name, "RTL_ALT");
  EXPECT_FLOAT_EQ(*d[2].current, 1500);
  EXPECT_FALSE(d[2].unit_specific);
}

TEST(ParamFile, UnitParameters) {
  for (const auto* n : {"MAV_SYSID", "SYSID_MYGCS", "INS_ACC2OFFS_X", "INS_GYR_ID", "BARO1_GND_PRESS", "BATT_VOLT_MULT", "RC12_TRIM", "STAT_RUNTIME"}) {
    EXPECT_TRUE(is_unit_param(n)) << n;
  }
  for (const auto* n : {"RTL_ALT", "INS_GYRO_FILTER", "BATT_LOW_VOLT", "RC7_OPTION", "COMPASS_USE", "RCMAP_ROLL"}) EXPECT_FALSE(is_unit_param(n)) << n;
}

TEST(ParamFile, PresetNamesCannotLeaveTheDirectory) {
  EXPECT_TRUE(validate_preset_name("scout-good_2"));
  for (const auto* n : {"", "../fleet", "a/b", "a.b", "a b"}) EXPECT_FALSE(validate_preset_name(n)) << n;

  const auto dir = std::filesystem::temp_directory_path() / "rs_preset_test";
  std::filesystem::remove_all(dir);
  EXPECT_TRUE(list_presets(dir).empty());
  std::filesystem::create_directories(dir / "params");
  ASSERT_TRUE(write_text_file(preset_path(dir, "b"), "X,1\n"));
  ASSERT_TRUE(write_text_file(preset_path(dir, "a"), "X,1\n"));
  ASSERT_TRUE(write_text_file(dir / "params" / "notes.txt", "x"));
  EXPECT_EQ(list_presets(dir), (std::vector<std::string>{"a", "b"}));
  std::filesystem::remove_all(dir);
}

}  // namespace rs::app
