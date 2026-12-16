#include <gtest/gtest.h>

#include <cmath>
#include <fstream>

#include "rs/common/config.hpp"
#include "rs/common/text_file.hpp"

namespace rs {
namespace fs = std::filesystem;

TEST(Config, RepositoryConfigLoadsForEveryProfile) {
  for (const char* p : {"dev", "sitl", "competition"}) {
    auto cfg = load_config(RS_CONFIG_DIR, p);
    ASSERT_TRUE(cfg.has_value()) << cfg.error().describe();
    EXPECT_EQ(cfg->fleet.vehicles.size(), 7u);
    EXPECT_EQ(cfg->profile.name, p);
  }
  auto cfg = load_config(RS_CONFIG_DIR, "competition");
  EXPECT_FALSE(cfg->profile.dev_service);
  EXPECT_TRUE(cfg->profile.interventions_need_confirm);
  ASSERT_NE(cfg->fleet.find("D3"), nullptr);
  EXPECT_EQ(cfg->fleet.find("13")->callsign, "D3");
  EXPECT_EQ(cfg->fleet.find("D3")->kits.size(), 2u);
}

class BadFleet : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("rs_cfg_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
                                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::create_directories(dir_ / "profiles");
    fs::copy_file(fs::path(RS_CONFIG_DIR) / "policy.yaml", dir_ / "policy.yaml", fs::copy_options::overwrite_existing);
    fs::copy_file(fs::path(RS_CONFIG_DIR) / "profiles" / "dev.yaml", dir_ / "profiles" / "dev.yaml",
                  fs::copy_options::overwrite_existing);
  }
  void TearDown() override { fs::remove_all(dir_); }
  void write_fleet(const std::string& s) { std::ofstream(dir_ / "fleet.yaml") << s; }
  fs::path dir_;
};

TEST_F(BadFleet, ReportsAllErrorsAtOnce) {
  write_fleet(R"(
mission_origin: {lat: -35.0, lon: 149.0}
pad: {center: {lat: -35.0, lon: 149.0}, cell_m: 1.22}
vehicles:
  - {callsign: A, sysid: 1, role: scout, udp_port: 14551, band_m: 30, pad_cell: [0, 1]}
  - {callsign: A, sysid: 1, role: bogus, udp_port: 14551, band_m: 30, pad_cell: [0, 1]}
  - {callsign: D1, sysid: 11, role: delivery, udp_port: 80, band_m: 1, pad_cell: [5, 0],
     kits: [{slot: 0, servo_channel: 30, release_pwm: 3000}]}
)");
  auto cfg = load_config(dir_, "dev");
  ASSERT_FALSE(cfg.has_value());
  const std::string m = cfg.error().message;
  EXPECT_EQ(cfg.error().code, ErrorCode::kConfig);
  for (const char* expected : {"duplicate sysid 1", "duplicate callsign A", "unknown role 'bogus'", "duplicate port",
                               "cell used twice", "udp_port: must be 1024..65535", "band_m", "pad_cell: must be in 0..2",
                               "servo_channel", "PWM"}) {
    EXPECT_NE(m.find(expected), std::string::npos) << "missing: " << expected << "\n" << m;
  }
}

TEST_F(BadFleet, MissingFileIsReported) {
  auto cfg = load_config(dir_, "nope");
  ASSERT_FALSE(cfg.has_value());
  EXPECT_NE(cfg.error().message.find("fleet.yaml: cannot open file"), std::string::npos);
  EXPECT_NE(cfg.error().message.find("nope.yaml: cannot open file"), std::string::npos);
}

// The repository config with the `lora:` section of policy.yaml edited.
class LoraPolicyFile : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("rs_lora_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
                                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::create_directories(dir_);
    fs::copy(RS_CONFIG_DIR, dir_, fs::copy_options::recursive | fs::copy_options::overwrite_existing);
  }
  void TearDown() override { fs::remove_all(dir_); }
  // Replaces `from` (one line of the lora section) with `to`.
  void edit(const std::string& from, const std::string& to) {
    std::ifstream in(dir_ / "policy.yaml");
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto at = text.find(from);
    ASSERT_NE(at, std::string::npos) << from;
    text.replace(at, from.size(), to);
    std::ofstream(dir_ / "policy.yaml") << text;
  }
  fs::path dir_;
};

TEST_F(LoraPolicyFile, RepositoryDefaultsAreOffWithTheDocumentedTiming) {
  auto cfg = load_config(dir_, "dev");

  ASSERT_TRUE(cfg.has_value()) << cfg.error().describe();
  EXPECT_FALSE(cfg->policy.lora.enabled);
  EXPECT_EQ(cfg->policy.lora.key_env, "RS_LORA_KEY");
  EXPECT_EQ(cfg->policy.lora.slot_ms, 400);
  EXPECT_EQ(cfg->policy.lora.window_ms, 1200);
  EXPECT_DOUBLE_EQ(cfg->policy.comms.lora_link_down_after_s, 12.0);
  EXPECT_DOUBLE_EQ(cfg->policy.health.vehicle_lost_lora_s, 12.0);
}

TEST_F(LoraPolicyFile, ModuleSettingsAreRead) {
  edit("  module: {}", "  module: {data_rate: \"2\", channel: \"5\"}");

  auto cfg = load_config(dir_, "dev");

  ASSERT_TRUE(cfg.has_value()) << cfg.error().describe();
  EXPECT_EQ(cfg->policy.lora.module, (std::map<std::string, std::string>{{"channel", "5"}, {"data_rate", "2"}}));
}

class LoraOwnedSetting : public LoraPolicyFile, public ::testing::WithParamInterface<const char*> {};

TEST_P(LoraOwnedSetting, IsRefused) {
  edit("  module: {}", std::string("  module: {") + GetParam() + ": \"1\"}");

  auto cfg = load_config(dir_, "dev");

  ASSERT_FALSE(cfg.has_value());
  EXPECT_NE(cfg.error().message.find("set by rs_core"), std::string::npos) << cfg.error().message;
}

INSTANTIATE_TEST_SUITE_P(RoleConfirmBaudAndAliases, LoraOwnedSetting,
                         ::testing::Values("role", "Mode", "connection_type", "confirm", "ack", "baud", "baud_rate"));

TEST_F(LoraPolicyFile, EnabledWithoutDeviceIsRefused) {
  edit("  enabled: false\n  device: /dev/ttyUSB0", "  enabled: true\n  device: \"\"");

  auto cfg = load_config(dir_, "dev");

  ASSERT_FALSE(cfg.has_value());
  EXPECT_NE(cfg.error().message.find("lora.device"), std::string::npos) << cfg.error().message;
}

TEST_F(LoraPolicyFile, SlotOutsideTheBeaconRangeIsRefused) {
  edit("  slot_ms: 400", "  slot_ms: 2600");

  auto cfg = load_config(dir_, "dev");

  ASSERT_FALSE(cfg.has_value());
  EXPECT_NE(cfg.error().message.find("lora.slot_ms"), std::string::npos) << cfg.error().message;
}

namespace {
GeofencePolicy field() { return {{{{23.2910, 77.2730}, {23.2910, 77.2750}, {23.2930, 77.2750}}}, 45.5}; }
}  // namespace

TEST(Geofence, ReplaceKeepsEverythingElseOfTheFile) {
  const std::string before = "# tuned by hand\nhealth: {min_sats: 6}  # keep\n\n";
  const std::string after = "\n# about deconfliction\ndeconfliction:\n  min_vertical_m: 3.0\n";

  const auto out = replace_geofence(before + "geofence:\n  max_alt_m: 60.0\n  # old field\n  polygon:\n    - {lat: -35, lon: 149}\n\n"
                                             "    - {lat: -35, lon: 150}\n    - {lat: -36, lon: 150}\n" + after, field());

  ASSERT_TRUE(out) << out.error().describe();
  EXPECT_TRUE(out->starts_with(before + "geofence:\n  max_alt_m: 45.5\n"));
  EXPECT_TRUE(out->ends_with("- {lat: 23.2930000, lon: 77.2750000}\n" + after));
  EXPECT_EQ(out->find("-35"), std::string::npos);
}

TEST(Geofence, ReplaceAppendsAMissingSectionAndHandlesTheRepositoryFile) {
  const auto appended = replace_geofence("health: {min_sats: 6}", field());
  ASSERT_TRUE(appended);
  EXPECT_TRUE(appended->starts_with("health: {min_sats: 6}\n\ngeofence:\n"));

  std::ifstream in(fs::path(RS_CONFIG_DIR) / "policy.yaml");
  const std::string text{std::istreambuf_iterator<char>(in), {}};
  EXPECT_TRUE(replace_geofence(text, field()));
}

TEST(Geofence, ValidationNamesTheProblem) {
  EXPECT_TRUE(validate_geofence(field()));
  auto two = field();
  two.polygon.vertices.pop_back();
  EXPECT_FALSE(validate_geofence(two));
  auto high = field();
  high.max_alt_m = 500;
  EXPECT_FALSE(validate_geofence(high));
  auto nan = field();
  nan.polygon.vertices[0].lat_deg = std::nan("");
  EXPECT_FALSE(validate_geofence(nan));
  auto crossed = field();
  crossed.polygon.vertices = {{0, 0}, {0.01, 0.01}, {0, 0.01}, {0.01, 0}};
  EXPECT_NE(validate_geofence(crossed).error().message.find("cross"), std::string::npos);
}

TEST(FleetSysid, ReplaceKeepsEverythingElse) {
  const std::string text = "# fleet\ngcs: {sysid: 255, compid: 190}  # us\nvehicles:\n"
                           "  - {callsign: S1, sysid: 1,  role: scout, udp_port: 14551}  # sysid: 1\n"
                           "  - callsign: D1\n    sysid: 11   # flashed\n    role: delivery\n";

  const auto flow = replace_vehicle_sysid(text, "S1", 21);
  ASSERT_TRUE(flow) << flow.error().describe();
  EXPECT_NE(flow->find("{callsign: S1, sysid: 21,  role: scout, udp_port: 14551}  # sysid: 1\n"), std::string::npos);

  const auto block = replace_vehicle_sysid(text, "D1", 3);
  ASSERT_TRUE(block);
  EXPECT_TRUE(block->ends_with("    sysid: 3   # flashed\n    role: delivery\n"));

  const auto gcs = replace_gcs_sysid(text, 254);
  ASSERT_TRUE(gcs);
  EXPECT_TRUE(gcs->starts_with("# fleet\ngcs: {sysid: 254, compid: 190}  # us\n"));
}

TEST(FleetSysid, ReplaceRefusesUsedIdsAndUnknownDrones) {
  const std::string text = "gcs: {sysid: 255}\nvehicles:\n  - {callsign: S1, sysid: 1}\n  - {callsign: S2, sysid: 2}\n";
  EXPECT_EQ(replace_vehicle_sysid(text, "S1", 2).error().code, ErrorCode::kConfig);
  EXPECT_EQ(replace_vehicle_sysid(text, "S1", 255).error().code, ErrorCode::kConfig);
  EXPECT_EQ(replace_vehicle_sysid(text, "S9", 9).error().code, ErrorCode::kNotFound);
  EXPECT_EQ(replace_gcs_sysid(text, 2).error().code, ErrorCode::kConfig);
  EXPECT_EQ(replace_gcs_sysid("vehicles: []\n", 2).error().code, ErrorCode::kNotFound);
  EXPECT_EQ(replace_gcs_sysid("{", 2).error().code, ErrorCode::kConfig);
}

TEST(FleetSysid, ReplaceHandlesTheRepositoryFile) {
  std::ifstream in(fs::path(RS_CONFIG_DIR) / "fleet.yaml");
  const std::string text{std::istreambuf_iterator<char>(in), {}};
  EXPECT_TRUE(replace_vehicle_sysid(text, "D5", 99));
  EXPECT_TRUE(replace_gcs_sysid(text, 254));
}

TEST(TextFile, WritesWholeAndReportsThePathOnFailure) {
  const auto path = fs::temp_directory_path() / "rs_text_file_test.yaml";
  ASSERT_TRUE(write_text_file(path, "a: 1\n"));
  ASSERT_TRUE(write_text_file(path, "a: 2\n"));
  EXPECT_EQ(*read_text_file(path), "a: 2\n");
  fs::remove(path);

  const auto missing = fs::temp_directory_path() / "rs_no_such_dir" / "x.yaml";
  EXPECT_EQ(write_text_file(missing, "a").error().code, ErrorCode::kConfig);
  EXPECT_EQ(read_text_file(missing).error().code, ErrorCode::kConfig);
}

}  // namespace rs
