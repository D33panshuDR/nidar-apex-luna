#include <gtest/gtest.h>

#include <fstream>

#include "rs/common/config.hpp"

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

}  // namespace rs
