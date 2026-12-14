#include <gtest/gtest.h>

#include "fake_vehicle.hpp"
#include "rs/app/sysid_change.hpp"
#include "rs/fleet/fleet.hpp"

namespace rs::app {
using namespace std::chrono_literals;
using test::FakeVehicle;

class SysidChangeTest : public ::testing::Test {
 protected:
  SysidChangeTest() {
    auto a = std::make_unique<FakeVehicle>("D1", 11);
    auto b = std::make_unique<FakeVehicle>("D2", 12);
    d1 = a.get();
    d2 = b.get();
    reg.add(std::move(a));
    reg.add(std::move(b));
    d1->table.values = {{"MAV_SYSID", 11}, {"MAV_GCS_SYSID", 255}};
    d2->table.values = {{"SYSID_THISMAV", 12}, {"SYSID_MYGCS", 250}};
    change = std::make_unique<SysidChange>(SysidChange::Deps{sched, find,
                                                             [this](VehicleId, uint8_t next) { return heard == next; },
                                                             [this](VehicleId old, uint8_t next) {
                                                               adopted.emplace_back(old.sysid, next);
                                                               return ok();
                                                             },
                                                             std::make_shared<NullLogger>()});
  }
  vehicle::Done rec() {
    return [this](Status s) { results.push_back(std::move(s)); };
  }

  ManualScheduler sched;
  fleet::FleetRegistry reg;
  FakeVehicle *d1, *d2;
  VehicleFinder find = [this](VehicleId id) { return reg.find(id); };
  int heard{0};
  std::vector<std::pair<int, int>> adopted;
  std::vector<Status> results;
  std::unique_ptr<SysidChange> change;
};

TEST_F(SysidChangeTest, WritesRestartsAndMovesTheFleetEntryOnlyOnceHeard) {
  change->start({11}, 21, "op", rec());

  EXPECT_EQ(d1->calls, (std::vector<std::string>{"set:MAV_SYSID", "command_long:246"}));
  EXPECT_FLOAT_EQ(d1->table.values["MAV_SYSID"], 21);
  sched.advance(10s);
  EXPECT_TRUE(adopted.empty());
  EXPECT_TRUE(change->busy());

  heard = 21;
  sched.advance(1s);

  EXPECT_EQ(adopted, (std::vector<std::pair<int, int>>{{11, 21}}));
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
  EXPECT_FALSE(change->busy());
}

TEST_F(SysidChangeTest, UsesTheOldParameterNameOfEarlierArduPilot) {
  change->start({12}, 22, "op", rec());
  EXPECT_FLOAT_EQ(d2->table.values["SYSID_THISMAV"], 22);
}

TEST_F(SysidChangeTest, FleetKeepsTheOldIdWhenTheDroneIsNotHeardAgain) {
  change->start({11}, 21, "op", rec());
  sched.advance(SysidChange::kRestartTimeout + 1s);

  EXPECT_TRUE(adopted.empty());
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kTimeout);
  EXPECT_FALSE(change->busy());
}

TEST_F(SysidChangeTest, RefusedRestartPutsTheOldIdBack) {
  d1->next_status = fail(ErrorCode::kDenied, "armed");
  change->start({11}, 21, "op", rec());

  EXPECT_FLOAT_EQ(d1->table.values["MAV_SYSID"], 11);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kDenied);
  EXPECT_TRUE(adopted.empty());
}

TEST_F(SysidChangeTest, UnansweredRestartStillWaitsForTheNewId) {
  d1->next_status = fail(ErrorCode::kTimeout, "no COMMAND_ACK");
  change->start({11}, 21, "op", rec());
  heard = 21;
  sched.advance(1s);
  EXPECT_EQ(adopted.size(), 1u);
}

TEST_F(SysidChangeTest, RefusedWriteDoesNotRestart) {
  d1->refuse["MAV_SYSID"] = ErrorCode::kDenied;
  change->start({11}, 21, "op", rec());
  EXPECT_EQ(d1->calls, (std::vector<std::string>{"set:MAV_SYSID"}));
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kDenied);
}

// ArduPilot 4.7+ talks with the new ID from the moment it is written, so the old ID never confirms the write.
TEST_F(SysidChangeTest, DroneThatSwitchesAtOnceIsTakenOverWithoutARestart) {
  d1->refuse["MAV_SYSID"] = ErrorCode::kNoRoute;
  change->start({11}, 21, "op", rec());
  EXPECT_TRUE(change->busy());
  heard = 21;
  sched.advance(1s);

  EXPECT_EQ(adopted, (std::vector<std::pair<int, int>>{{11, 21}}));
  EXPECT_EQ(d1->calls, (std::vector<std::string>{"set:MAV_SYSID"}));
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
}

TEST_F(SysidChangeTest, UnconfirmedWriteFailsWhenTheNewIdIsNotHeard) {
  d1->refuse["MAV_SYSID"] = ErrorCode::kTimeout;
  change->start({11}, 21, "op", rec());
  sched.advance(SysidChange::kSwitchTimeout + 1s);

  EXPECT_TRUE(adopted.empty());
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kTimeout);
  EXPECT_FALSE(change->busy());
}

TEST_F(SysidChangeTest, DroneRenumberedElsewhereIsTakenOverWithoutTouchingIt) {
  d1->t.connected = false;
  heard = 21;
  change->start({11}, 21, "op", rec());
  EXPECT_EQ(adopted.size(), 1u);
  EXPECT_TRUE(d1->calls.empty());

  change->start({11}, 23, "op", rec());  // nothing heard with 23, and not connected
  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(results[1].error().code, ErrorCode::kVehicleUnavailable);
}

TEST_F(SysidChangeTest, GcsSysidGoesToEveryDroneThenCommits) {
  int commits = 0;
  write_gcs_sysid(find, {{11}, {12}}, 254, "op", [&] { ++commits; return ok(); }, rec());

  EXPECT_FLOAT_EQ(d1->table.values["MAV_GCS_SYSID"], 254);
  EXPECT_FLOAT_EQ(d2->table.values["SYSID_MYGCS"], 254);
  EXPECT_EQ(commits, 1);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
}

TEST_F(SysidChangeTest, GcsSysidIsSetBackEverywhereWhenOneDroneOrTheSaveFails) {
  d2->refuse["SYSID_MYGCS"] = ErrorCode::kDenied;
  int commits = 0;
  write_gcs_sysid(find, {{11}, {12}}, 254, "op", [&] { ++commits; return ok(); }, rec());
  EXPECT_EQ(commits, 0);
  EXPECT_FLOAT_EQ(d1->table.values["MAV_GCS_SYSID"], 255);
  EXPECT_NE(results.at(0).error().message.find("D2"), std::string::npos);

  d2->refuse.clear();
  write_gcs_sysid(find, {{11}, {12}}, 254, "op", [] { return Status(fail(ErrorCode::kConfig, "read-only")); }, rec());
  EXPECT_FLOAT_EQ(d1->table.values["MAV_GCS_SYSID"], 255);
  EXPECT_FLOAT_EQ(d2->table.values["SYSID_MYGCS"], 250);
  EXPECT_EQ(results.at(1).error().code, ErrorCode::kConfig);
}

}  // namespace rs::app
