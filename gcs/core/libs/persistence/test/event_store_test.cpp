#include <gtest/gtest.h>

#include <thread>

#include "rs/persistence/event_store.hpp"

namespace rs::persistence {

class EventStoreTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir = std::filesystem::temp_directory_path() / ("rs_es_" + new_id("t"));
    std::filesystem::create_directories(dir);
  }
  void TearDown() override { std::filesystem::remove_all(dir); }
  std::filesystem::path dir;
};

TEST_F(EventStoreTest, PersistsBusEventsAndAudit) {
  auto log = std::make_shared<NullLogger>();
  EventBus bus(log);
  auto store = EventStore::open(dir / "events.db", log);
  ASSERT_TRUE(store) << store.error().describe();
  (*store)->attach(bus);
  for (int i = 0; i < 50; ++i) {
    auto e = make_event(i % 2 ? "A" : "B", Severity::kInfo, "m" + std::to_string(i));
    e.details = {{"i", i}};
    bus.publish(std::move(e));
  }
  (*store)->audit({1, "op", "VehicleService.Arm", "D1", "{}", "corr", true, ""});
  (*store)->flush();
  auto all = (*store)->query_events(0, 1000);
  ASSERT_TRUE(all);
  ASSERT_EQ(all->size(), 50u);
  EXPECT_EQ((*all)[49].details["i"], 49);
  EXPECT_EQ((*store)->query_events(0, 1000, "A")->size(), 25u);
  EXPECT_EQ((*store)->query_events(40, 1000)->size(), 10u);
  auto au = (*store)->query_audit(10);
  ASSERT_EQ(au->size(), 1u);
  EXPECT_EQ((*au)[0].action, "VehicleService.Arm");
  EXPECT_EQ((*store)->write_errors(), 0u);
}

TEST_F(EventStoreTest, ConcurrentPublishersAndReopen) {
  auto log = std::make_shared<NullLogger>();
  {
    EventBus bus(log);
    auto store = EventStore::open(dir / "e.db", log);
    ASSERT_TRUE(store);
    (*store)->attach(bus);
    std::vector<std::thread> ts;
    for (int t = 0; t < 4; ++t) {
      ts.emplace_back([&] {
        for (int i = 0; i < 250; ++i) bus.publish(make_event("X", Severity::kDebug, "x"));
      });
    }
    for (auto& t : ts) t.join();
    (*store)->close();  // drains the queue
  }
  auto store = EventStore::open(dir / "e.db", log);
  ASSERT_TRUE(store);
  EXPECT_EQ((*store)->query_events(0, 5000)->size(), 1000u);
}

TEST_F(EventStoreTest, OpenFailureIsAnError) {
  auto r = EventStore::open("/proc/forbidden/x.db", std::make_shared<NullLogger>());
  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kInternal);
}

}  // namespace rs::persistence
