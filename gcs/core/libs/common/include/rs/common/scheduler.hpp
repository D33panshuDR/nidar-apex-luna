#pragma once
// Executor + time source port (doc 02 §3). All mutable domain state lives on one executor thread;
// components only use IScheduler, so tests drive time deterministically with ManualScheduler.

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace asio {
class io_context;
}

namespace rs {

using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;
using Duration = Clock::duration;
using TimerId = uint64_t;

class IScheduler {
 public:
  using Task = std::function<void()>;
  virtual ~IScheduler() = default;
  // Thread-safe: run `task` on the executor thread soon.
  virtual void post(Task task) = 0;
  // Executor thread only: run `task` once after `delay`. Returns an id for cancel().
  virtual TimerId schedule_after(Duration delay, Task task) = 0;
  virtual void cancel(TimerId id) = 0;
  virtual TimePoint now() const = 0;
};

// Repeating timer owned by a component; stops on destruction (RAII).
class PeriodicTimer {
 public:
  PeriodicTimer(IScheduler& sched, Duration period, std::function<void()> fn);
  ~PeriodicTimer();
  PeriodicTimer(const PeriodicTimer&) = delete;
  PeriodicTimer& operator=(const PeriodicTimer&) = delete;
  void stop();

 private:
  void arm();
  IScheduler& sched_;
  Duration period_;
  std::function<void()> fn_;
  TimerId id_{0};
  std::shared_ptr<bool> alive_;
};

// Production scheduler on an asio::io_context run by one thread.
class AsioScheduler final : public IScheduler {
 public:
  explicit AsioScheduler(asio::io_context& io);
  ~AsioScheduler() override;
  void post(Task task) override;
  TimerId schedule_after(Duration delay, Task task) override;
  void cancel(TimerId id) override;
  TimePoint now() const override { return Clock::now(); }

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Deterministic scheduler for tests: time only moves when the test calls advance().
class ManualScheduler final : public IScheduler {
 public:
  void post(Task task) override;
  TimerId schedule_after(Duration delay, Task task) override;
  void cancel(TimerId id) override;
  TimePoint now() const override { return now_; }

  // Runs posted tasks and every timer due up to now + dt, in time order.
  void advance(Duration dt);
  // Runs posted tasks (and timers due at the current time) without moving time.
  void run_pending();
  size_t pending_timers() const { return timers_.size(); }

 private:
  TimePoint now_{std::chrono::seconds(1000)};
  TimerId next_id_{1};
  std::multimap<TimePoint, std::pair<TimerId, Task>> timers_;
  std::vector<Task> posted_;
  std::mutex posted_mu_;
};

}  // namespace rs
