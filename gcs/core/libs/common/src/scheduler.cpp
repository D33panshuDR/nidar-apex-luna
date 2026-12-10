#include "rs/common/scheduler.hpp"

#include <unordered_map>

#include <asio.hpp>

namespace rs {

// ---------------------------------------------------------------- PeriodicTimer
PeriodicTimer::PeriodicTimer(IScheduler& sched, Duration period, std::function<void()> fn)
    : sched_(sched), period_(period), fn_(std::move(fn)), alive_(std::make_shared<bool>(true)) {
  arm();
}

PeriodicTimer::~PeriodicTimer() { stop(); }

void PeriodicTimer::stop() {
  if (alive_ && *alive_) {
    *alive_ = false;
    sched_.cancel(id_);
  }
}

void PeriodicTimer::arm() {
  std::weak_ptr<bool> alive = alive_;
  id_ = sched_.schedule_after(period_, [this, alive] {
    auto a = alive.lock();
    if (!a || !*a) return;
    fn_();
    if (*a) arm();
  });
}

// ---------------------------------------------------------------- AsioScheduler
struct AsioScheduler::Impl {
  explicit Impl(asio::io_context& io_ctx) : io(io_ctx) {}
  asio::io_context& io;
  TimerId next_id{1};
  std::unordered_map<TimerId, std::unique_ptr<asio::steady_timer>> timers;
};

AsioScheduler::AsioScheduler(asio::io_context& io) : impl_(std::make_unique<Impl>(io)) {}
AsioScheduler::~AsioScheduler() = default;

void AsioScheduler::post(Task task) { asio::post(impl_->io, std::move(task)); }

TimerId AsioScheduler::schedule_after(Duration delay, Task task) {
  const TimerId id = impl_->next_id++;
  auto timer = std::make_unique<asio::steady_timer>(impl_->io, delay);
  timer->async_wait([this, id, task = std::move(task)](const std::error_code& ec) {
    if (ec) return;  // cancelled
    impl_->timers.erase(id);
    task();
  });
  impl_->timers.emplace(id, std::move(timer));
  return id;
}

void AsioScheduler::cancel(TimerId id) {
  auto it = impl_->timers.find(id);
  if (it == impl_->timers.end()) return;
  it->second->cancel();
  impl_->timers.erase(it);
}

// ---------------------------------------------------------------- ManualScheduler
void ManualScheduler::post(Task task) {
  std::lock_guard lk(posted_mu_);
  posted_.push_back(std::move(task));
}

TimerId ManualScheduler::schedule_after(Duration delay, Task task) {
  const TimerId id = next_id_++;
  timers_.emplace(now_ + delay, std::make_pair(id, std::move(task)));
  return id;
}

void ManualScheduler::cancel(TimerId id) {
  for (auto it = timers_.begin(); it != timers_.end(); ++it) {
    if (it->second.first == id) {
      timers_.erase(it);
      return;
    }
  }
}

void ManualScheduler::run_pending() {
  for (;;) {
    std::vector<Task> batch;
    {
      std::lock_guard lk(posted_mu_);
      batch.swap(posted_);
    }
    bool ran = !batch.empty();
    for (auto& t : batch) t();
    auto it = timers_.begin();
    if (it != timers_.end() && it->first <= now_) {
      Task t = std::move(it->second.second);
      timers_.erase(it);
      t();
      ran = true;
    }
    if (!ran) return;
  }
}

void ManualScheduler::advance(Duration dt) {
  const TimePoint end = now_ + dt;
  run_pending();
  for (;;) {
    auto it = timers_.begin();
    if (it == timers_.end() || it->first > end) break;
    now_ = it->first;
    Task t = std::move(it->second.second);
    timers_.erase(it);
    t();
    run_pending();
  }
  now_ = end;
  run_pending();
}

}  // namespace rs
