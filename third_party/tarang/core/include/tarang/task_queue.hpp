/// @file task_queue.hpp
/// @brief Single-worker FIFO job queue.
///
/// Front-ends post blocking device operations here so their own event loop
/// (FTXUI, ROS executor, ...) never waits on the serial port. Jobs run one at a
/// time in submission order, matching the module's one-API-at-a-time rule.
#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace tarang {

class TaskQueue {
 public:
  using Job = std::function<void()>;
  /// Receives the description of a job that threw, plus the error message.
  using ErrorHandler = std::function<void(const std::string& job, const std::string& error)>;

  explicit TaskQueue(ErrorHandler on_error = {}) : on_error_(std::move(on_error)) {
    worker_ = std::thread([this] { run(); });
  }

  ~TaskQueue() { shutdown(); }

  TaskQueue(const TaskQueue&) = delete;
  TaskQueue& operator=(const TaskQueue&) = delete;

  /// Enqueues a job. Returns false once the queue is shutting down.
  bool post(std::string description, Job job) {
    {
      std::lock_guard lock(mutex_);
      if (stopping_) return false;
      jobs_.push_back({std::move(description), std::move(job)});
    }
    cv_.notify_one();
    return true;
  }

  /// Drops jobs that have not started yet; returns how many were dropped.
  std::size_t clear() {
    std::lock_guard lock(mutex_);
    const auto dropped = jobs_.size();
    jobs_.clear();
    return dropped;
  }

  /// Jobs waiting plus the one running.
  std::size_t size() const {
    std::lock_guard lock(mutex_);
    return jobs_.size() + (busy_ ? 1 : 0);
  }

  bool busy() const { return size() != 0; }

  /// Description of the running job, or empty when idle.
  std::string current() const {
    std::lock_guard lock(mutex_);
    return busy_ ? current_ : std::string();
  }

  /// Stops accepting jobs, discards queued ones and waits for the running job.
  void shutdown() {
    {
      std::lock_guard lock(mutex_);
      if (stopping_ && !worker_.joinable()) return;
      stopping_ = true;
      jobs_.clear();
    }
    cv_.notify_all();
    if (worker_.joinable() && worker_.get_id() != std::this_thread::get_id()) worker_.join();
  }

 private:
  struct Entry {
    std::string description;
    Job job;
  };

  void run() {
    for (;;) {
      Entry entry;
      {
        std::unique_lock lock(mutex_);
        cv_.wait(lock, [this] { return stopping_ || !jobs_.empty(); });
        if (stopping_) return;
        entry = std::move(jobs_.front());
        jobs_.pop_front();
        busy_ = true;
        current_ = entry.description;
      }
      try {
        entry.job();
      } catch (const std::exception& error) {
        if (on_error_) on_error_(entry.description, error.what());
      } catch (...) {
        if (on_error_) on_error_(entry.description, "unknown error");
      }
      std::lock_guard lock(mutex_);
      busy_ = false;
      current_.clear();
    }
  }

  ErrorHandler on_error_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Entry> jobs_;
  bool stopping_ = false;
  bool busy_ = false;
  std::string current_;
  std::thread worker_;
};

}  // namespace tarang
