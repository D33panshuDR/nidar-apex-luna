// Small bounded queue between pipeline threads.
//   drop_oldest = true : live camera. A full queue throws away its oldest
//                        frame, so a slow stage never builds up latency; it
//                        always works on the newest frame.
//   drop_oldest = false: offline benchmark. Producers block, so every image
//                        is processed (needed to score mAP).
#pragma once
#include <condition_variable>
#include <deque>
#include <mutex>

template <typename T>
class BoundedQueue {
 public:
  BoundedQueue(size_t capacity, bool drop_oldest) : cap_(capacity), drop_oldest_(drop_oldest) {}

  // Returns false if the queue was closed.
  bool Push(T item) {
    std::unique_lock<std::mutex> lk(m_);
    if (drop_oldest_) {
      if (q_.size() >= cap_) {
        q_.pop_front();
        ++dropped_;
      }
    } else {
      not_full_.wait(lk, [&] { return q_.size() < cap_ || closed_; });
    }
    if (closed_) return false;
    q_.push_back(std::move(item));
    lk.unlock();
    not_empty_.notify_one();
    return true;
  }

  // Blocks until an item is available; false once closed and drained.
  bool Pop(T* out) {
    std::unique_lock<std::mutex> lk(m_);
    not_empty_.wait(lk, [&] { return !q_.empty() || closed_; });
    if (q_.empty()) return false;
    *out = std::move(q_.front());
    q_.pop_front();
    lk.unlock();
    not_full_.notify_one();
    return true;
  }

  void Close() {
    {
      std::lock_guard<std::mutex> lk(m_);
      closed_ = true;
    }
    not_empty_.notify_all();
    not_full_.notify_all();
  }

  size_t Dropped() const {
    std::lock_guard<std::mutex> lk(m_);
    return dropped_;
  }

 private:
  const size_t cap_;
  const bool drop_oldest_;
  mutable std::mutex m_;
  std::condition_variable not_empty_, not_full_;
  std::deque<T> q_;
  bool closed_ = false;
  size_t dropped_ = 0;
};
