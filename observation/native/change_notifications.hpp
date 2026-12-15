#pragma once
#include "common.hpp"
#include <condition_variable>
#include <functional>
#include <mutex>
#include <stop_token>

namespace harness::observation {
// Notifications are invalidations, not state or commands. Coalesce bursts while
// retaining a generation so a change arriving during a fetch is never lost.
class ChangeSignal {
  std::mutex mutex_;
  std::condition_variable_any condition_;
  std::uint64_t generation_ = 0;
public:
  void notify() {
    { std::lock_guard lock(mutex_); ++generation_; }
    condition_.notify_all();
  }
  std::uint64_t generation() {
    std::lock_guard lock(mutex_); return generation_;
  }
  void wait(std::stop_token stop, std::uint64_t seen, std::chrono::milliseconds timeout) {
    std::unique_lock lock(mutex_);
    condition_.wait_for(lock,stop,timeout,[&]{return generation_ != seen;});
  }
};

class ChangeStreamDecoder {
  std::string line_, event_;
  bool data_ = false;
  std::function<void()> changed_;
public:
  explicit ChangeStreamDecoder(std::function<void()> changed):changed_(std::move(changed)) {}
  void receive(const char *data,std::size_t count) {
    for (std::size_t i=0;i<count;++i) {
      if (data[i]!='\n') {
        require(line_.size()<8192,"oversized edge notification line");
        line_+=data[i];continue;
      }
      if (!line_.empty() && line_.back()=='\r') line_.pop_back();
      if (line_.empty()) {
        if (event_=="profile.changed" && data_) changed_();
        event_.clear();data_=false;
      } else if (line_.starts_with("event:")) {
        event_=line_.substr(6);
        if (event_.starts_with(' ')) event_.erase(0,1);
      } else if (line_.starts_with("data:")) data_=true;
      line_.clear();
    }
  }
};
} // namespace harness::observation
