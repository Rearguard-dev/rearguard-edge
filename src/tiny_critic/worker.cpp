#include "worker.hpp"
namespace harness::tiny {
Worker::Worker() : thread_([this] { run(); }) {}
Worker::~Worker() {
  { std::lock_guard lock(mutex_); stopping_ = true; pending_.reset(); }
  changed_.notify_one();
  thread_.join();
}
void Worker::submit(Job job) {
  { std::lock_guard lock(mutex_); if (paused_) { ++dropped_; return; }
    if (pending_) ++dropped_;
    pending_ = std::move(job); }
  changed_.notify_one();
}
void Worker::reset() {
  std::lock_guard lock(mutex_);
  ++generation_; pending_.reset(); result_ = {{"status", "warming_up"}};
}
bool Worker::pause(std::chrono::milliseconds timeout) {
  std::unique_lock lock(mutex_);
  paused_ = true; ++generation_;
  if (pending_) ++dropped_;
  pending_.reset(); result_ = {{"status","suspended_recovery"},{"scores",Json::object()}};
  return changed_.wait_for(lock,timeout,[this] { return !busy_; });
}
void Worker::resume() {
  { std::lock_guard lock(mutex_);
    // Resuming cannot race an inference that failed to quiesce at takeover.
    observation::require(!busy_,"cannot resume an inference worker that is still busy");
    ++generation_; pending_.reset(); result_={{"status","warming_up"}}; paused_=false;
  }
  changed_.notify_all();
}
Json Worker::latest(Ns now, Ns epoch, Ns max_age) {
  std::lock_guard lock(mutex_);
  auto result = result_;
  result["dropped_requests"] = dropped_;
  if (result.value("status", "") == "valid" &&
      (result.value("epoch", Ns{-1}) != epoch || result.value("t_ns", Ns{-1}) > now ||
       result.value("t_ns", Ns{-1}) < now - max_age)) {
    result["status"] = "stale";
    result["scores"] = Json::object();
  }
  return result;
}
void Worker::run() {
  for (;;) {
    Job job;
    std::uint64_t generation;
    {
      std::unique_lock lock(mutex_);
      changed_.wait(lock, [this] { return stopping_ || (!paused_ && pending_.has_value()); });
      if (stopping_) return;
      generation = generation_; job = std::move(*pending_); pending_.reset(); busy_=true;
    }
    Json result;
    try { result = job(); }
    catch (const std::exception &e) { result = {{"status", "unavailable"}, {"error", e.what()}}; }
    catch (...) { result = {{"status", "unavailable"}, {"error", "unknown inference error"}}; }
    { std::lock_guard lock(mutex_);
      if (generation == generation_) result_ = std::move(result);
      busy_=false;
    }
    changed_.notify_all();
  }
}
}
