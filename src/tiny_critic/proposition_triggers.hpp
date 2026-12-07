#pragma once
#include <cstdint>
#include <map>
#include <optional>
#include <string>

namespace harness::tiny {
// Track each proposition independently. Unknown evidence cannot clear a failure
// or allow another proposition to suppress a simultaneous incident.
class PropositionTriggers {
  struct State { bool positive = false, pending = false; std::int64_t last = -1, seen = -1, clear_since = -1; };
  std::map<std::string, State> states_;
  std::int64_t cooldown_ = 10000000000LL, clear_stability_ = 0, muted_until_ = -1;
public:
  void configure(std::int64_t cooldown, std::int64_t clear_stability) {
    cooldown_ = cooldown; clear_stability_ = clear_stability; reset();
  }
  void reset() { states_.clear(); muted_until_ = -1; }
  void snooze(std::int64_t now, std::int64_t duration) {
    muted_until_ = now + duration;
    for (auto &[id, state] : states_) { (void)id; state.pending = false; }
  }
  void update(const std::string &id, bool known, bool positive, std::int64_t stamp) {
    if (!known) { states_[id].pending = false; states_[id].clear_since = -1; return; }
    auto &state = states_[id];
    if (stamp <= state.seen) return;
    state.seen = stamp;
    if (positive) {
      if (!state.positive && stamp >= muted_until_) state.pending = true;
      state.positive = true; state.clear_since = -1;
    } else {
      state.pending = false;
      if (state.clear_since < 0) state.clear_since = stamp;
      if (stamp - state.clear_since >= clear_stability_) state.positive = false;
    }
    if (stamp < muted_until_) state.pending = false;
  }
  std::optional<std::string> next(std::int64_t now) {
    for (auto &[id, state] : states_) {
      if (now < state.seen || now-state.seen > 250000000LL) { state.pending = false; continue; }
      if (now < muted_until_) { state.pending = false; continue; }
      if (state.pending && (state.last < 0 || now-state.last >= cooldown_)) {
        state.pending = false; state.last = now; return id;
      }
      // Suppressed edges must not become delayed alerts for the same episode.
      if (clear_stability_ > 0) state.pending = false;
    }
    return std::nullopt;
  }
};
} // namespace harness::tiny
