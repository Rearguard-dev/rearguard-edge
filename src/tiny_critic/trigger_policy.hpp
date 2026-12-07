#pragma once
#include "common.hpp"
#include <cmath>

namespace harness::tiny {
struct TriggerPolicy {
  double threshold = .5;
  observation::Ns candidate_cooldown_ns = 10000000000LL;
  observation::Ns recovery_cooldown_ns = 0;
  observation::Ns clear_stability_ns = 0;
  bool accepts(double score) const { return std::isfinite(score) && score > threshold && score <= 1; }
  explicit TriggerPolicy(const observation::Json &selection) {
    const auto p = selection.value("runtime_policy", observation::Json::object());
    observation::require(p.is_object(), "invalid critic runtime policy");
    for (const auto &[key, value] : p.items()) {
      observation::require(value.is_number() && std::isfinite(value.get<double>()), "invalid critic runtime policy value");
      const auto n = value.get<double>();
      if (key == "candidate_threshold") {
        observation::require(n >= .5 && n <= 1, "invalid candidate threshold"); threshold = n;
      } else {
        observation::require(n >= 0 && n <= 60000, "invalid critic cooldown");
        const auto ns = static_cast<observation::Ns>(n * 1000000);
        if (key == "candidate_cooldown_ms") candidate_cooldown_ns = ns;
        else if (key == "recovery_cooldown_ms") recovery_cooldown_ns = ns;
        else if (key == "clear_stability_ms") clear_stability_ns = ns;
        else observation::require(false, "unknown critic runtime policy field");
      }
    }
  }
};
}
