#pragma once
#include "common.hpp"
#include <deque>
#include <optional>

namespace harness::observation {
// Measured arm history only. Command chunks and gripper commands are never
// replayed. A frozen episode is anchored before the settling hold starts.
class RecoveryMotionHistory {
  struct Sample { Ns t; Json q; };
  std::deque<Sample> samples_;
  std::vector<Sample> frozen_;
  Json arm_;
  Ns epoch_ = -1, frozen_epoch_ = -1, reference_ = -1;
  Ns max_gap_ = 100000000;
  double lookback_ = 5, alignment_ = .5, observation_velocity_scale_ = 1;
  double minimum_history_ = 5;
  bool invalid_ = false;
  std::optional<Ns> history_start(Ns epoch, Ns now) const;
  Json at(Ns) const;
public:
  void configure(const Json &arm, double lookback_s = 5, double alignment_s = .5,
                 double observation_velocity_scale = 1, std::optional<double> minimum_history_s = {});
  void observe(const Json &measured, Ns epoch, Ns now);
  bool ready(Ns epoch, Ns now) const;
  bool freeze(Ns epoch, Ns now, double max_excursion_rad = 0);
  Json trajectory(const Json &current, bool align, double velocity_scale,
                  double acceleration_scale, double budget_s) const;
  Json receipt() const;
};

// Produce the official composite without asking an operator to name poses.
// Exact binding, implementation identities and physical predicates still come
// from the installed workcell integration, as for all other library recipes.
Json automatic_history_retreat_recipe(const Json &binding, const Json &contract,
                                     const Json &implementations);
}
