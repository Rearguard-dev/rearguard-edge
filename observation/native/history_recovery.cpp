#include "history_recovery.hpp"
#include <algorithm>
#include <cmath>

namespace harness::observation {
namespace {
bool finite_vector(const Json &q, std::size_t n) {
  return q.is_array() && q.size() == n && std::all_of(q.begin(), q.end(), [](const Json &v) {
    return v.is_number() && std::isfinite(v.get<double>());
  });
}
Json interpolate(const Json &a, const Json &b, double fraction) {
  Json result = Json::array();
  for (std::size_t i = 0; i < a.size(); ++i)
    result.push_back(a[i].get<double>() + fraction * (b[i].get<double>() - a[i].get<double>()));
  return result;
}
}
void RecoveryMotionHistory::configure(const Json &arm, double lookback_s, double alignment_s,
                                      double observation_velocity_scale, std::optional<double> minimum_history_s) {
  require(std::isfinite(lookback_s) && lookback_s >= 1 && lookback_s <= 10 &&
          std::isfinite(alignment_s) && alignment_s > 0 && alignment_s <= 1 &&
          alignment_s < lookback_s, "invalid automatic history recovery horizon");
  require(std::isfinite(observation_velocity_scale) && observation_velocity_scale>=1 && observation_velocity_scale<=10,
    "invalid history observation continuity threshold");
  observation_velocity_scale_=observation_velocity_scale;
  const double minimum = minimum_history_s.value_or(lookback_s);
  require(std::isfinite(minimum) && minimum >= 1 && minimum > alignment_s && minimum <= lookback_s,
          "invalid minimum measured recovery history");
  const auto n = arm.at("joint_order").size();
  require(n > 0 && n <= 64, "invalid history arm dimensions");
  for (const auto *key : {"lower","upper","velocity","acceleration"})
    require(finite_vector(arm.at(key),n), "invalid history arm limits");
  for (std::size_t i = 0; i < n; ++i)
    require(arm.at("lower")[i].get<double>() < arm.at("upper")[i].get<double>() &&
            arm.at("velocity")[i].get<double>() > 0 && arm.at("acceleration")[i].get<double>() > 0,
            "invalid history arm bounds");
  arm_ = arm; lookback_ = lookback_s; alignment_ = alignment_s; minimum_history_ = minimum;
  samples_.clear(); frozen_.clear(); epoch_ = frozen_epoch_ = reference_ = -1; invalid_ = false;
}
void RecoveryMotionHistory::observe(const Json &state, Ns epoch, Ns now) {
  if (epoch != epoch_ || (!samples_.empty() && now < samples_.back().t)) {
    samples_.clear(); frozen_.clear(); epoch_ = epoch; frozen_epoch_ = reference_ = -1;
  }
  try {
    const auto t = state.value<Ns>("joint_t_ns", state.at("t_ns").get<Ns>());
    const auto &q = state.at("arm_positions");
    require(state.at("epoch") == epoch && t >= 0 && t <= now && now-t <= max_gap_ &&
            finite_vector(q, arm_.at("joint_order").size()), "invalid measured history sample");
    for (std::size_t i = 0; i < q.size(); ++i)
      require(q[i].get<double>() >= arm_.at("lower")[i].get<double>() &&
              q[i].get<double>() <= arm_.at("upper")[i].get<double>(), "history sample outside arm limits");
    if (!samples_.empty() && t <= samples_.back().t) {
      require(t == samples_.back().t && q == samples_.back().q, "measured history timestamp regressed or changed");
      return;
    }
    if (!samples_.empty()) {
      const auto dt = static_cast<double>(t-samples_.back().t)/1e9;
      for (std::size_t i = 0; i < q.size(); ++i)
        require(std::abs(q[i].get<double>()-samples_.back().q[i].get<double>()) <=
          observation_velocity_scale_*1.05*arm_.at("velocity")[i].get<double>()*dt+1e-4, "discontinuous measured history");
    }
    samples_.push_back({t, q}); invalid_ = false;
    while (samples_.size() > 2048 || (samples_.size() > 2 && now-samples_[1].t > 15000000000LL)) samples_.pop_front();
  } catch (...) {
    invalid_ = true;
    // A bad sample breaks continuity; never interpolate across missing facts.
    samples_.clear();
  }
}
std::optional<Ns> RecoveryMotionHistory::history_start(Ns epoch, Ns now) const {
  if (invalid_ || epoch != epoch_ || samples_.size() < 2 || now < samples_.back().t ||
      now-samples_.back().t > max_gap_) return std::nullopt;
  const Ns target = now-static_cast<Ns>(lookback_*1e9);
  std::size_t first = samples_.size()-1;
  while (first > 0 && samples_[first].t > target &&
         samples_[first].t-samples_[first-1].t <= max_gap_)
    --first;
  const Ns start = std::max(target, samples_[first].t);
  if (samples_.back().t <= start || now-start < static_cast<Ns>(minimum_history_*1e9))
    return std::nullopt;
  return start;
}
bool RecoveryMotionHistory::ready(Ns epoch, Ns now) const { return history_start(epoch, now).has_value(); }
Json RecoveryMotionHistory::at(Ns stamp) const {
  if (stamp == samples_.front().t) return samples_.front().q;
  for (std::size_t i = 1; i < samples_.size(); ++i)
    if (samples_[i].t == stamp) return samples_[i].q;
    else if (samples_[i].t > stamp) return interpolate(samples_[i-1].q, samples_[i].q,
      static_cast<double>(stamp-samples_[i-1].t)/static_cast<double>(samples_[i].t-samples_[i-1].t));
  return samples_.back().q;
}
bool RecoveryMotionHistory::freeze(Ns epoch, Ns now, double max_excursion_rad) {
  frozen_.clear(); frozen_epoch_ = reference_ = -1;
  const auto start = history_start(epoch, now);
  if (!start) return false;
  const Ns target = *start;
  frozen_.push_back({target, at(target)});
  for (const auto &sample : samples_) if (sample.t > target) frozen_.push_back(sample);
  if (frozen_.back().t < now) frozen_.push_back({now, samples_.back().q});
  if (max_excursion_rad > 0) {
    // Select a real point on the most recent continuous approach. Trim at the
    // first envelope crossing; never jump across an inadmissible part of it.
    std::size_t first=frozen_.size()-1;
    for (std::size_t index=frozen_.size()-1;index>0;--index) {
      bool inside=true;
      for (std::size_t axis=0;axis<frozen_.back().q.size();++axis)
        inside=inside && std::abs(frozen_[index-1].q[axis].get<double>()-frozen_.back().q[axis].get<double>())<=max_excursion_rad;
      if (!inside) break;
      first=index-1;
    }
    // A stationary pause or a loop ending at the trigger pose is not a
    // useful retreat target. Select the most separated admissible measured
    // pose, retaining every intervening point on the reversed approach.
    double separation=0;
    std::size_t checkpoint_index=first;
    for (std::size_t index=first;index<frozen_.size();++index) {
      double distance=0;
      for (std::size_t axis=0;axis<frozen_.back().q.size();++axis)
        distance=std::max(distance,std::abs(frozen_[index].q[axis].get<double>()-frozen_.back().q[axis].get<double>()));
      if (distance>separation) { separation=distance;checkpoint_index=index; }
    }
    if (separation<=arm_.at("goal_tolerance").get<double>()) { frozen_.clear();return false; }
    frozen_.erase(frozen_.begin(),frozen_.begin()+static_cast<std::vector<Sample>::difference_type>(checkpoint_index));
    if (frozen_.size()<2 || now-frozen_.front().t<static_cast<Ns>(alignment_*1e9)) {
      frozen_.clear();return false;
    }
  }
  frozen_epoch_ = epoch; reference_ = now;
  return true;
}
Json RecoveryMotionHistory::trajectory(const Json &current, bool align, double velocity_scale,
                                     double acceleration_scale, double budget_s) const {
  require(reference_ >= 0 && frozen_epoch_ == epoch_ && frozen_.size() >= 2 && !invalid_, "history episode not frozen");
  require(velocity_scale > 0 && velocity_scale <= 1 && acceleration_scale > 0 && acceleration_scale <= 1 &&
          std::isfinite(budget_s) && budget_s > 0, "invalid history trajectory limits");
  const auto n = arm_.at("joint_order").size();
  require(finite_vector(current, n), "invalid history recovery start");
  std::vector<Sample> path;
  if (!align) path.assign(frozen_.rbegin(), frozen_.rend());
  else {
    const Ns end = frozen_.front().t+static_cast<Ns>(alignment_*1e9);
    path.push_back(frozen_.front());
    for (std::size_t i = 1; i < frozen_.size(); ++i) {
      const auto &p = frozen_[i];
      if (p.t >= end) {
        const auto &previous = frozen_[i-1];
        path.push_back({end, interpolate(previous.q, p.q,
          static_cast<double>(end-previous.t)/static_cast<double>(p.t-previous.t))}); break;
      }
      path.push_back(p);
    }
  }
  for (std::size_t i = 0; i < n; ++i)
    require(std::abs(current[i].get<double>()-path.front().q[i].get<double>()) <= arm_.at("start_tolerance").get<double>(),
            "arm drifted from frozen history start");
  path.front().q = current;
  // Remove redundant collinear measurements within one milliradian. This
  // retains bends in the observed path without stopping at every ROS sample.
  std::vector<bool> keep(path.size(), false); keep.front() = keep.back() = true;
  std::vector<std::pair<std::size_t,std::size_t>> pending{{0,path.size()-1}};
  const double tolerance = std::min(.001,arm_.at("goal_tolerance").get<double>()*.1);
  while (!pending.empty()) {
    const auto [first,last] = pending.back(); pending.pop_back();
    double worst = tolerance; std::size_t split = first;
    double norm = 0;
    for (std::size_t i = 0; i < n; ++i) {
      const auto d = path[last].q[i].get<double>()-path[first].q[i].get<double>(); norm += d*d;
    }
    for (std::size_t j = first+1; j < last; ++j) {
      double dot = 0;
      for (std::size_t i = 0; i < n; ++i) dot +=
        (path[j].q[i].get<double>()-path[first].q[i].get<double>()) *
        (path[last].q[i].get<double>()-path[first].q[i].get<double>());
      const double fraction = norm > 0 ? std::clamp(dot/norm,0.,1.) : 0;
      const auto q = interpolate(path[first].q,path[last].q,fraction);
      for (std::size_t i = 0; i < n; ++i) {
        const auto error = std::abs(q[i].get<double>()-path[j].q[i].get<double>());
        if (error > worst) { worst = error; split = j; }
      }
    }
    if (split != first) { keep[split] = true; pending.emplace_back(first,split); pending.emplace_back(split,last); }
  }
  std::vector<Sample> simplified;
  for (std::size_t i = 0; i < path.size(); ++i) if (keep[i]) simplified.push_back(path[i]);
  path = std::move(simplified);
  Json points = Json::array();
  const auto zeros = std::vector<double>(n, 0);
  points.push_back({{"positions", current}, {"velocities", zeros}, {"accelerations", zeros}, {"time_s", 0.0}});
  double elapsed = 0;
  for (std::size_t k = 1; k < path.size(); ++k) {
    double duration = std::max(.02, std::abs(static_cast<double>(path[k].t-path[k-1].t))/1e9);
    double delta_max = 0;
    for (std::size_t i = 0; i < n; ++i) {
      const double delta = std::abs(path[k].q[i].get<double>()-path[k-1].q[i].get<double>());
      delta_max = std::max(delta_max, delta);
      duration = std::max({duration, 1.875*delta/(arm_.at("velocity")[i].get<double>()*velocity_scale),
        std::sqrt(5.774*delta/(arm_.at("acceleration")[i].get<double>()*acceleration_scale))});
    }
    require(elapsed+duration < budget_s, "history trajectory exceeds recovery time budget");
    const auto steps = static_cast<std::size_t>(std::ceil(std::max(duration/.02, delta_max/.005)));
    require(points.size()+steps <= 10000, "history trajectory exceeds bounded sample budget");
    for (std::size_t j = 1; j <= steps; ++j) {
      const double x = static_cast<double>(j)/static_cast<double>(steps);
      const double s = x*x*x*(10+x*(-15+6*x));
      const double v = 30*x*x*(1-x)*(1-x)/duration;
      const double a = 60*x*(1-x)*(1-2*x)/(duration*duration);
      Json velocities = Json::array(), accelerations = Json::array();
      for (std::size_t i = 0; i < n; ++i) {
        const double delta = path[k].q[i].get<double>()-path[k-1].q[i].get<double>();
        velocities.push_back(delta*v); accelerations.push_back(delta*a);
      }
      points.push_back({{"positions", interpolate(path[k-1].q,path[k].q,s)}, {"velocities", velocities},
        {"accelerations", accelerations}, {"time_s", elapsed+duration*x}});
    }
    elapsed += duration;
  }
  return {{"joint_order", arm_.at("joint_order")}, {"points", points}};
}
Json RecoveryMotionHistory::receipt() const {
  return {{"source", "measured_joint_history"}, {"reference_ns", reference_}, {"epoch", frozen_epoch_},
    {"lookback_s", lookback_}, {"alignment_lead_s", alignment_}, {"frozen_samples", frozen_.size()},
    {"target_ns", reference_ < 0 ? -1 : reference_-static_cast<Ns>(lookback_*1e9)}};
}
Json automatic_history_retreat_recipe(const Json &binding, const Json &contract, const Json &implementations) {
  const auto execution=contract.value("execution_binding",binding);
  const bool bounded=execution.value("recovery_adapters",Json::object()).value("history",Json::object()).value("mode","")=="bounded_measured";
  Json stages = Json::array();
  const auto add = [&](const char *id, const char *action, const char *capability, Json parameters, int timeout, int settle) {
    Json stage = {{"id",id},{"action",action},{"capability",capability},
      {"implementation_hash",implementations.at(capability)},{"parameters",parameters},
      {"entry_predicate","recovery_entry"},{"completion_predicate","recovery_stage_complete"},{"timeout_ms",timeout}};
    if (settle) stage["minimum_duration_ms"] = settle;
    stages.push_back(stage);
  };
  add("settle", "pause_reobserve", "pause_condition_v1", Json::object(), 3000, 500);
  add("retreat", "retreat_checkpoint", bounded ? "bounded_history_retreat_v1" : "measured_history_retreat_v1", {{"lookback_ms",5000},{"alignment_lead_ms",bounded ? 250 : 500}}, 60000, 0);
  add("realign", "realign_checkpoint", bounded ? "bounded_history_realign_v1" : "measured_history_realign_v1", Json::object(), 15000, 0);
  return {{"schema_version",1},{"kind","recovery_action_library"},{"id","automatic-history-retreat-realign"},
    {"version","1"},{"binding_hash",digest(binding)},{"controller_id",contract.at("controller_id")},
    {"recovery_action","retreat_checkpoint"},{"rearm_predicate","incident_cleared"},{"stages",stages},
    {"handback",{{"readiness_predicate","physical_ready"},{"max_age_ms",100},{"stability_ms",500},{"timeout_ms",5000}}}};
}
}
