#include "runtime.hpp"
#include "execution_binding.hpp"
#include <cmath>
#include <algorithm>
namespace harness::observation {
Json installed_recovery_routes(const Json &snapshot) {
  if (snapshot.contains("installed_deployments")) return snapshot.at("installed_deployments");
  Json result = Json::object();
  const auto installed = snapshot.value("installed_deployment", Json(nullptr));
  if (!installed.is_null()) {
    const auto &deployment = snapshot.at("deployments").at(installed.get<std::string>());
    const auto id = snapshot.at("failures").at(deployment.at("failure_id").get<std::string>()).value("proposition_id", "");
    result[id] = installed;
  }
  return result;
}
namespace {
Json activation_key(const Json &snapshot, bool critic_ready, bool controller_ready) {
  const auto installed = snapshot.at("installed_deployment");
  if (installed.is_null()) return nullptr;
  const auto &deployment = snapshot.at("deployments").at(installed.get<std::string>());
  const auto id = snapshot.at("failures").at(deployment.at("failure_id").get<std::string>()).value("proposition_id", "");
  const auto proposition = snapshot.value("propositions", Json::object()).value(id, Json::object());
  return Json::array({installed, snapshot.value("proposition_modes", Json::object()).value(id, "legacy"),
                     proposition.value("recovery", Json(nullptr)), critic_ready, controller_ready});
}
}
void Runtime::validate_authorization(const Json &s) const {
  const auto installed = pinned_deployment_.is_null() ? s.at("installed_deployment") :
      installed_recovery_routes(s).value(proposition_id_, Json(nullptr));
  require(!deployment_id_.is_null() && installed == deployment_id_,
          "installed deployment changed; explicit reactivation required");
  const auto &d = s.at("deployments").at(deployment_id_.get<std::string>());
  const auto &b = s.at("bundles").at(d.at("bundle_id").get<std::string>());
  const auto &f = s.at("failures").at(d.at("failure_id").get<std::string>());
  require(!proposition_id_.empty() && f.value("proposition_id", "") == proposition_id_,
          "accepted failure proposition required");
  const auto &p = s.at("propositions").at(proposition_id_);
  const auto &link = p.at("recovery");
  require(link.is_object() && link.at("bundle_id") == b.at("id") &&
              link.at("content_hash") == b.at("content_hash"),
          "proposition requires an attached approved recovery");
  require(b.at("status") == "approved" && b.at("failure_id") == d.at("failure_id") &&
              b.at("guidance_revision") == f.at("guidance_revision") &&
              b.at("content_hash") == deployment_content_hash_ &&
              d.at("content_hash") == deployment_content_hash_ &&
              digest(b.at("content")) == deployment_content_hash_ &&
              b.at("content").at("binding_hash") == s.at("binding_hash"),
          "recovery approval is stale or does not match deployment");
}
Json Runtime::activate() {
  require(status == "disabled" || status == "blocked",
          "deactivate runtime before activation");
  if (!critic_.ready() || !controller_.ready()) {
    status = "blocked";
    throw std::runtime_error("enforcement unavailable: critic inference and "
                             "recovery controller adapters are required");
  }
  const auto s = store_.snapshot();
  automatic_activation_key_ = activation_key(s, critic_.ready(), controller_.ready());
  const auto installed = pinned_deployment_.is_null() ? s.at("installed_deployment") : pinned_deployment_;
  require(!installed.is_null(),
          "no approved deployment installed");
  const auto &d =
      s["deployments"].at(installed.get<std::string>());
  const auto &b = s["bundles"].at(d["bundle_id"].get<std::string>());
  require(b["status"] == "approved", "deployment not approved");
  deployment_id_ = d.at("id");
  failure_id_ = d.at("failure_id");
  deployment_content_hash_ = d.at("content_hash").get<std::string>();
  proposition_id_ = s.at("failures").at(failure_id_.get<std::string>())
                        .value("proposition_id", "");
  validate_authorization(s);
  const auto &content = b["content"];
  bool activated = false;
  struct ActivationGuard {
    CriticAdapter &critic; bool &activated; std::string &status;
    ~ActivationGuard() { if (!activated) { critic.clear_authorization(); status = "blocked"; } }
  } activation_guard{critic_, activated, status};
  auto critic_contract = content["contract"];
  critic_contract["runtime_activation"] = {{"deployment_id", deployment_id_},
      {"proposition_id", proposition_id_}, {"profile_id", s.at("profile_id")},
      {"binding_hash", s.at("binding_hash")}, {"content_hash", deployment_content_hash_}};
  require(
      critic_.load(store_.verify_artifact(content["critic"], "critic_model"),
                   s["binding"], critic_contract),
      "critic adapter refused deployment");
  require(controller_.prepare(
              store_.verify_artifact(content["recovery"], "recovery_model"),
              s["binding"], content["contract"]),
          "controller adapter refused deployment");
  contract_ = content["contract"];
  require(contract_.contains("exit_gate"), "explicit recovery exit gate required");
  const auto &gate = contract_.at("exit_gate");
  require(!gate.at("query_id").get<std::string>().empty() &&
          !gate.at("recovery_id").get<std::string>().empty() &&
          gate.at("max_age_ms").get<double>() > 0 && gate.at("max_age_ms").get<double>() <= 10000 &&
          gate.at("persistence_ms").get<double>() >= 0 && gate.at("persistence_ms").get<double>() <= 60000 &&
          std::isfinite(gate.at("threshold").get<double>()), "invalid recovery exit gate");
  if (gate.value("kind","")=="workcell_ready") {
    const auto execution=resolve_execution_binding(s.at("binding"),contract_);
    const auto &predicates=execution.at("recovery_environment").at("predicate_ids");
    const auto predicate=required_text(gate.at("predicate_id"),"workcell completion predicate");
    require(std::find(predicates.begin(),predicates.end(),Json(predicate))!=predicates.end(),
      "completion predicate is not bound to the measured workcell");
  }
  exit_gate_.reset();
  controller_completed_ = false;
  deployment_id_ = d["id"];
  failure_id_ = d["failure_id"];
  deployment_content_hash_ = d.value("content_hash", "");
  enforcement_event_id_.clear();
  enforcement_started_wall_ns_ = 0;
  last_match_ = false;
  authority_requested_ = false;
  status = "nominal";
  activated = true;
  return snapshot();
}
Json Runtime::snapshot() const {
  return {{"status", status},
          {"decision_inference_suspended",decisions_suspended_},
          {"profile_revision", store_.snapshot_shared()->at("revision")},
          {"deployment_id", deployment_id_},
          {"proposition_id", proposition_id_},
          {"critic_ready", critic_.ready()},
          {"controller_ready", controller_.ready()},
          {"controller_entry_ready", controller_.can_begin()},
          {"authority_retained", authority_requested_},
          {"recovery", controller_.telemetry()},
          {"recovery_episode_id", recovery_episode_id_},
          {"enforcement_event_id", enforcement_event_id_.empty()
                                       ? Json(nullptr) : Json(enforcement_event_id_)},
          {"recovery_attempt",
           status == "recovering" ? Json(retries_ + 1) : Json(nullptr)}};
}
void Runtime::record_enforcement(const std::string &outcome,
                                 const Json &detail, bool terminal) {
  if (enforcement_event_id_.empty()) {
    enforcement_event_id_ = "enforcement-" + unique_id();
    enforcement_started_wall_ns_ = wall_ns();
  }
  Json record = {{"schema_version", 1},
                 {"event_id", enforcement_event_id_},
                 {"profile_id", store_.snapshot()["profile_id"]},
                 {"deployment_id", deployment_id_},
                 {"failure_id", failure_id_},
                 {"mode", "active"},
                 {"outcome", outcome},
                 {"started_wall_ns", enforcement_started_wall_ns_},
                 {"ended_wall_ns", terminal ? Json(wall_ns()) : Json(nullptr)},
                 {"integrity", {{"deployment_content_hash", deployment_content_hash_}}},
                 {"record", detail}};
  store_.record_enforcement(record);
  if (terminal) {
    enforcement_event_id_.clear();
    enforcement_started_wall_ns_ = 0;
  }
}
Json Runtime::fallback(const std::string &reason) {
  // Monitoring failures do not authorize actuator intervention. Only a matched,
  // approved proposition may initiate authority acquisition (including hold).
  if (!authority_requested_) {
    status = "blocked";
    auto result = snapshot();
    result.update({{"kind", "blocked"}, {"reason", reason}});
    return result;
  }
  bool held = false;
  try {
    held = controller_.hold(reason);
  } catch (...) {
  }
  status = held ? "held" : "fault_unconfirmed_hold";
  auto result = snapshot();
  result.update(
      {{"kind", "fallback"}, {"reason", reason}, {"hold_acknowledged", held}});
  if (!enforcement_event_id_.empty())
    record_enforcement(reason.find("timeout") != std::string::npos
                           ? "timed_out"
                           : reason == "runtime deactivated" ? "aborted" : "fallback",
                       result, true);
  return result;
}
Json Runtime::deactivate() {
  const auto current = store_.snapshot_shared();
  automatic_activation_key_ = activation_key(*current, critic_.ready(), controller_.ready());
  if (status != "disabled" && status != "blocked") {
    auto result = fallback("runtime deactivated");
    if (status == "fault_unconfirmed_hold")
      return result;
  }
  status = "disabled";
  critic_.clear_authorization();
  deployment_id_ = nullptr;
  failure_id_ = nullptr;
  deployment_content_hash_.clear();
  return snapshot();
}
Json Runtime::step(const Observations &observations, double now, bool fresh) {
  const auto current = store_.snapshot_shared();
  const auto installed = pinned_deployment_.is_null() ? current->at("installed_deployment") : pinned_deployment_;
  // New profiles explicitly choose a mode. Legacy deployments keep their
  // existing behavior until a configured mode is delivered.
  const auto modes = current->value("proposition_modes", Json::object());
  if (status == "nominal" && !installed.is_null() && installed != deployment_id_) {
    status = "blocked";
    critic_.clear_authorization();
  }
  if (pinned_deployment_.is_null() && (status == "disabled" || status == "blocked") && !installed.is_null()) {
    const auto key = activation_key(*current, critic_.ready(), controller_.ready());
    if (key != automatic_activation_key_) {
      automatic_activation_key_ = key;
      if (key.at(1) == "online") {
        try { activate(); }
        catch (const std::exception &error) { return fallback(error.what()); }
      }
    }
  }
  if (status != "nominal" && status != "recovering")
    return nullptr;
  if (modes.value(proposition_id_, current->contains("proposition_modes") ? "shadow" : "online") != "online") {
    last_match_ = false;
    if (status == "recovering") return fallback("proposition switched to shadow");
    return nullptr;
  }
  auto event = [&](const char *kind) {
    auto result = snapshot();
    result["kind"] = kind;
    return result;
  };
  try {
    validate_authorization(*store_.snapshot_shared());
    if (!fresh || !std::isfinite(now))
      return fallback("observations or clock stale");
    controller_.observe(observations, now);
    if (status == "recovering") {
      if (observations.epoch != recovery_epoch_)
        return fallback("recovery clock epoch changed");
      if (now >= deadline_)
        return fallback("recovery timeout");
      // Keep checking ownership while waiting for exit evidence/client readiness.
      const auto outcome = controller_.poll();
      if (outcome == "operator_halt")
        return fallback("operator intervention required");
      if (outcome != "running" && outcome != "succeeded" && outcome != "failed")
        return fallback("invalid controller response");
      if (outcome == "succeeded") controller_completed_ = true;
      const auto &gate = contract_.at("exit_gate");
      Json judgment=nullptr;
      if (gate.value("kind","")=="workcell_ready") {
        // Completion comes from the independently measured workcell. The
        // failure decision model remains suspended throughout handback.
        const auto report=controller_.telemetry();
        const auto state=report.is_object()?report.value("workcell_state",Json(nullptr)):Json(nullptr);
        const auto profile=store_.snapshot_shared();
        const auto execution=resolve_execution_binding(profile->at("binding"),contract_);
        const auto &environment=execution.at("recovery_environment");
        const auto predicate=gate.at("predicate_id").get<std::string>();
        if (state.is_object() && state.value("binding_hash",std::string{})==profile->at("binding_hash").get<std::string>() &&
            state.value("execution_binding_hash",std::string{})==contract_.value("execution_binding_hash",std::string{}) &&
            state.at("provider_id")==environment.at("provider_id") &&
            !state.value("scene_revision",std::string{}).empty()) {
          const auto &fact=state.at("predicates").at(predicate);
          judgment={{"kind","recovery_exit"},{"query_id",gate.at("query_id")},
            {"recovery_id",gate.at("recovery_id")},{"deployment_id",deployment_id_},
            {"deployment_validated",true},{"observable",fact.at("observable")},
            {"t_ns",state.at("t_ns")},{"epoch",state.at("epoch")},
            {"score",fact.at("satisfied")==true && state.value("quiescent",false)?1.0:0.0}};
        }
      } else judgment=critic_.evaluate_exit(observations,gate);
      const bool eligible = judgment.is_object() &&
          judgment.value("kind", "") == "recovery_exit" &&
          judgment.value("query_id", "") == gate.at("query_id").get<std::string>() &&
          judgment.value("deployment_id", "") == deployment_id_.get<std::string>() &&
          judgment.value("deployment_validated", false) && judgment.value("observable", false) &&
          judgment.value<Ns>("epoch", -1) == observations.epoch &&
          judgment.value<Ns>("t_ns", -1) >= recovery_started_receipt_ns_ &&
          judgment.value("recovery_id", "") == gate.at("recovery_id").get<std::string>();
      const bool exit_met = exit_gate_.update(eligible,
          eligible ? judgment.at("score").get<double>() : 0, gate.at("threshold").get<double>(),
          eligible ? judgment.at("t_ns").get<Ns>() : -1, observations.receipt_ros_ns, observations.epoch,
          static_cast<Ns>(gate.at("max_age_ms").get<double>() * 1e6),
          static_cast<Ns>(gate.at("persistence_ms").get<double>() * 1e6));
      if (controller_completed_ && exit_met && outcome != "failed") {
        const auto readiness = controller_.prepare_handback(
            {{"episode_id", recovery_episode_id_},
             {"deployment_id", deployment_id_},
             {"deployment_content_hash", deployment_content_hash_},
             {"failure_id", failure_id_}, {"proposition_id", proposition_id_}});
        if (readiness == ControllerAdapter::Handback::pending) return nullptr;
        if (readiness != ControllerAdapter::Handback::ready)
          return fallback("handback readiness failed");
        // Authorization may have changed while an adapter prepared the client.
        validate_authorization(*store_.snapshot_shared());
        if (!controller_.resume())
          return fallback("nominal reentry not acknowledged");
        authority_requested_ = false;
        status = "nominal";
        next_recovery_s_ = now + critic_.recovery_cooldown_s();
        critic_.recovery_completed(observations);
        decisions_suspended_=false;
        auto result = event("recovery_completed");
        record_enforcement("completed", result, true);
        return result;
      }
      if (outcome == "failed") {
        if (retries_ < contract_["retry_budget"].get<int>()) {
          ++retries_;
          if (controller_.begin()) {
            deadline_ = now + contract_["timeout_ms"].get<double>() / 1000;
            exit_gate_.reset();
            controller_completed_ = false;
            recovery_started_receipt_ns_ = observations.receipt_ros_ns;
            recovery_epoch_ = observations.epoch;
            return event("recovery_retry");
          }
        }
        return fallback("recovery failed");
      }
      return nullptr;
    }
    const auto detection = critic_.evaluate_for_enforcement(observations);
    if (detection && (!std::isfinite(detection->confidence) ||
                      detection->confidence < 0 || detection->confidence > 1))
      return fallback("invalid critic confidence");
    const bool match =
        detection &&
        detection->source == "trained_critic" &&
        detection->deployment_validated &&
        detection->deployment_id == deployment_id_.get<std::string>() &&
        detection->proposition_id == proposition_id_ &&
        detection->evidence_class ==
            contract_["evidence_class"].get<std::string>() &&
        detection->confidence > 0.90 &&
        detection->confidence >= contract_["confidence_min"].get<double>();
    const bool rising = match && !last_match_;
    last_match_ = match;
    if (rising && now >= next_recovery_s_) {
      if (!controller_.can_begin())
        return fallback("recovery entry not ready or incident not rearmed");
      decisions_suspended_=true;
      if (!critic_.suspend_decisions(observations))
        return fallback("failure inference did not quiesce before recovery takeover");
      recovery_episode_id_ = "episode-" + unique_id();
      authority_requested_ = true;
      if (!controller_.begin())
        return fallback("recovery authority not acknowledged");
      status = "recovering";
      next_recovery_s_ = now + critic_.recovery_cooldown_s();
      critic_.recovery_started(observations);
      exit_gate_.reset();
      controller_completed_ = false;
      recovery_started_receipt_ns_ = observations.receipt_ros_ns;
      recovery_epoch_ = observations.epoch;
      retries_ = 0;
      deadline_ = now + contract_["timeout_ms"].get<double>() / 1000;
      auto result = event("recovery_started");
      record_enforcement("unknown", result, false);
      return result;
    }
  } catch (const std::exception &error) {
    return fallback(std::string("adapter error: ") + error.what());
  }
  return nullptr;
}
namespace {
// Each route sees only the decision authorized for its exact deployment. Loading
// another proposition must not replace this route's critic authorization.
class DeploymentCritic final : public CriticAdapter {
  CriticAdapter &source_;
  std::string deployment_;
public:
  bool selected = false;
  DeploymentCritic(CriticAdapter &source, std::string deployment)
      : source_(source), deployment_(std::move(deployment)) {}
  ~DeploymentCritic() override { clear_authorization(); }
  bool ready() const override { return source_.ready(); }
  bool load(const fs::path &path, const Json &binding, const Json &contract) override {
    return source_.load(path, binding, contract);
  }
  void clear_authorization() override { source_.clear_deployment_authorization(deployment_); }
  double recovery_cooldown_s() const override { return source_.recovery_cooldown_s(); }
  void recovery_started(const Observations &v) override { source_.recovery_started(v); }
  bool suspend_decisions(const Observations &v) override { return source_.suspend_decisions(v); }
  void recovery_completed(const Observations &v) override { source_.recovery_completed(v); }
  std::optional<Detection> current(const Observations &v) { return source_.evaluate_for_deployment(v, deployment_); }
  std::optional<Detection> evaluate(const Observations &v) override { return evaluate_for_enforcement(v); }
  std::optional<Detection> evaluate_for_enforcement(const Observations &v) override {
    return selected ? current(v) : std::nullopt;
  }
  Json evaluate_exit(const Observations &v, const Json &gate) override { return source_.evaluate_exit(v, gate); }
};
}
struct ProfileRuntime::Route {
  Json identity;
  DeploymentCritic critic;
  std::unique_ptr<ControllerAdapter> controller;
  Runtime runtime;
  double threshold;
  std::string evidence_class;
  bool fired = false, pending = false;
  Route(const Store &store, CriticAdapter &source, std::unique_ptr<ControllerAdapter> adapter,
        const Json &id, const Json &contract, Json fingerprint)
      : identity(std::move(fingerprint)), critic(source, id.get<std::string>()), controller(std::move(adapter)),
        runtime(store, critic, *controller, id), threshold(contract.at("confidence_min")),
        evidence_class(contract.at("evidence_class")) {}
  std::optional<Detection> judge(const Observations &observations, const std::string &proposition, bool fresh) {
    const auto detection = critic.current(observations);
    const bool known = fresh && detection && detection->deployment_validated && detection->source == "trained_critic" &&
      detection->deployment_id == identity.at(0).get<std::string>() && detection->proposition_id == proposition &&
      detection->evidence_class == evidence_class && std::isfinite(detection->confidence) &&
      detection->confidence >= 0 && detection->confidence <= 1;
    const bool match = known && detection->confidence > .90 && detection->confidence >= threshold;
    if (!match) pending = false;
    else if (!fired) pending = true;
    // Missing/stale evidence cancels dispatch but cannot rearm a fired episode.
    if (known && !match) fired = false;
    return match ? detection : std::nullopt;
  }
};
ProfileRuntime::ProfileRuntime(const Store &store, CriticAdapter &critic,
    std::function<std::unique_ptr<ControllerAdapter>()> factory)
    : store_(store), critic_(critic), controller_factory_(std::move(factory)) {}
ProfileRuntime::~ProfileRuntime() = default;
void ProfileRuntime::reconcile() {
  const auto current = store_.snapshot_shared();
  const auto &s = *current;
  const auto installed = installed_recovery_routes(s);
  const auto modes = s.value("proposition_modes", Json::object());
  Json identities = Json::object();
  for (const auto &[id, deployment] : installed.items()) {
    const auto proposition = s.at("propositions").value(id, Json::object());
    const auto &d = s.at("deployments").at(deployment.get<std::string>());
    const auto &bundle = s.at("bundles").at(d.at("bundle_id").get<std::string>());
    const auto &failure = s.at("failures").at(d.at("failure_id").get<std::string>());
    identities[id] = Json::array({deployment, modes.value(id, s.contains("proposition_modes") ? "shadow" : "online"),
      proposition.value("recovery", Json(nullptr)), bundle.at("status"), failure.at("guidance_revision"), critic_.ready()});
  }
  if (identities == configured_ && (errors_.empty() || monotonic_ns() < retry_after_ns_)) return;
  // Never replace an executor while it owns commands or retains a fallback hold.
  if (!active_.empty()) return;
  for (auto it = routes_.begin(); it != routes_.end();) {
    if (!identities.contains(it->first) || it->second->identity != identities.at(it->first)) {
      it->second->runtime.deactivate();
      it = routes_.erase(it);
    } else ++it;
  }
  ++configuration_generation_;
  retry_after_ns_ = monotonic_ns() + 1000000000LL;
  errors_ = Json::object();
  for (const auto &[id, identity] : identities.items()) {
    if (identity.at(1) != "online" || routes_.contains(id)) continue;
    try {
      const auto &deployment = installed.at(id);
      const auto &d = s.at("deployments").at(deployment.get<std::string>());
      const auto &bundle = s.at("bundles").at(d.at("bundle_id").get<std::string>());
      auto controller = controller_factory_();
      require(controller != nullptr, "recovery controller factory returned no adapter");
      auto route = std::make_unique<Route>(store_, critic_, std::move(controller), deployment,
                                          bundle.at("content").at("contract"), identity);
      route->runtime.activate();
      routes_[id] = std::move(route);
    } catch (const std::exception &error) { errors_[id] = error.what(); }
  }
  configured_ = identities;
}
Json ProfileRuntime::activate() {
  require(active_.empty(), "retained recovery authority must be resolved before activation");
  manually_disabled_ = false;
  for (auto &[id, route] : routes_) { (void)id; route->runtime.deactivate(); }
  routes_.clear();
  configured_ = nullptr;
  reconcile();
  status = routes_.empty() ? "blocked" : "nominal";
  return snapshot();
}
Json ProfileRuntime::snapshot() const {
  Json routes = Json::object();
  for (const auto &[id, route] : routes_) {
    routes[id] = route->runtime.snapshot();
    routes[id]["pending"] = route->pending;
    routes[id]["entry_probability_min_exclusive"] = 0.90;
  }
  Json result = {{"status", status}, {"profile_revision", store_.snapshot_shared()->at("revision")},
    {"decision_inference_suspended",decisions_suspended()},
    {"routes", routes}, {"route_errors", errors_}, {"active_proposition_id", active_.empty() ? Json(nullptr) : Json(active_)},
    {"authority_retained", false}, {"routing", "highest_probability_then_proposition_id"}};
  if (!active_.empty() && routes_.contains(active_)) {
    const auto active = routes_.at(active_)->runtime.snapshot();
    for (const auto *key : {"authority_retained", "deployment_id", "proposition_id", "recovery", "recovery_episode_id", "enforcement_event_id", "recovery_attempt"})
      result[key] = active.at(key);
  }
  return result;
}
bool ProfileRuntime::decisions_suspended() const {
  for (const auto &[id,route] : routes_) { (void)id;
    if (route->runtime.decisions_suspended()) return true;
  }
  return false;
}
Json ProfileRuntime::fallback(const std::string &reason) {
  if (!active_.empty()) {
    const auto result = routes_.at(active_)->runtime.fallback(reason);
    status = routes_.at(active_)->runtime.status;
    return result;
  }
  status = "blocked";
  auto result = snapshot(); result.update({{"kind", "blocked"}, {"reason", reason}}); return result;
}
Json ProfileRuntime::deactivate() {
  manually_disabled_ = true;
  Json result = nullptr;
  for (auto &[id, route] : routes_) {
    const auto stopped = route->runtime.deactivate();
    if (id == active_) result = stopped;
  }
  if (!active_.empty() && routes_.at(active_)->runtime.status == "fault_unconfirmed_hold") {
    status = "fault_unconfirmed_hold";
    return result;
  }
  if (!active_.empty() && routes_.at(active_)->runtime.snapshot().at("authority_retained") == true) {
    status = "held";
    return snapshot();
  }
  active_.clear(); status = "disabled";
  return snapshot();
}
Json ProfileRuntime::step_impl(const Observations &observations, double now, bool fresh) {
  if (manually_disabled_) return nullptr;
  const auto previous_generation = configuration_generation_;
  try { reconcile(); }
  catch (const std::exception &error) { return fallback(std::string("route configuration: ") + error.what()); }
  if (configuration_generation_ != previous_generation) {
    status = routes_.empty() ? "blocked" : "nominal";
    auto result = snapshot(); result["kind"] = "recovery_routes_updated";
    // Preparation can perform bounded adapter setup. Enforce only after the
    // observer supplies a fresh tick following that setup, never an old frame.
    return result;
  }
  if (!active_.empty()) {
    auto &active = *routes_.at(active_);
    // No failure judgments for any proposition while recovery owns commands.
    const auto result = active.runtime.step(observations, now, fresh);
    status = active.runtime.status;
    if (status == "nominal") {
      active_.clear(); next_recovery_s_ = now + critic_.recovery_cooldown_s();
    }
    return result;
  }
  if (!fresh || !std::isfinite(now)) return fallback("observations or clock stale");
  std::string selected;
  double highest = -1;
  for (auto &[id, route] : routes_) {
    route->critic.selected = false;
    const auto d = route->judge(observations, id, fresh);
    // Observe every preloaded executor so readiness/rearm evidence stays current.
    route->controller->observe(observations, now);
    if (now >= next_recovery_s_ && route->pending && route->controller->can_begin() && d && d->confidence > highest) {
      selected = id; highest = d->confidence;
    }
  }
  status = routes_.empty() ? "blocked" : "nominal";
  Json transition = nullptr;
  for (auto &[id, route] : routes_) {
    route->critic.selected = id == selected;
    const auto result = route->runtime.step(observations, now, fresh);
    if (id == selected && !result.is_null()) transition = result;
    if (route->runtime.snapshot().at("authority_retained") == true) {
      route->pending = false; route->fired = true; active_ = id; status = route->runtime.status;
      next_recovery_s_ = now + critic_.recovery_cooldown_s();
      break;
    }
  }
  return transition;
}
Json ProfileRuntime::step(const Observations &observations, double now, bool fresh) {
  try { return step_impl(observations, now, fresh); }
  catch (const std::exception &error) { return fallback(std::string("routing adapter error: ") + error.what()); }
}
} // namespace harness::observation
