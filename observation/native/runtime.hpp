#pragma once
#include "store.hpp"
#include <memory>
#include <optional>
#include <vector>
#include <functional>
#include <map>
#include "../../src/tiny_critic/exit_gate.hpp"
namespace harness::observation {
struct Detection {
  std::string detector_id, evidence_class;
  double confidence = 0, before_s = 10, after_s = 5;
  double candidate_cooldown_ms = 10000;
  std::string source = "trained_critic";
  std::string deployment_id;
  bool deployment_validated = false;
  std::string proposition_id;
  Detection() = default;
  Detection(std::string detector, std::string evidence, double score,
            double before = 10, double after = 5,
            std::string detection_source = "trained_critic",
            std::string deployment = {}, bool validated = false)
      : detector_id(std::move(detector)), evidence_class(std::move(evidence)),
        confidence(score), before_s(before), after_s(after),
        source(std::move(detection_source)), deployment_id(std::move(deployment)),
        deployment_validated(validated) {}
  Json json() const {
    return {{"detector_id", detector_id}, {"evidence_class", evidence_class},
            {"confidence", confidence},   {"before_s", before_s},
            {"after_s", after_s},         {"source", source},
            {"deployment_id", deployment_id},
            {"proposition_id", proposition_id},
            {"deployment_validated", deployment_validated},
            {"candidate_cooldown_ms", candidate_cooldown_ms}};
  }
};
struct ObservationMessage {
  std::string topic, type;
  std::shared_ptr<const std::vector<std::uint8_t>> cdr;
  Ns receipt_ros_ns;
};
struct Observations {
  Ns epoch = 0, receipt_ros_ns = 0;
  Json config;
  std::vector<ObservationMessage> messages;
};
// A stopped stream cannot produce valid live inference. Continue checking at
// the configured cadence, but avoid ONNX work once every input is stale.
inline bool has_recent_input(const Observations &observations,Ns max_age,Ns after=-1) {
  for (auto it=observations.messages.rbegin();it!=observations.messages.rend();++it)
    if (it->receipt_ros_ns>after && it->receipt_ros_ns<=observations.receipt_ros_ns &&
        observations.receipt_ros_ns-it->receipt_ros_ns<=max_age) return true;
  return false;
}
struct CriticAdapter {
  virtual ~CriticAdapter() = default;
  virtual bool ready() const = 0;
  virtual bool load(const fs::path &, const Json &, const Json &) = 0;
  virtual std::optional<Detection> evaluate(const Observations &) = 0;
  // Monitoring may consume an edge-triggered incident notification. Enforcement
  // reads the same current judgment without consuming another incident edge.
  virtual std::optional<Detection> evaluate_for_enforcement(const Observations &v) { return evaluate(v); }
  virtual std::optional<Detection> evaluate_for_deployment(const Observations &v, const std::string &id) {
    const auto detection = evaluate_for_enforcement(v);
    return detection && detection->deployment_id == id ? detection : std::nullopt;
  }
  virtual void clear_deployment_authorization(const std::string &) { clear_authorization(); }
  virtual Json telemetry() const { return nullptr; }
  virtual Json evaluate_exit(const Observations &, const Json &) { return nullptr; }
  virtual void clear_authorization() {}
  virtual double recovery_cooldown_s() const { return 0; }
  virtual bool suspend_decisions(const Observations &) { return true; }
  virtual void recovery_started(const Observations &) {}
  virtual void recovery_completed(const Observations &) {}
};
struct ControllerAdapter {
  virtual ~ControllerAdapter() = default;
  virtual bool ready() const = 0;
  virtual bool prepare(const fs::path &, const Json &, const Json &) = 0;
  virtual bool begin() = 0;
  // Eligibility check before acquiring authority, including incident rearming.
  virtual bool can_begin() const { return true; }
  virtual std::string poll() = 0;
  virtual bool resume() = 0;
  virtual bool hold(const std::string &) = 0;
  // Non-realtime observation tick. Existing adapters keep their current path.
  virtual void observe(const Observations &, double) {}
  enum class Handback { pending, ready, failed };
  // Called repeatedly while recovery still owns commands. New library adapters
  // must prepare the client here; resume() only commits a prepared handback.
  virtual Handback prepare_handback(const Json &) { return Handback::ready; }
  virtual void handback_confirmed() {}
  virtual Json telemetry() const { return nullptr; }
};
struct CriticInferencePlaceholder final : CriticAdapter {
  bool ready() const override { return false; }
  bool load(const fs::path &, const Json &, const Json &) override {
    return false;
  }
  std::optional<Detection> evaluate(const Observations &) override {
    return std::nullopt;
  }
};
struct RecoveryControllerPlaceholder final : ControllerAdapter {
  bool ready() const override { return false; }
  bool prepare(const fs::path &, const Json &, const Json &) override {
    return false;
  }
  bool begin() override { return false; }
  std::string poll() override { return "unavailable"; }
  bool resume() override { return false; }
  bool hold(const std::string &) override { return false; }
};
std::unique_ptr<CriticAdapter> make_learned_critic(const fs::path &, const Json &);
std::unique_ptr<CriticAdapter> make_physical_critic(const fs::path &,const Json &,const Json &);
class Runtime {
  const Store &store_;
  CriticAdapter &critic_;
  ControllerAdapter &controller_;
  Json deployment_id_ = nullptr, contract_;
  Json pinned_deployment_ = nullptr;
  Json automatic_activation_key_ = nullptr;
  Json failure_id_ = nullptr;
  std::string deployment_content_hash_, enforcement_event_id_;
  Ns enforcement_started_wall_ns_ = 0;
  double deadline_ = 0;
  double next_recovery_s_ = 0;
  int retries_ = 0;
  bool last_match_ = false;
  bool authority_requested_ = false;
  bool decisions_suspended_ = false;
  std::string proposition_id_;
  harness::tiny::ExitGate exit_gate_;
  bool controller_completed_ = false;
  std::string recovery_episode_id_;
  Ns recovery_started_receipt_ns_ = -1, recovery_epoch_ = -1;
  void validate_authorization(const Json &snapshot) const;
  void record_enforcement(const std::string &outcome, const Json &detail,
                          bool terminal);

public:
  std::string status = "disabled";
  Runtime(const Store &store, CriticAdapter &critic,
          ControllerAdapter &controller, Json deployment = nullptr)
      : store_(store), critic_(critic), controller_(controller), pinned_deployment_(std::move(deployment)) {}
  Json activate();
  Json snapshot() const;
  bool decisions_suspended() const { return decisions_suspended_; }
  Json fallback(const std::string &reason);
  Json deactivate();
  Json step(const Observations &observations, double monotonic_s,
            bool fresh = true);
};
// Canonical route table; the singular field remains a legacy snapshot alias.
Json installed_recovery_routes(const Json &snapshot);

class ProfileRuntime {
  struct Route;
  const Store &store_;
  CriticAdapter &critic_;
  std::function<std::unique_ptr<ControllerAdapter>()> controller_factory_;
  std::map<std::string, std::unique_ptr<Route>> routes_;
  Json configured_ = nullptr, errors_ = Json::object();
  std::string active_;
  double next_recovery_s_ = 0;
  bool manually_disabled_ = false;
  Ns retry_after_ns_ = 0;
  std::uint64_t configuration_generation_ = 0;
  void reconcile();
  Json step_impl(const Observations &, double, bool);
public:
  std::string status = "disabled";
  ProfileRuntime(const Store &, CriticAdapter &, std::function<std::unique_ptr<ControllerAdapter>()>);
  ~ProfileRuntime();
  Json activate();
  Json deactivate();
  Json fallback(const std::string &);
  Json snapshot() const;
  bool decisions_suspended() const;
  Json step(const Observations &, double, bool fresh = true);
};
} // namespace harness::observation
