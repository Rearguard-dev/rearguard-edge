#pragma once
#include "execution_binding.hpp"
#include "runtime.hpp"
#include "recovery_routes.hpp"
#include <algorithm>

namespace harness::observation {
// Installation is a projection of approved workflow state, never an approval.
// All online propositions must use one physical command arbiter on this robot.
inline Json recovery_installation(const Json &s) {
  Json result = {{"schema_version",1},{"kind","recovery_installation"},
    {"profile_id",s.at("profile_id")},{"profile_revision",s.at("revision")},
    {"binding_hash",s.at("binding_hash")},{"status","shadow"},
    {"deployments",Json::object()},{"blockers",Json::array()},
    {"configuration_revision",s.value("profile_configuration",Json::object()).value("configuration_revision",Json(nullptr))},
    {"preparation",s.value("recovery_preparation",Json::object())}};
  result["robot_description_requirement"]=s.value("profile_configuration",Json::object()).value("robot_description",Json(nullptr));
  result["robot_description"]=s.value("robot_description",Json(nullptr));
  result["binding"]=s.at("binding"); // disarmed hardware bootstrap input
  const auto installed = installed_recovery_routes(s);
  const auto modes = s.value("proposition_modes",Json::object());
  std::set<std::string> online;
  for (const auto &[id,mode] : modes.items()) if (mode == "online") online.insert(id);
  if (!s.contains("proposition_modes"))
    for (const auto &[id,d] : installed.items()) { (void)d; online.insert(id); }
  Json selected = nullptr;
  const bool awaiting_so101_provisioning = s.contains("profile_configuration") &&
    s.at("binding").value("robot", "") == "so101" && !s.contains("control_provisioning") &&
    std::any_of(online.begin(), online.end(), [&](const auto &id) { return !installed.contains(id); });
  if (awaiting_so101_provisioning)
    result["blockers"].push_back("Waiting for the disarmed SO101 driver to publish controller provisioning after motor-bus connection and calibration");
  for (const auto &id : online) {
    try {
      const auto failures=s.value("controller_route_blockers",Json::object());
      if (!installed.contains(id) && failures.contains(id))
        throw std::runtime_error(id+": "+failures.at(id).get<std::string>());
      if (!installed.contains(id) && failures.contains("installation"))
        throw std::runtime_error(failures.at("installation").dump());
      if (!installed.contains(id) && awaiting_so101_provisioning) continue;
      require(installed.contains(id), "no installed approved recovery for " + id);
      const auto &d = s.at("deployments").at(installed.at(id).get<std::string>());
      const auto &b = s.at("bundles").at(d.at("bundle_id").get<std::string>());
      validate_recovery_source(s,d,b);
      require(b.at("status") == "approved" &&
        b.at("content_hash") == d.at("content_hash") && digest(b.at("content")) == b.at("content_hash").get<std::string>() &&
        b.at("content").at("binding_hash") == s.at("binding_hash"), "recovery approval is stale for " + id);
      const auto &link = s.at("propositions").at(id).at("recovery");
      require(link.at("bundle_id") == b.at("id") && link.at("content_hash") == b.at("content_hash"),
        "approved recovery attachment differs for " + id);
      const auto &contract = b.at("content").at("contract");
      require(contract.value("exit_gate",Json::object()).value("kind",std::string{})!="proposition_clear",
        "recovery completion must use measured workcell readiness, independently of suspended failure inference");
      (void)resolve_execution_binding(s.at("binding"),contract);
      require(contract.contains("execution_binding"), "automatic installation requires an execution overlay");
      if (selected.is_null()) selected = contract;
      require(contract.at("execution_binding_hash") == selected.at("execution_binding_hash"),
        "online recoveries disagree on physical controller topology");
      result["deployments"][id] = d.at("id");
    } catch (const std::exception &error) { result["blockers"].push_back(error.what()); }
  }
  if (!online.empty()) {
    result["status"] = result["blockers"].empty() ? "installed" : "blocked";
    if (result["status"] == "installed") {
      result["snapshot"] = {{"binding",s.at("binding")},{"binding_hash",s.at("binding_hash")},
        {"execution_binding",selected.at("execution_binding")},
        {"execution_binding_hash",selected.at("execution_binding_hash")},
        {"managed_installation",{{"profile_id",s.at("profile_id")},{"deployments",result.at("deployments")}}}};
    }
  }
  return result;
}

inline constexpr Ns kEnforcementWorkcellAgeNs = 100000000LL;

// Keep the decision timestamp on the wire and check freshness again before publish.
inline Json enforcement_lease(const Json &installation, const Json &runtime, bool fresh,
                              Ns now, const std::string &observer, std::optional<Ns> publish_at = std::nullopt) {
  Json result = {{"schema_version",1},{"kind","enforcement_lease"},
    {"profile_id",installation.at("profile_id")},{"binding_hash",installation.at("binding_hash")},
    {"deployments",installation.at("deployments")},{"observer_id",observer},{"t_ns",now},
    {"ready",false},{"entry_ready",false}};
  if (installation.value("status","") != "installed") return result;
  result["execution_binding_hash"] = installation.at("snapshot").at("execution_binding_hash");
  try {
    const auto emitted_at = publish_at.value_or(now);
    require(emitted_at >= now && emitted_at-now <= kEnforcementWorkcellAgeNs,
      "observer decision expired before lease publication");
    require(fresh && !installation.at("deployments").empty() &&
      runtime.at("profile_revision") == installation.at("profile_revision") &&
      (runtime.at("status") == "nominal" || runtime.at("status") == "recovering") &&
      runtime.at("route_errors").empty(), "runtime is not enforcing");
    bool entry_ready = true;
    for (const auto &[id,deployment] : installation.at("deployments").items()) {
      const auto &route = runtime.at("routes").at(id);
      require(route.at("deployment_id") == deployment && route.at("critic_ready") == true &&
        route.at("controller_ready") == true &&
        (route.at("status") == "nominal" || route.at("status") == "recovering"), "route is not active");
      entry_ready = entry_ready && route.value("controller_entry_ready",false);
      const auto &state = route.at("recovery").at("workcell_state");
      require(state.is_object() && state.at("t_ns").get<Ns>() <= now &&
        emitted_at-state.at("t_ns").get<Ns>() <= kEnforcementWorkcellAgeNs &&
        !state.value("scene_revision","").empty(), "workcell facts are unavailable");
    }
    result["ready"] = true;
    result["entry_ready"] = entry_ready;
  } catch (const std::exception &error) { result["reason"] = error.what(); }
  return result;
}
} // namespace harness::observation
