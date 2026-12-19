#pragma once
#include "common.hpp"

namespace harness::observation {
inline std::string recovery_configuration_hash(const Json &proposition) {
  auto selected=proposition.at("configuration");selected.erase("execution_mode");
  return digest(selected);
}
inline std::string recovery_proposition(const Json &s,const Json &deployment) {
  if (deployment.value("source","")=="profile_configuration")
    return deployment.at("proposition_id").get<std::string>();
  return s.at("failures").at(deployment.at("failure_id").get<std::string>()).value("proposition_id",std::string{});
}
inline Json recovery_source_revision(const Json &s,const Json &deployment) {
  if (deployment.value("source","")=="profile_configuration") return deployment.at("selection_hash");
  return s.at("failures").at(deployment.at("failure_id").get<std::string>()).at("guidance_revision");
}
// A built-in action is authorized by its exact saved selection and qualified
// installation, independently of the incident-review workflow retained below.
inline void validate_recovery_source(const Json &s,const Json &d,const Json &b) {
  if (d.value("source","")=="profile_configuration") {
    const auto &p=s.at("propositions").at(d.at("proposition_id").get<std::string>());
    require(b.at("source")=="profile_configuration" && b.at("proposition_id")==d.at("proposition_id") &&
      b.at("selection_hash")==d.at("selection_hash") &&
      d.at("selection_hash")==recovery_configuration_hash(p) &&
      b.at("controller_id")==d.at("controller_id") &&
      b.at("workcell_hash")==d.at("workcell_hash") &&
      b.at("content").at("contract").at("selected_recovery_action")==p.at("recovery_action"),
      "configured recovery selection or qualified controller changed");
  } else {
    const auto &f=s.at("failures").at(d.at("failure_id").get<std::string>());
    require(b.at("failure_id")==d.at("failure_id") && b.at("guidance_revision")==f.at("guidance_revision"),
      "recovery guidance changed");
  }
}
}
