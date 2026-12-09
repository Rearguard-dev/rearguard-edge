#pragma once
#include "common.hpp"
#include <set>

namespace harness::observation {
// Execution topology is approved with the recovery, independently of the
// immutable observation/model binding. It cannot change model inputs.
inline Json resolve_execution_binding(const Json &input, const Json &contract) {
  if (!contract.contains("execution_binding")) return input;
  const auto &execution = contract.at("execution_binding");
  require(execution.is_object() && execution.value("schema_version",0) == 1 &&
    contract.at("execution_binding_hash").get<std::string>() == digest(execution), "execution binding identity differs");
  const std::set<std::string> allowed{"schema_version","controller_manager","nominal_controller",
    "recovery_controller","fallback_controller","recovery_adapters","recovery_environment"};
  Json result = input;
  for (const auto &[key,value] : execution.items()) {
    require(allowed.contains(key), "execution binding cannot replace observation inputs");
    if (key != "schema_version") {
      require(!input.contains(key) || input.at(key) == value, "execution binding conflicts with input binding");
      result[key] = value;
    }
  }
  for (const auto *key : {"controller_manager","nominal_controller","recovery_controller",
                         "fallback_controller","recovery_adapters","recovery_environment"})
    require(result.contains(key) && result.at(key).is_object(), "execution binding is incomplete");
  return result;
}
}
