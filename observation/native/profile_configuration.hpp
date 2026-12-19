#pragma once
#include "common.hpp"
#include "runtime.hpp"
#include <algorithm>
#include <set>

namespace harness::observation {
inline Json proposition_meaning(const Json &p) {
  std::string description;
  for (const auto *key : {"boundary","condition","description","title"})
    if (p.contains(key) && p.at(key).is_string() && !p.at(key).get<std::string>().empty()) {
      description=p.at(key).get<std::string>();break;
    }
  return {{"description",description},{"context",p.value("context",std::string{})}};
}
inline Json recovery_selection(const Json &p) {
  Json result=Json::object();
  for (const auto *key : {"recovery_action","action_parameters","recovery","reentry","unknown_response","handback_mode"})
    if (p.contains(key)) result[key]=p.at(key);
  return result;
}
// Reconcile desired configuration atomically. Historical evidence, bundles and
// deployments remain auditable; a changed selection never inherits approval.
inline Json reconcile_profile_configuration(Json &s,const Json &p,const std::string &actor) {
  if (p.contains("robot_description")) {
    const auto &description=p.at("robot_description");
    require(description.is_object() && description.at("robot")==s.at("binding").at("robot") &&
      description.size()==3 && description.at("version").is_string() &&
      description.at("manifest_sha256").is_string() && description.at("manifest_sha256").get<std::string>().size()==64,
      "invalid synchronized robot-description reference");
  }
  const auto revision=p.at("configuration_revision");
  const auto &desired=p.at("propositions");
  require(revision.is_number_integer() && revision.get<Ns>()>=0,"invalid configuration revision");
  require(desired.is_object() && desired.size()<=4096 && encoded(p).size()<=262144,
          "invalid profile configuration");
  const auto previous=s.value("profile_configuration",Json::object());
  const auto old_revision=previous.value<Ns>("configuration_revision",-1);
  require(revision.get<Ns>()>=old_revision,"stale profile configuration");
  if (revision.get<Ns>()==old_revision)
    require(p==previous,"configuration revision reused with different content");
  const auto old_desired=previous.value("propositions",Json::object());
  const auto old=s.value("propositions",Json::object());
  Json next=Json::object(),modes=Json::object(),invalidated=Json::array();
  auto routes=installed_recovery_routes(s);
  const std::set<std::string> actions{"pause_reobserve","retreat_checkpoint","reset_end_effector",
    "unload_disengage","halt_until_operator"};
  for (const auto &[id,configured] : desired.items()) {
    require(!id.empty() && id.size()<=256 && configured.is_object(),"invalid configured proposition");
    require(!configured.contains("id") || configured.at("id")==id,"proposition identity differs");
    const auto meaning=proposition_meaning(configured);
    const auto description=required_text(meaning.at("description"),"proposition description");
    const auto mode=configured.value("execution_mode",std::string("shadow"));
    require(mode=="shadow" || mode=="online","invalid execution mode");
    const auto action=configured.value("recovery_action",std::string{});
    require(action.empty() || actions.contains(action),"unknown recovery action");
    Json value=old.value(id,Json::object());
    const bool created=value.empty();
    const bool meaning_changed=!created && (old_desired.contains(id)
      ? proposition_meaning(old_desired.at(id))!=meaning : value.at("description")!=description);
    const bool recovery_changed=old_desired.contains(id)
      ? recovery_selection(old_desired.at(id))!=recovery_selection(configured)
      : !value.value("recovery",Json(nullptr)).is_null();
    if (created) {
      Json roles=Json::array();
      for (const auto &topic : s.at("binding").at("topics"))
        if (topic.value("required",true) &&
            std::find(roles.begin(),roles.end(),topic.at("role"))==roles.end()) roles.push_back(topic.at("role"));
      require(!roles.empty(),"profile has no required modality roles");
      value={{"id",id},{"polarity","must_avoid"},{"created_by",actor},
        {"scope",{{"required_hz",1},{"max_input_age_ms",10000},{"required_roles",roles}}},
        {"snapshots",Json::array()},{"recovery",nullptr},{"candidate_threshold",0.95},
        {"detector_status","unconfigured"}};
    }
    if (meaning_changed || recovery_changed) {
      s["proposition_history"][id].push_back({{"configuration_revision",old_revision},{"proposition",old.at(id)}});
      value["recovery"]=nullptr;
      routes.erase(id);
      invalidated.push_back(id);
      if (meaning_changed) { value["snapshots"]=Json::array(); value["detector_status"]="unconfigured"; }
      // Old validation work cannot later reattach a superseded selection.
      for (const auto *group : {"jobs","bundles"})
        for (auto &entry : s[group]) {
          const auto failure=s.at("failures").value(entry.value("failure_id",std::string{}),Json::object());
          if (entry.value("proposition_id",failure.value("proposition_id",std::string{}))==id) entry["status"]="superseded";
        }
    }
    value["description"]=description;
    value["configuration"]=configured;
    value["recovery_action"]=action;
    next[id]=std::move(value); modes[id]=mode;
  }
  for (const auto &[id,value] : old.items()) if (!desired.contains(id)) {
    s["proposition_history"][id].push_back({{"configuration_revision",old_revision},{"proposition",value}});
    routes.erase(id); invalidated.push_back(id);
    for (const auto *group : {"jobs","bundles"})
      for (auto &entry : s[group]) {
        const auto failure=s.at("failures").value(entry.value("failure_id",std::string{}),Json::object());
        if (entry.value("proposition_id",failure.value("proposition_id",std::string{}))==id) entry["status"]="superseded";
      }
  }
  s["propositions"]=std::move(next); s["proposition_modes"]=std::move(modes);
  for (auto it=routes.begin();it!=routes.end();)
    if (!desired.contains(it.key())) it=routes.erase(it); else ++it;
  s["installed_deployments"]=routes;
  const auto installed=s.value("installed_deployment",Json(nullptr));
  bool retained=false;
  for (const auto &[id,deployment] : routes.items()) { (void)id; retained=retained || deployment==installed; }
  if (!retained) s["installed_deployment"]=routes.empty()?Json(nullptr):routes.begin().value();
  s["profile_configuration"]=p;
  return {{"configuration_revision",revision},{"proposition_count",desired.size()},
    {"invalidated_recoveries",invalidated},{"configuration_applied",true},{"actuation_authorized",false}};
}
}
