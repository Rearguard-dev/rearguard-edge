#pragma once
#include "store.hpp"
#include "execution_binding.hpp"
#include "profile_configuration.hpp"
#include "recovery_routes.hpp"
#include "history_recovery.hpp"
#include "recovery_library.hpp"
#ifdef HARNESS_WITH_RECOVERY_ROS
#include "ros_library_recovery.hpp"
#endif

namespace harness::observation {
inline Json reconcile_controller_routes(Json &s,const Json &input,const Store &store) {
  const auto &provision=input.at("provisioning");
  require(provision.at("kind")=="so101_control_provisioning" && provision.at("schema_version")==1 &&
    provision.at("profile_id")==s.at("profile_id") && provision.at("binding_hash")==s.at("binding_hash"),
    "control provisioning belongs to a different profile or robot");
  s["control_provisioning"]=provision;
  Json blockers=Json::object(),installed=Json::object();
  if (!provision.value("ready_for_routes",false)) {
    auto routes=installed_recovery_routes(s);
    for (auto it=routes.begin();it!=routes.end();) {
      const auto &deployment=s.at("deployments").at(it.value().get<std::string>());
      if (deployment.value("source","")=="profile_configuration") it=routes.erase(it);else ++it;
    }
    s["installed_deployments"]=routes;s["installed_deployment"]=routes.empty()?Json(nullptr):routes.begin().value();
    s["controller_route_blockers"]={{"installation",provision.at("blockers")}};
    return {{"installed",installed},{"blockers",s.at("controller_route_blockers")}};
  }
  const auto &snapshot=provision.at("snapshot");
  require(snapshot.at("binding")==s.at("binding") && snapshot.at("binding_hash")==s.at("binding_hash"),"provisioned observation binding differs");
  const auto execution=resolve_execution_binding(s.at("binding"),snapshot);
  const auto &environment=execution.at("recovery_environment");
  require(digest(provision.at("calibration"))==environment.at("calibration_sha256").get<std::string>(),"provisioned calibration identity differs");
  if (provision.value("installation_kind","")=="bounded_measured") {
    const auto &description=provision.at("robot_description");
    require(description.at("robot")=="so101" &&
      file_hash(description.at("manifest_path").get<std::string>())==description.at("manifest_sha256").get<std::string>() &&
      file_hash(description.at("path").get<std::string>())==description.at("urdf_sha256").get<std::string>(),
      "installed robot-description artifact changed");
    const auto requirement=s.value("profile_configuration",Json::object()).value("robot_description",Json(nullptr));
    if (!requirement.is_null())
      for (const auto *key : {"robot","version","manifest_sha256"})
        require(requirement.at(key)==description.at(key),"robot description differs from synchronized profile");
    const auto &h=execution.at("recovery_adapters").at("history");
    require(h.at("mode")=="bounded_measured" && h.at("max_excursion_rad").get<double>()>0 &&
      h.at("max_excursion_rad").get<double>()<=.5 && h.at("max_duration_s").get<double>()>0 &&
      h.at("max_duration_s").get<double>()<=30 &&
      environment.at("workcell").at("facts_mode")=="bounded_measured" &&
      environment.at("workcell").at("workspace_collision_checked")==false &&
      environment.at("workcell").at("robot_description")==description &&
      provision.at("site_config_sha256")==digest(snapshot.at("execution_binding")),
      "bounded recovery envelope or robot description differs");
    s["robot_description"]=description;
  } else {
    const auto site_path=fs::path(provision.at("site_config_path").get<std::string>());
    require(file_hash(site_path)==provision.at("site_config_sha256").get<std::string>(),"qualified workcell configuration changed");
    const auto site=read_json(site_path);
    require(site.at("qualification")==provision.at("qualification") && site.at("qualification").at("scope")=="physical_workcell",
      "workcell qualification differs");
    required_text(site.at("qualification").at("reviewer"),"physical workspace qualification reviewer");
    const auto &planner=environment.at("workcell").at("planner");
    require(file_hash(planner.at("parameters_file").get<std::string>())==planner.at("sha256").get<std::string>(),"qualified planner artifact changed");
  }
  const auto physical=input.value("physical_model",Json(nullptr));
  Json manifest;fs::path model_path;std::string model_error;
  try {
  require(physical.is_object() && physical.value("admitted",false) && physical.at("profile_id")==s.at("profile_id") &&
    physical.at("binding_hash")==s.at("binding_hash"),"this robot's physical decision model is not loaded");
  model_path=fs::path(physical.at("path").get<std::string>());
  manifest=read_json(model_path/"manifest.json");
  require(manifest.value("trained",false) && manifest.value("tensor_contract_version",0)==2 &&
    physical.at("files").size()==6,"a verified physical decision model bundle is required");
  std::set<std::string> files;
  for (const auto &file : physical.at("files")) {
    const auto name=file.at("name").get<std::string>();
    require(std::set<std::string>{"manifest.json","vision.onnx","sensor.onnx","embodiment.onnx","fusion.onnx","decision.onnx"}.contains(name) &&
      files.insert(name).second &&
      file_hash(model_path/name)==file.at("sha256").get<std::string>(),"decision model artifact changed");
  }
  } catch (const std::exception &error) {
    // Controller wiring and preparation are independent of detector training.
    // Keep the valid provisioning input so preparation can compile the shared
    // action, while refusing any decision route without a verified model.
    model_error=error.what();
  }
  const auto build=store.root/"controller-build";fs::create_directories(build);
  const auto artifact=[&](const Json &body,const std::string &kind) {
    const auto path=build/(digest(body)+".json");atomic_json(path,body);
    return store.import_artifact(path,kind);
  };
  auto routes=installed_recovery_routes(s);
  for (const auto &[id,proposition] : s.at("propositions").items()) {
    try {
      const auto action=proposition.at("recovery_action").get<std::string>();
      require(action=="retreat_checkpoint","installed automatic action compiler does not support this selected action");
      require(proposition.at("configuration").value("action_parameters",Json::object()).empty(),"unvalidated retreat parameter overrides are not supported");
      require(model_error.empty(),"Decision route unavailable: "+model_error);
      const auto active=physical.at("active_proposition_ids");
      require(std::find(active.begin(),active.end(),Json(id))!=active.end(),"decision model does not cover this proposition; controller preparation is independent");
      Json definition=nullptr;
      for (const auto &head : manifest.at("propositions")) if (head.at("id")==id) definition=head;
      require(definition.is_object() && definition.at("definition")==proposition.at("description"),"decision proposition definition differs from the saved profile");
      require(definition.value("context",std::string{})==proposition.at("configuration").value("context",std::string{}),"decision proposition context differs from the saved profile");
      Json gate={{"kind","workcell_ready"},{"proposition_id",id},{"query_id","physical_ready"},
        {"predicate_id","physical_ready"},{"recovery_id",action},{"threshold",.5},{"max_age_ms",100},{"persistence_ms",500}};
      Json contract={{"evidence_class",id},{"entry_predicate","recovery_entry"},{"completion_predicate","physical_ready"},
        {"exit_gate",gate},{"fallback","hold"},{"controller_id",execution.at("recovery_controller").at("id")},
        {"selected_recovery_action",action},{"confidence_min",physical.value("runtime_policy",Json::object()).value("candidate_threshold",.9)},
        {"timeout_ms",90000},{"retry_budget",0},{"execution_binding",snapshot.at("execution_binding")},
        {"execution_binding_hash",snapshot.at("execution_binding_hash")}};
#ifdef HARNESS_WITH_RECOVERY_ROS
      static const Json implementations=installed_recovery_implementations("/proc/self/exe");
      const auto recipe=automatic_history_retreat_recipe(s.at("binding"),contract,implementations);
      (void)compile_recovery_recipe(recipe,s.at("binding"),contract);
      const auto recovery=artifact(recipe,"recovery_model");
      const auto controller_id="controller-"+digest(recipe);
#else
      throw std::runtime_error("ROS recovery action compiler is unavailable in this build");
      const Json recovery=nullptr;const std::string controller_id;
#endif
      Json reference={{"schema_version",1},{"kind","physical_critic_reference"},{"model_id",physical.at("model_id")},
        {"profile_id",s.at("profile_id")},{"binding_hash",s.at("binding_hash")},
        {"manifest_sha256",file_hash(model_path/"manifest.json")},{"proposition_id",id},
        {"proposition_hash",digest(definition)},{"exit_gate",gate}};
      const auto selection=recovery_configuration_hash(proposition);
      Json content={{"kind","recovery_action_library"},{"binding_hash",s.at("binding_hash")},
        {"selection_hash",selection},{"installation_qualification",provision.at("site_config_sha256")},
        {"generator","installed_embodiment_action_compiler"},{"critic",artifact(reference,"critic_model")},
        {"recovery",recovery},{"contract",contract}};
      const auto hash=digest(content),bundle_id="b-"+hash,deployment_id="d-"+hash;
      Json source={{"source","profile_configuration"},{"proposition_id",id},{"selection_hash",selection},
        {"controller_id",controller_id},{"workcell_hash",provision.at("site_config_sha256")}};
      auto bundle=source;bundle.update({{"id",bundle_id},{"content",content},{"content_hash",hash},
        {"status","approved"},{"approval_source","saved_profile_action_and_qualified_workcell"}});
      auto deployment=source;deployment.update({{"id",deployment_id},{"bundle_id",bundle_id},
        {"content_hash",hash},{"installed_by","installed_controller_reconciler"},{"status","installed_not_enforcing"}});
      s["bundles"][bundle_id]=bundle;s["deployments"][deployment_id]=deployment;routes[id]=deployment_id;
      s["propositions"][id]["recovery"]={{"bundle_id",bundle_id},{"content_hash",hash}};
      installed[id]=deployment_id;
    } catch (const std::exception &error) {
      blockers[id]=error.what();
      if (routes.contains(id) && s.at("deployments").at(routes.at(id).get<std::string>()).value("source","")=="profile_configuration")
        routes.erase(id);
    }
  }
  s["installed_deployments"]=routes;
  s["installed_deployment"]=routes.empty()?Json(nullptr):routes.begin().value();
  s["controller_route_blockers"]=blockers;
  return {{"installed",installed},{"blockers",blockers}};
}
}
