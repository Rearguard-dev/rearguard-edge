#include "recovery_installation.hpp"
#include <iostream>
using namespace harness::observation;
namespace {
void check(bool v) { require(v,"recovery installation regression"); }
Json profile() {
  Json binding = {{"joint_order",{"j1"}},{"command_interface","position"}};
  Json execution = {{"schema_version",1},{"controller_manager",Json::object()},
    {"nominal_controller",Json::object()},{"recovery_controller",Json::object()},
    {"fallback_controller",Json::object()},{"recovery_adapters",Json::object()},
    {"recovery_environment",Json::object()}};
  Json content = {{"binding_hash",digest(binding)},{"contract",{
    {"execution_binding",execution},{"execution_binding_hash",digest(execution)}}}};
  return {{"profile_id","p1"},{"revision",7},{"binding",binding},{"binding_hash",digest(binding)},
    {"installed_deployments",{{"grasp","d1"}}},{"proposition_modes",{{"grasp","online"}}},
    {"deployments",{{"d1",{{"id","d1"},{"bundle_id","b1"},{"failure_id","f1"},{"content_hash",digest(content)}}}}},
    {"failures",{{"f1",{{"guidance_revision",2}}}}},
    {"bundles",{{"b1",{{"id","b1"},{"failure_id","f1"},{"status","approved"},{"guidance_revision",2},
      {"content",content},{"content_hash",digest(content)}}}}},
    {"propositions",{{"grasp",{{"recovery",{{"bundle_id","b1"},{"content_hash",digest(content)}}}}}}}};
}
}
int main() {
  auto p = profile();
  auto installed = recovery_installation(p);
  check(installed.at("status") == "installed");
  check(installed.at("snapshot").at("binding") == p.at("binding"));
  check(installed.at("snapshot").at("managed_installation").at("deployments") == p.at("installed_deployments"));
  auto shadow = p; shadow["proposition_modes"]["grasp"] = "shadow";
  check(recovery_installation(shadow).at("status") == "shadow");
  for (int fault=0;fault<5;++fault) {
    auto bad = p;
    if (fault == 0) bad["installed_deployments"] = Json::object();
    if (fault == 1) bad["bundles"]["b1"]["status"] = "pending_approval";
    if (fault == 2) bad["failures"]["f1"]["guidance_revision"] = 3;
    if (fault == 3) bad["bundles"]["b1"]["content"]["binding_hash"] = "tampered";
    if (fault == 4) bad["propositions"]["grasp"]["recovery"]["content_hash"] = "wrong";
    const auto report = recovery_installation(bad);
    check(report.at("status") == "blocked" && !report.contains("snapshot") && !report.at("blockers").empty());
  }
  auto missing = p; missing["proposition_modes"]["another"] = "online";
  check(recovery_installation(missing).at("status") == "blocked");
  auto bootstrap = p;
  bootstrap["binding"]["robot"] = "so101";
  bootstrap["profile_configuration"] = Json::object();
  bootstrap["installed_deployments"] = Json::object();
  const auto pending = recovery_installation(bootstrap);
  check(pending.at("status") == "blocked" && !pending.contains("snapshot"));
  check(pending.at("blockers").at(0).get<std::string>().find("motor-bus connection and calibration") != std::string::npos);
  Json runtime = {{"profile_revision",7},{"status","nominal"},{"route_errors",Json::object()},
    {"routes",{{"grasp",{{"deployment_id","d1"},{"status","nominal"},
      {"critic_ready",true},{"controller_ready",true},{"controller_entry_ready",true},
      {"recovery",{{"workcell_state",{{"t_ns",1000000000},{"scene_revision","scene1"}}}}}}}}}};
  check(enforcement_lease(installed,runtime,true,1000000000,"observer").at("ready") == true);
  check(enforcement_lease(installed,runtime,true,1000000000,"observer").at("entry_ready") == true);
  auto awaiting_rearm = runtime;awaiting_rearm["routes"]["grasp"]["controller_entry_ready"] = false;
  check(enforcement_lease(installed,awaiting_rearm,true,1000000000,"observer").at("ready") == true);
  check(enforcement_lease(installed,awaiting_rearm,true,1000000000,"observer").at("entry_ready") == false);
  check(enforcement_lease(installed,runtime,false,1000000000,"observer").at("ready") == false);
  check(enforcement_lease(installed,runtime,true,1200000000,"observer").at("ready") == false);
  check(enforcement_lease(installed,runtime,true,1040000000,"observer",1070000000).at("ready") == true);
  check(enforcement_lease(installed,runtime,true,1040000000,"observer",1100000001).at("ready") == false);
  check(enforcement_lease(installed,runtime,true,1040000000,"observer",1039999999).at("ready") == false);
  for (const auto *key : {"deployment_id","critic_ready","controller_ready","status"}) {
    auto bad = runtime; bad["routes"]["grasp"].erase(key);
    check(enforcement_lease(installed,bad,true,1000000000,"observer").at("ready") == false);
  }
  runtime["route_errors"]["another"] = "missing controller";
  check(enforcement_lease(installed,runtime,true,1000000000,"observer").at("ready") == false);
  std::cout << "approved installation and native enforcement lease checks passed\n";
}
