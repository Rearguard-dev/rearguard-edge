// Limits/poses here are synthetic test values, never hardware defaults.
#include "recovery_adapters.hpp"
#include "controller_handover.hpp"
#include <algorithm>
#include <iostream>
#include <limits>
#include <set>
#include <utility>
using namespace harness::observation;
namespace {
unsigned checks = 0;
void check(bool value, const char *message) { ++checks; require(value, message); }
struct Transport final : RecoveryActionTransport {
  struct Sent { RecoveryBackend backend; std::string endpoint; Json request; std::string id; };
  std::vector<Sent> sent;
  std::map<std::string, ActionReply> replies;
  std::set<RecoveryBackend> unavailable;
  unsigned cancels = 0;
  bool available(RecoveryBackend backend, const std::string &) const override { return !unavailable.contains(backend); }
  std::string send(RecoveryBackend backend, const std::string &endpoint, const Json &request) override {
    const auto id = std::to_string(sent.size());
    sent.push_back({backend, endpoint, request, id}); replies[id] = {}; return id;
  }
  ActionReply poll(const std::string &id) override { return replies.at(id); }
  void cancel(const std::string &) override { ++cancels; }
  void finish(ActionState state, Json result = Json::object()) { replies.at(sent.back().id) = {state, std::move(result)}; }
};
struct Environment final : RecoveryEnvironment {
  Json state, ack, transaction;
  Observations obs;
  std::set<std::string> owned = {"arm", "tool", "base"};
  bool qualified = true, completion = true, quiet = true;
  bool measured_available = true;
  Json encoder_batch;
  unsigned preparations = 0, commits = 0;
  bool contact_started = false, contact_stopped = false;
  std::string contact_result = "running";
  bool configure(const RecoveryRecipe &, const Json &, const Json &) override { return qualified; }
  void observe(const Observations &value) override {
    obs = value; state["epoch"] = obs.epoch; state["t_ns"] = obs.receipt_ros_ns;
  }
  RecoveryEvidence test(const std::string &predicate) override {
    return {true, predicate != "complete" || completion, obs.epoch, obs.receipt_ros_ns, state.at("scene_revision")};
  }
  Json measured_state() const override { return measured_available ? state : Json(nullptr); }
  Json take_joint_history(Ns) override { return std::exchange(encoder_batch, Json(nullptr)); }
  bool owns(const std::string &resource) const override { return owned.contains(resource); }
  bool quiescent() const override { return quiet; }
  bool prepare_client(const Json &t, const Json &) override { ++preparations; transaction = t; return true; }
  Json client_acknowledgement() override { return ack; }
  bool validate_candidate(const Json &t, const Json &) override { return t == transaction; }
  bool commit_candidate(const Json &t) override { ++commits; return t == transaction; }
  bool start_contact(const RecoveryStage &) override { contact_started = true; return true; }
  std::string poll_contact() override { return contact_result; }
  bool contact_quiescent() override { return contact_stopped; }
};
struct Authority final : ControllerAuthority {
  unsigned acquisitions = 0, releases = 0;
  Environment &environment;
  bool locked = false;
  explicit Authority(Environment &e) : environment(e) {}
  bool ready() const override { return true; }
  bool configure(const Json &, const Json &) override { return true; }
  bool acquire() override { ++acquisitions; locked = true; environment.owned = {"arm", "tool", "base"}; return true; }
  bool recovery_owns_commands() override { return locked; }
  bool release() override { ++releases; locked = false; environment.owned.clear(); return true; }
  bool nominal_owns_commands() override { return !locked; }
  bool hold(const std::string &) override { locked = true; return true; }
};
struct Fixture {
  std::string family, model;
  std::vector<std::string> joints;
  Json binding, contract, manifest;
  RecoveryRecipe recipe;
  Transport transport;
  Environment environment;
  std::map<std::string, std::string> hashes;
  AdapterRecoveryLibraryPort port;
  Fixture(std::string robot, std::string variant, std::vector<std::string> names)
      : family(std::move(robot)), model(std::move(variant)), joints(std::move(names)),
        hashes({{"qualified_contact_exit_v1", std::string(64, 'f')}, {"operator_halt_v1", std::string(64, 'e')}, {"pause_condition_v1", std::string(64, 'a')},
                {"bounded_history_retreat_v1", std::string(64, '9')}, {"bounded_history_realign_v1", std::string(64, '0')},
                {"measured_history_retreat_v1", std::string(64, '7')}, {"measured_history_realign_v1", std::string(64, '8')},
                {"moveit_joint_checkpoint_v1", std::string(64, 'b')},
                {"gripper_gap_v1", std::string(64, 'c')}, {"nav2_pose_checkpoint_v1", std::string(64, 'd')}}),
        port(transport, environment, hashes) {
    const auto n = joints.size();
    auto observed = joints; observed.push_back("test_gripper_joint");
    binding = {{"joint_order", observed}, {"recovery_controller", {{"id", "rearguard_recovery"}}},
      {"recovery_adapters", {{"schema_version", 1}, {"robot_family", family}, {"robot_model", model},
        {"arm", {{"joint_order", joints}, {"resource", "arm"}, {"units", "rad"},
          {"lower", std::vector<double>(n, -1)}, {"upper", std::vector<double>(n, 1)},
          {"velocity", std::vector<double>(n, 1)}, {"acceleration", std::vector<double>(n, 2)},
          {"start_tolerance", 0.01}, {"goal_tolerance", 0.01}, {"stopped_velocity", 0.01},
          {"checkpoints", {{"approach", std::vector<double>(n, 0.1)}}},
          {"trajectory_action", "/rearguard_recovery/follow_joint_trajectory"}}},
        {"moveit", {{"action", "/move_action"}, {"group", "test_arm"}, {"pipeline", "ompl"},
          {"planner", "RRTConnectkConfigDefault"}, {"planning_time_s", 0.2},
          {"velocity_scale", 0.25}, {"acceleration_scale", 0.25}}},
        {"tool", {{"action", "/rearguard_tool/gripper_cmd"}, {"resource", "tool"}, {"units", "m"},
          {"min_gap", 0}, {"max_gap", 0.04}, {"max_effort", 5}, {"tolerance", 0.001}}}}}};
    contract = {{"controller_id", "rearguard_recovery"}, {"retry_budget", 0}, {"timeout_ms", 15000}};
    manifest = {{"schema_version", 1}, {"kind", "recovery_action_library"}, {"id", "test_recipe"}, {"version", "1"},
      {"binding_hash", digest(binding)}, {"controller_id", "rearguard_recovery"}, {"rearm_predicate", "cleared"},
      {"handback", {{"readiness_predicate", "physical"}, {"max_age_ms", 100}, {"stability_ms", 0}, {"timeout_ms", 1000}}},
      {"stages", Json::array()}};
    add("pause_reobserve", "pause_condition_v1", Json::object());
    add("retreat_checkpoint", "moveit_joint_checkpoint_v1", {{"checkpoint", "approach"}});
    add("reset_end_effector", "gripper_gap_v1", {{"operation", "set_gap"}, {"gap_m", 0.02}, {"max_effort_n", 2}});
    environment.state = {{"epoch", 1}, {"t_ns", 1000000000}, {"scene_revision", "scene-1"},
      {"arm_positions", std::vector<double>(n, 0)}, {"arm_velocities", std::vector<double>(n, 0)},
      {"disengaged", true}, {"payload_modelled", true}};
  }
  void add(const std::string &action, const std::string &capability, Json parameters) {
    manifest["stages"].push_back({{"id", std::to_string(manifest["stages"].size())}, {"action", action},
      {"capability", capability}, {"implementation_hash", hashes.at(capability)}, {"parameters", parameters},
      {"entry_predicate", "entry"}, {"completion_predicate", "complete"}, {"timeout_ms", 3000}});
  }
  bool configure() {
    manifest["binding_hash"] = digest(binding);
    recipe = compile_recovery_recipe(manifest, binding, contract);
    const bool result = port.configure(recipe, binding, contract);
    observe(); return result;
  }
  void observe() { Observations o; o.epoch = 1; o.receipt_ros_ns = 1000000000; port.observe(o); }
  Json plan() const {
    const auto n = joints.size();
    return {{"joint_order", joints}, {"points", Json::array({
      {{"positions", std::vector<double>(n, 0)}, {"velocities", std::vector<double>(n, 0)},
       {"accelerations", std::vector<double>(n, 0)}, {"time_s", 0}},
      {{"positions", std::vector<double>(n, 0.1)}, {"velocities", std::vector<double>(n, 0)},
       {"accelerations", std::vector<double>(n, 0)}, {"time_s", 2}}})}};
  }
  void start_moveit() {
    check(configure(), "adapter binding prepares");
    check(port.start(recipe.stages[1]), "MoveIt plan starts");
    check(transport.sent.size() == 1 && transport.sent.back().backend == RecoveryBackend::moveit_plan,
          "planning cannot directly execute a trajectory");
    check(transport.sent.back().request.at("start").size() == joints.size() &&
          transport.sent.back().request.at("joint_order") == joints, "per-arm axes, order and current state are explicit");
  }
};
template <class Fn> void each_arm(Fn fn) {
  Fixture so("so101", "so101", {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"}); fn(so);
  Fixture piper("agilex_piper", "piper", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}); fn(piper);
}
void automatic_history_tests() {
  for (int fault=0;fault<4;++fault) {
    Fixture f("so101","so101",{"shoulder_pan","shoulder_lift","elbow_flex","wrist_flex","wrist_roll"});
    f.binding["recovery_adapters"]["arm"].erase("checkpoints");
    f.binding["recovery_adapters"]["moveit"]["state_validity_service"]="/test/check_state_validity";
    f.contract["timeout_ms"]=90000;
    f.manifest=automatic_history_retreat_recipe(f.binding,f.contract,f.hashes);
    check(f.configure(),"automatic recipe prepares without any named checkpoint");
    check(!f.port.can_begin_episode(),"cold history cannot trigger recovery");
    for (Ns i=0;i<=120;++i) {
      f.environment.state["arm_positions"]=std::vector<double>(5,static_cast<double>(i)*.0015);
      Observations o; o.epoch=1;o.receipt_ros_ns=2000000000LL+i*50000000LL;f.port.observe(o);
    }
    check(f.port.can_begin_episode() && f.port.begin_episode(),"trigger freezes measured five-second reference");
    check(f.port.state_report().at("automatic_retreat").at("reference_ns")==8000000000LL,"reference is trigger time");
    check(f.port.start(f.recipe.stages[1]),"automatic retreat submits path validation first");
    const auto request=f.transport.sent.back().request;
    check(f.transport.sent.back().backend==RecoveryBackend::validate_trajectory,"history cannot bypass collision validation");
    const auto path=request.at("trajectory");
    check(std::abs(path.at("points").back().at("positions")[0].get<double>()-.03)<1e-10,
          "automatically selected target is five seconds before trigger");
    Json receipt={{"valid",true},{"trajectory_hash",digest(path)},{"scene_revision","scene-1"}};
    if (fault==1) receipt["trajectory_hash"]=std::string(64,'0');
    if (fault==2) f.environment.state["scene_revision"]="scene-2";
    if (fault==3) receipt["valid"]=false;
    f.transport.finish(ActionState::succeeded,receipt);
    if (fault) {
      check(f.port.poll()=="failed" && f.transport.sent.size()==1,"invalid or stale path cannot execute");continue;
    }
    check(f.port.poll()=="running" && f.transport.sent.back().backend==RecoveryBackend::joint_trajectory &&
          f.transport.sent.back().request==path,"only the exact validated arm path executes");
    for (Ns i=1;i<=120;++i) {
      f.environment.state["arm_positions"]=std::vector<double>(5,.18-static_cast<double>(i)*.00125);
      Observations o;o.epoch=1;o.receipt_ros_ns=8000000000LL+i*50000000LL;f.port.observe(o);
    }
    f.transport.finish(ActionState::succeeded);check(f.port.poll()=="succeeded","retreat terminal result");
    check(f.port.start(f.recipe.stages[2]),"re-alignment uses frozen approach history");
    const auto aligned=f.transport.sent.back().request.at("trajectory");
    check(std::abs(aligned.at("points").back().at("positions")[0].get<double>()-.045)<1e-10,
          "alignment advances only half a second along the original approach");
  }
}
void bounded_history_tests() {
  for (int fault=0;fault<7;++fault) {
    Fixture f("so101","so101",{"shoulder_pan","shoulder_lift","elbow_flex","wrist_flex","wrist_roll"});
    f.binding["recovery_adapters"].erase("moveit");
    f.binding["recovery_adapters"]["history"]={{"mode","bounded_measured"},{"max_excursion_rad",.5},{"max_duration_s",30}};
    if (fault==5) f.binding["recovery_adapters"]["history"]["max_excursion_rad"]=.001;
    if (fault==6) f.binding["recovery_adapters"]["history"]["max_duration_s"]=.1;
    f.contract["timeout_ms"]=90000;
    f.manifest=automatic_history_retreat_recipe(f.binding,f.contract,f.hashes);
    check(f.manifest.at("stages")[1].at("capability")=="bounded_history_retreat_v1","distinct capability cannot claim scene validation");
    check(f.configure(),"bounded recipe prepares without MoveIt or a workspace model");
    f.environment.state.update({{"motion_scope","bounded_measured"},{"workspace_collision_checked",false},
      {"control_valid",true},{"disengaged",false},{"payload_modelled",false}});
    check(!f.port.can_begin_episode(),"bounded recovery cannot invent cold history");
    for (Ns i=0;i<=120;++i) {
      f.environment.state["arm_positions"]=std::vector<double>(5,static_cast<double>(i)*.0015);
      f.environment.measured_available = i != 60;
      Observations o;o.epoch=1;o.receipt_ros_ns=2000000000LL+i*50000000LL;f.port.observe(o);
      if (i == 60) check(!f.port.can_begin_episode(),"missing current evidence cannot authorize entry");
    }
    if (fault==5) {
      check(!f.port.begin_episode() && f.transport.sent.empty(),"too little admissible continuous approach cannot invent a retreat");continue;
    }
    check(f.port.begin_episode(),"bounded episode freezes real measured history");
    if (fault==1) f.environment.state["control_valid"]=false;
    if (fault==2) f.environment.state["workspace_collision_checked"]=true;
    if (fault==3) f.environment.state["motion_scope"]="scene_checked";
    if (fault && fault<4) {
      check(!f.port.start(f.recipe.stages[1]) && f.transport.sent.empty(),"incorrect bounded evidence cannot start motion");continue;
    }
    if (fault>=5) {
      check(!f.port.start(f.recipe.stages[1]) && f.transport.sent.empty(),"oversized bounded history cannot execute");continue;
    }
    check(f.port.start(f.recipe.stages[1]),"bounded history starts guarded recovery trajectory");
    check(f.transport.sent.size()==1 && f.transport.sent.back().backend==RecoveryBackend::joint_trajectory,
      "bounded capability uses motor-owner trajectory guard without a fake collision service");
    check(f.transport.sent.back().request.at("joint_order").size()==5,"gripper never replayed");
    if (fault==4) {
      f.environment.state["control_valid"]=false;
      check(f.port.poll()=="failed" && f.transport.cancels==1,"lost measured control cancels bounded trajectory");continue;
    }
    check(f.port.poll()=="running","bounded motion remains active until terminal result");
    f.transport.finish(ActionState::succeeded);
    check(f.port.poll()=="succeeded","bounded trajectory result can complete stage");
    check(f.port.state_report().at("automatic_retreat").at("workspace_collision_checked")==false,
      "telemetry explicitly reports environmental collision checks unavailable");
  }
}
void buffered_encoder_history_tests() {
  for (const bool encoder_gap : {false, true}) {
    Fixture f("so101","so101",{"shoulder_pan","shoulder_lift","elbow_flex","wrist_flex","wrist_roll"});
    f.binding["recovery_adapters"].erase("moveit");
    f.binding["recovery_adapters"]["history"]={{"mode","bounded_measured"},{"max_excursion_rad",.5},{"max_duration_s",30}};
    f.contract["timeout_ms"]=90000;
    f.manifest=automatic_history_retreat_recipe(f.binding,f.contract,f.hashes);
    check(f.configure(),"bounded recipe accepts independent encoder reports");
    f.environment.state.update({{"motion_scope","bounded_measured"},{"workspace_collision_checked",false},{"control_valid",true}});
    for (Ns i=0;i<=120;i+=4) {
      f.environment.encoder_batch=Json::array();
      for (Ns j=std::max<Ns>(0,i-3);j<=i;++j) {
        if (encoder_gap && j>=59 && j<=61) continue;
        f.environment.encoder_batch.push_back({{"epoch",1},{"t_ns",2000000000LL+j*50000000LL},
          {"arm_positions",std::vector<double>(5,static_cast<double>(j)*.0015)}});
      }
      f.environment.state["arm_positions"] = std::vector<double>(5, static_cast<double>(i)*.0015);
      Observations obs;obs.epoch=1;obs.receipt_ros_ns=2000000000LL+i*50000000LL;
      f.port.observe(obs);
      if (encoder_gap && i==64)
        check(!f.port.can_begin_episode(),"a fresh encoder gap blocks entry until enough new history exists");
    }
    check(f.port.can_begin_episode(),"bounded entry recovers from older encoder gaps using the continuous suffix");
    if (encoder_gap) {
      check(f.port.begin_episode() && f.port.start(f.recipe.stages[1]),"continuous suffix supports bounded retreat");
      for (const auto &point : f.transport.sent.back().request.at("points"))
        check(point.at("positions")[0].get<double>() >= 62*.0015-1e-10,
              "bounded retreat cannot cross an actual encoder gap");
    }
    f.environment.measured_available=false;
    check(!f.port.can_begin_episode(),"buffered encoder history cannot replace current workcell evidence");
  }
}
void movement_tests() {
  each_arm([](Fixture &f) {
    f.start_moveit();
    check(!f.port.quiescent(), "pending planning is not quiescent");
    f.transport.finish(ActionState::succeeded, f.plan());
    check(f.port.poll() == "running" && f.transport.sent.size() == 2 &&
          f.transport.sent.back().backend == RecoveryBackend::joint_trajectory &&
          f.transport.sent.back().endpoint == "/rearguard_recovery/follow_joint_trajectory",
          "validated MoveIt plan executes exclusively through bound recovery controller");
    check(!f.port.start(f.recipe.stages[2]), "overlapping tool stage refused while trajectory pending");
    f.transport.finish(ActionState::succeeded);
    check(f.port.poll() == "succeeded" && f.port.quiescent(), "trajectory terminal result");
    check(f.port.start(f.recipe.stages[2]), "explicit gripper stage starts after trajectory");
    check(f.transport.sent.back().backend == RecoveryBackend::gripper_gap &&
          f.transport.sent.back().request.at("gap_m") == 0.02, "gripper uses measured metres, not servo angles");
    f.transport.finish(ActionState::succeeded, {{"position", 0.02}, {"effort", 1}, {"reached_goal", true}, {"stalled", false}});
    check(f.port.poll() == "succeeded", "measured gap result accepted");
  });
  for (int fault = 0; fault < 17; ++fault) each_arm([&](Fixture &f) {
    f.start_moveit(); auto plan = f.plan();
    if (fault == 0) plan["joint_order"][0] = "other_arm";
    if (fault == 1) plan["points"][1]["positions"][0] = 2;
    if (fault == 2) plan["points"][0]["positions"][0] = 0.3;
    if (fault == 3) plan["points"][1]["positions"][0] = 0.2;
    if (fault == 4) plan["points"][1]["velocities"][0] = 1;
    if (fault == 5) plan["points"][1]["accelerations"][0] = 1;
    if (fault == 6) plan["points"][1]["time_s"] = 0;
    if (fault == 7) plan["points"][1]["time_s"] = 0.001;
    if (fault == 8) plan["points"][1]["positions"][0] = std::numeric_limits<double>::quiet_NaN();
    if (fault == 9) f.environment.state["scene_revision"] = "changed";
    if (fault == 10) f.environment.state["arm_positions"][0] = 0.2;
    if (fault == 11) f.environment.state["disengaged"] = false;
    if (fault == 12) f.environment.state["payload_modelled"] = false;
    if (fault == 13) f.environment.state["t_ns"] = 0;
    if (fault == 14) plan["points"][1]["time_s"] = 4;
    if (fault == 15) plan["points"][1]["velocities"][0] = 0.1;
    if (fault == 16) plan["points"][0]["time_s"] = 0.01;
    f.transport.finish(ActionState::succeeded, plan);
    check(f.port.poll() == "failed" && f.transport.sent.size() == 1,
          "invalid trajectory or changed physical state prevents execution on every arm");
  });
}
void binding_tests() {
  for (int fault = 0; fault < 15; ++fault) each_arm([&](Fixture &f) {
    auto &c = f.binding["recovery_adapters"];
    if (fault == 0) c["arm"]["joint_order"].push_back("test_gripper_joint");
    if (fault == 1) c["arm"]["units"] = "degree";
    if (fault == 2) c["arm"]["trajectory_action"] = "/nominal/follow_joint_trajectory";
    if (fault == 3) c["arm"]["joint_order"][0] = c["arm"]["joint_order"][1];
    if (fault == 4) c["arm"]["checkpoints"]["approach"][0] = 2;
    if (fault == 5) c["moveit"]["velocity_scale"] = 0;
    if (fault == 6) c["tool"]["units"] = "servo_tick";
    if (fault == 7) c["tool"]["resource"] = "arm";
    if (fault == 8) f.manifest["stages"][1]["implementation_hash"] = std::string(64, 'f');
    if (fault == 9) f.manifest["stages"][1]["parameters"]["checkpoint"] = "unapproved";
    if (fault == 10) f.manifest["stages"][1]["parameters"]["retry"] = true;
    if (fault == 11) f.transport.unavailable.insert(RecoveryBackend::moveit_plan);
    if (fault == 12) f.environment.qualified = false;
    if (fault == 13) f.manifest["stages"][2]["parameters"]["gap_m"] = 0.1;
    if (fault == 14) c["robot_model"] = "unspecified";
    check(!f.configure() && f.transport.sent.empty(), "unsupported binding cannot activate or actuate");
  });
  each_arm([](Fixture &f) {
    check(f.configure(), "configure");
    f.environment.owned.erase("tool");
    check(!f.port.start(f.recipe.stages[2]) && f.transport.sent.empty(), "arm authority cannot substitute for tool authority");
  });
}
void cancellation_tests() {
  each_arm([](Fixture &f) {
    f.start_moveit();
    check(!f.port.cancel("timeout") && f.transport.cancels == 1, "cancel request is not terminal acknowledgement");
    check(!f.port.quiescent() && !f.port.start(f.recipe.stages[2]), "pending cancellation blocks stages and handback");
    f.transport.finish(ActionState::succeeded, f.plan());
    check(f.port.poll() == "failed" && f.transport.sent.size() == 1 && f.port.quiescent(),
          "late planning result after cancellation cannot dispatch motion");
  });
  each_arm([](Fixture &f) {
    f.start_moveit(); f.transport.finish(ActionState::succeeded, f.plan()); f.port.poll();
    f.environment.owned.clear();
    check(f.port.poll() == "failed" && f.transport.cancels == 1 && !f.port.quiescent(),
          "ownership loss cancels in-flight execution without false quiescence");
    f.transport.finish(ActionState::cancelled);
    check(!f.port.quiescent() && f.port.cancel("ownership loss"),
          "terminal cancellation acknowledged while absent authority still blocks handback");
  });
}
void tool_and_base_tests() {
  for (int fault = 0; fault < 4; ++fault) each_arm([&](Fixture &f) {
    check(f.configure() && f.port.start(f.recipe.stages[2]), "tool configure/start");
    Json result = {{"position", 0.02}, {"effort", 1}, {"reached_goal", true}, {"stalled", false}};
    if (fault == 0) result["stalled"] = true;
    if (fault == 1) result["reached_goal"] = false;
    if (fault == 2) result["position"] = 0.03;
    if (fault == 3) result["effort"] = 4;
    f.transport.finish(ActionState::succeeded, result);
    check(f.port.poll() == "failed", "tool action success cannot override invalid measured gripper result");
  });
  each_arm([](Fixture &f) {
    f.add("retreat_checkpoint", "nav2_pose_checkpoint_v1", {{"checkpoint", "base_clear"}});
    check(!f.configure(), "fixed arm has no implicit Nav2 capability");
    f.binding["recovery_adapters"]["nav2"] = {{"action", "/rearguard_base/navigate_to_pose"}, {"resource", "base"},
      {"frame", "map"}, {"behavior_tree", "/qualified/no_retry.xml"}, {"checkpoints", {{"base_clear", {0, 0, 0, 0, 0, 0, 1}}}}};
    check(f.configure(), "explicit base binding");
    f.environment.owned.erase("base");
    check(!f.port.start(f.recipe.stages.back()), "arm lock alone cannot start base");
    f.environment.owned.insert("base");
    check(f.port.start(f.recipe.stages.back()) && f.transport.sent.back().backend == RecoveryBackend::nav2_pose &&
          f.transport.sent.back().request.at("frame") == "map", "Nav2 receives approved pose/frame and behavior tree");
    f.transport.finish(ActionState::failed);
    check(f.port.poll() == "failed", "Nav2 failure does not silently retry");
  });
}
void composition_tests() {
  each_arm([](Fixture &f) {
    check(f.configure(), "configure");
    const auto path = fs::temp_directory_path() / ("adapter-composition-" + unique_id());
    atomic_json(path, f.manifest);
    LibraryRecoveryController executor(f.port);
    Authority authority(f.environment);
    SwitchingRecoveryController controller(authority, executor);
    check(controller.prepare(path, f.binding, f.contract), "recipe with concrete adapters prepares");
    Observations obs; obs.epoch = 1; obs.receipt_ros_ns = 1000000000;
    controller.observe(obs, 1);
    check(controller.begin() && controller.poll() == "running", "pause passes and starts MoveIt under one lock");
    f.transport.finish(ActionState::succeeded, f.plan());
    check(controller.poll() == "running", "validated plan dispatched");
    f.transport.finish(ActionState::succeeded);
    check(controller.poll() == "running", "trajectory completes and tool stage starts");
    f.transport.finish(ActionState::succeeded, {{"position", 0.02}, {"effort", 1}, {"reached_goal", true}, {"stalled", false}});
    f.environment.completion = false;
    check(controller.poll() == "running" && authority.releases == 0,
          "lower-level success still requires physical stage predicate");
    f.environment.completion = true;
    check(controller.poll() == "succeeded", "recipe completed");
    const Json context = {{"episode_id", "episode"}, {"deployment_id", "deployment"}, {"deployment_content_hash", "hash"}};
    check(controller.prepare_handback(context) == ControllerAdapter::Handback::pending && authority.locked,
          "client prepares while locked");
    f.environment.ack = {{"transaction", f.environment.transaction}, {"ready", true}, {"command", std::vector<double>(f.joints.size(), 0.1)}};
    check(controller.prepare_handback(context) == ControllerAdapter::Handback::ready && controller.resume() &&
          authority.acquisitions == 1 && authority.releases == 1 && f.environment.commits == 1,
          "all target arms use one verified handback with no task retry");
    fs::remove(path);
  });
}
}
void operator_halt_adapter_tests() {
  each_arm([](Fixture &f) {
    f.manifest["stages"] = Json::array();
    f.add("halt_until_operator", "operator_halt_v1", Json::object());
    check(f.configure(), "operator halt binds qualified adapter");
    f.environment.quiet = false;
    check(!f.port.start(f.recipe.stages[0]), "operator halt requires quiescent environment");
    f.environment.quiet = true;
    check(f.port.start(f.recipe.stages[0]), "operator halt starts without motion");
    check(f.transport.sent.empty(), "operator halt never dispatches arm or base motion");
    check(f.port.poll() == "succeeded", "adapter acknowledges quiescent stage for library latch");
  });
}
int main() {
  try {
    each_arm([](Fixture &f) {
      f.binding["recovery_adapters"]["contact"] = {{"resource", "arm"}, {"procedures", {
        {"bounded_exit", {{"implementation_hash", std::string(64, '9')}, {"max_force_n", 5}, {"max_distance_m", 0.01}, {"timeout_s", 4}}}}}};
      f.manifest["stages"] = Json::array();
      f.add("unload_disengage", "qualified_contact_exit_v1", {{"procedure", "bounded_exit"}, {"max_force_n", 3}, {"max_distance_m", 0.005}});
      check(f.configure(), "qualified contact procedure binds");
      check(f.port.start(f.recipe.stages[0]) && f.environment.contact_started, "contact procedure uses measured environment protocol");
      check(f.transport.sent.empty() && f.port.poll() == "running", "contact exit is not substituted with generic motion");
      check(!f.port.cancel("test") && !f.port.quiescent(), "contact cancellation needs terminal no-late-work acknowledgement");
      f.environment.contact_stopped = true;
      check(f.port.cancel("test"), "settled contact cancellation can confirm hold");
    });
    each_arm([](Fixture &f) {
      f.manifest["stages"][1]["action"] = "realign_checkpoint";
      f.binding["recovery_adapters"]["arm"]["checkpoints"]["corrected_approach"] = std::vector<double>(f.joints.size(), 0.2);
      f.manifest["stages"][1]["parameters"]["checkpoint"] = "corrected_approach";
      f.start_moveit();
      check(f.transport.sent.back().request.at("goal") == std::vector<double>(f.joints.size(), 0.2),
            "re-alignment plans to its separately approved corrected pose");
    });
    each_arm([](Fixture &f) {
      f.manifest["stages"] = Json::array();
      f.add("realign_checkpoint", "nav2_pose_checkpoint_v1", {{"checkpoint", "corrected_heading"}});
      f.binding["recovery_adapters"]["nav2"] = {{"action", "/rearguard_base/navigate_to_pose"}, {"resource", "base"},
        {"frame", "map"}, {"behavior_tree", "/qualified/no_retry.xml"},
        {"checkpoints", {{"corrected_heading", {0, 0, 0, 0, 0, 1, 0}}}}};
      check(f.configure() && f.port.start(f.recipe.stages[0]), "Nav2 re-alignment binds and starts");
      check(f.transport.sent.back().request.at("pose") == Json({0, 0, 0, 0, 0, 1, 0}),
            "Nav2 re-alignment preserves approved corrected orientation");
    });
    operator_halt_adapter_tests();
    automatic_history_tests();
    bounded_history_tests();
    buffered_encoder_history_tests();
    movement_tests(); binding_tests(); cancellation_tests(); tool_and_base_tests(); composition_tests();
    std::cout << checks << " multi-arm recovery adapter checks passed\n"; return 0;
  } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
