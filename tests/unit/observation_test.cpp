#include "evidence.hpp"
#include "capture_context.hpp"
#include "binding.hpp"
#include "events.hpp"
#include "runtime.hpp"
#include "controller_handover.hpp"
#include "sync.hpp"
#include "change_notifications.hpp"
#include "service.hpp"
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <set>

using namespace harness::observation;
namespace {
unsigned checks = 0;
void check(bool condition, const std::string &message) {
  ++checks;
  require(condition, "test failed: " + message);
}
template <class F> void rejects(F action, const std::string &fragment = "") {
  try {
    action();
  } catch (const std::exception &error) {
    check(std::string(error.what()).find(fragment) != std::string::npos,
          "unexpected error: " + std::string(error.what()));
    return;
  }
  throw std::runtime_error("expected rejection: " + fragment);
}
struct Fixture {
  fs::path root =
      fs::temp_directory_path() / ("harness-native-test-" + unique_id());
  Store store;
  Json binding;
  explicit Fixture(const fs::path &config = HARNESS_OBSERVATION_CONFIG)
      : store(Store::create(root / "store", config)), binding(store.snapshot()["binding"]) {}
  ~Fixture() { fs::remove_all(root); }
  Json apply(const std::string &operation, const Json &payload) {
    return store.apply({{"schema_version", 1},
                        {"request_id", unique_id()},
                        {"actor", "test-operator"},
                        {"expected_revision", store.snapshot()["revision"]},
                        {"operation", operation},
                        {"payload", payload}})["result"];
  }
  Json artifact(const std::string &kind, const Json &body = nullptr) {
    const auto path = root / unique_id();
    {
      std::ofstream stream(path, std::ios::binary);
      if (kind.ends_with("mcap"))
        stream << std::string("\x89MCAP0\r\n", 8)
               << "envelope-only test fixture, not a demonstration"
               << std::string("\x89MCAP0\r\n", 8);
      else
        stream << (body.is_null() ? "opaque test model" : body.dump());
    }
    return store.import_artifact(path, kind);
  }
  Json candidate(bool attach = true) {
    Json coverage = Json::object();
    for (const auto &t : binding["topics"])
      coverage[t["name"].get<std::string>()] = {{"valid_count", 5}};
    auto c = apply("candidate", {{"window",
                                  {{"id", unique_id()},
                                   {"epoch", 2},
                                   {"start_ns", 1},
                                   {"end_ns", 100},
                                   {"status", "ready"},
                                   {"coverage", coverage}}},
                                 {"session_id", "session"},
                                 {"binding_hash", digest(binding)},
                                 {"detection",
                                  {{"detector_id", "fixture"},
                                   {"source", "test_injection"},
                                   {"confidence", 0.8},
                                   {"evidence_class", "target_moved"}}}});
    if (attach)
      apply("attach_evidence", {{"candidate_id", c["id"]},
                                {"artifact", artifact("evidence_mcap")}});
    return c;
  }
  Json bundle(bool with_proposition = false, const std::string &proposition = "target_moved", double threshold = .7,
              const Json &contract_extra=Json::object()) {
    const auto c = candidate();
    Json acceptance = {{"candidate_id", c["id"]}, {"description", "failed grasp"},
                       {"guidance", "hold and reacquire"}};
    if (with_proposition) {
      if (!store.snapshot().at("propositions").contains(proposition))
        apply("add_proposition", {{"proposition_id", proposition},
          {"description", "Target moved"},
          {"scope", {{"required_hz", 10}, {"max_input_age_ms", 100},
                     {"required_roles", {"joint_state"}}}}});
      acceptance["proposition_id"] = proposition;
    }
    const auto f = apply("accept_failure", acceptance);
    const auto j = apply(
        "request_demonstration",
        {{"failure_id", f["id"]}, {"requested_model", "external-fixture"}});
    Json content = {{"job_input_hash", j["input_hash"]},
                    {"binding_hash", digest(binding)},
                    {"generator", "external-fixture"},
                    {"demonstration", artifact("demonstration_mcap")},
                    {"critic", artifact("critic_model")},
                    {"recovery", artifact("recovery_model")},
                    {"contract",
                     {{"evidence_class", proposition},
                      {"entry_predicate", "target_displaced"},
                      {"completion_predicate", "target_reacquired"},
                      {"exit_gate", {{"proposition_id", proposition}, {"query_id", "target_reacquired"}, {"recovery_id", "reacquire"},
                                     {"threshold", 0.5}, {"max_age_ms", 100}, {"persistence_ms", 0}}},
                      {"fallback", "hold"},
                      {"controller_id", "so101"},
                      {"confidence_min", threshold},
                      {"timeout_ms", 1000},
                      {"retry_budget", 1}}}};
    content["contract"].update(contract_extra);
    if (j.contains("recovery_action")) content["contract"]["selected_recovery_action"]=j.at("recovery_action");
    content["validation"] =
        artifact("validation_report",
                 {{"passed", true},
                  {"validator", "fixture"},
                  {"binding_hash", digest(binding)},
                  {"job_input_hash", j["input_hash"]},
                  {"contract_hash", digest(content["contract"])},
                  {"demonstration_sha256", content["demonstration"]["sha256"]},
                  {"critic_sha256", content["critic"]["sha256"]},
                  {"recovery_sha256", content["recovery"]["sha256"]}});
    return apply("submit_bundle", {{"job_id", j["id"]}, {"bundle", content}});
  }
  Json deploy(bool with_proposition = false, const std::string &proposition = "target_moved", double threshold = .7) {
    const auto b = bundle(with_proposition, proposition, threshold);
    apply("approve_bundle",
          {{"bundle_id", b["id"]}, {"content_hash", b["content_hash"]}});
    if (with_proposition)
      apply("link_proposition_recovery", {{"proposition_id", proposition},
            {"bundle_id", b["id"]}, {"content_hash", b["content_hash"]}});
    return apply("deploy", {{"bundle_id", b["id"]}});
  }
};

void binding_tests() {
  const Json idle_domain = {
      {"domain_id", 0},
      {"topics", Json::array({{{"name", "/rosout"},
                                {"types", {"rcl_interfaces/msg/Log"}},
                                {"sample", {{"status", "timeout"}}}}})}};
  const Json robot_domain = {
      {"domain_id", 71},
      {"topics", Json::array({
          {{"name", "/joint_states"},
           {"types", {"sensor_msgs/msg/JointState"}},
           {"publisher_count", 1},
           {"sample", {{"status", "captured"},
                       {"data", {{"name", {"j2", "j1"}}}}}}},
          {{"name", "/controller/commands"},
           {"types", {"std_msgs/msg/Float64MultiArray"}},
           {"publisher_count", 0},
           {"sample", {{"status", "unavailable"}}}},
          {{"name", "/front/image_raw/compressed"},
           {"types", {"sensor_msgs/msg/CompressedImage"}},
           {"publisher_count", 1},
           {"sample", {{"status", "captured"}}}},
          {{"name", "/wrist/image_raw/compressed"},
           {"types", {"sensor_msgs/msg/CompressedImage"}},
           {"publisher_count", 1},
           {"sample", {{"status", "captured"}}}},
          {{"name", "/front/image_raw/zstd"},
           {"types", {"sensor_msgs/msg/CompressedImage"}},
           {"publisher_count", 1},
           {"sample", {{"status", "captured"}}}},
          {{"name", "/clock"},
           {"types", {"rosgraph_msgs/msg/Clock"}},
           {"publisher_count", 0},
           {"sample", {{"status", "timeout"}}}}
      })}};
  const Json inventory = {{"captured_wall_ns", 123},
                          {"domains", Json::array({idle_domain, robot_domain})}};
  check(select_observation_domain(inventory) == 71,
        "binding selects the structurally usable ROS domain");
  const auto binding = compile_observation_binding(inventory, 71, "custom-arm");
  check(binding["robot"] == "custom-arm" && binding["clock"] == "ros_system",
        "binding uses assignment as metadata and infers a system clock");
  check(binding["joint_order"] == Json::array({"j2", "j1"}),
        "binding preserves observed joint order");
  check(binding["topics"].size() == 4 &&
            binding["topics"][1]["role"] == "action" &&
            !binding["topics"][1]["required"].get<bool>() &&
            binding["topics"][2]["name"] == "/front/image_raw/compressed",
        "unpublished commands remain optional and duplicate color transports are omitted");
  auto legacy=binding;
  legacy["topics"].push_back({{"name","/front/image_raw/zstd"},{"role","camera"},{"required",true}});
  const auto groups = required_topic_groups(legacy);
  check(groups.size() == 3 && groups[1].size() == 2,
        "legacy camera transport variants satisfy one physical-camera requirement");
  auto simulated = inventory;
  simulated["domains"][1]["topics"][5]["sample"]["status"] = "captured";
  check(compile_observation_binding(simulated, 71, "sim")["clock"] == "ros_sim",
        "only a sampled advancing clock selects simulation time");
}
struct FakeCritic final : CriticAdapter {
  bool pause_ack=true;
  int pauses=0,completions=0,exit_calls=0;
  bool suspend_decisions(const Observations &) override { ++pauses;return pause_ack; }
  void recovery_completed(const Observations &) override { ++completions; }
  bool exit_observable = true;
  bool consume_monitor = false, monitor_consumed = false;
  int authorization_clears = 0;
  Json loaded_contract;
  double exit_score = 1;
  std::optional<Detection> detection = Detection{"tiny", "target_moved", 0.99};
  bool ready() const override { return true; }
  bool load(const fs::path &, const Json &, const Json &contract) override {
    loaded_contract = contract;
    return true;
  }
  std::optional<Detection> evaluate(const Observations &) override {
    if (consume_monitor && monitor_consumed) return std::nullopt;
    monitor_consumed = true;
    return detection;
  }
  std::optional<Detection> evaluate_for_enforcement(const Observations &) override { return detection; }
  void clear_authorization() override { ++authorization_clears; }
  Json evaluate_exit(const Observations &observations, const Json &gate) override {
    ++exit_calls;
    return {{"kind", "recovery_exit"}, {"query_id", gate["query_id"]},
            {"recovery_id", gate["recovery_id"]}, {"deployment_validated", true},
            {"deployment_id", detection ? Json(detection->deployment_id) : Json("")},
            {"score", exit_score}, {"observable", exit_observable},
            {"t_ns", observations.receipt_ros_ns}, {"epoch", observations.epoch}};
  }
};
struct FakeController final : ControllerAdapter {
  Json report=nullptr;
  Json telemetry() const override { return report; }
  std::string outcome = "running";
  bool hold_ack = true, begin_ack = true, resume_ack = true, prepare_ack = true;
  int prepares = 0, begins = 0, holds = 0;
  int resumes = 0;
  Handback handback = Handback::ready;
  Json handback_context;
  bool ready() const override { return true; }
  bool prepare(const fs::path &, const Json &, const Json &) override {
    ++prepares;
    return prepare_ack;
  }
  bool begin() override { ++begins; return begin_ack; }
  std::string poll() override { return outcome; }
  bool resume() override { ++resumes; return resume_ack; }
  Handback prepare_handback(const Json &context) override {
    handback_context = context;
    return handback;
  }
  bool hold(const std::string &) override { ++holds; return hold_ack; }
};
struct FakeWorkflowTransport final : WorkflowTransport {
  Json commands = Json::array();
  std::vector<Json> uploads;
  std::vector<Json> enforcement_uploads;
  bool fail_upload = false;
  unsigned pending_calls = 0;
  void upload(const std::string &robot_id, const Json &snapshot,
              const Json &receipts) override {
    if (fail_upload) throw std::runtime_error("offline");
    uploads.push_back({{"robot_id", robot_id},
                       {"snapshot", snapshot},
                       {"receipts", receipts}});
  }
  Json pending(const std::string &) override {
    ++pending_calls;
    const auto result = commands;
    commands = Json::array();
    return result;
  }
  void upload_enforcements(const std::string &robot_id, const Json &records) override {
    if (fail_upload) throw std::runtime_error("offline");
    enforcement_uploads.push_back({{"robot_id", robot_id}, {"records", records}});
  }
};
void change_notification_tests() {
  ChangeSignal changes;
  const auto seen=changes.generation();
  unsigned calls=0;
  ChangeStreamDecoder stream([&]{++calls;changes.notify();});
  const std::string input=": keepalive\r\n\r\nevent: profile.changed\r\ndata: {}\r\n\r\n";
  for (const char c:input) stream.receive(&c,1);
  check(calls==1 && changes.generation()!=seen,"fragmented notification wakes sync; keepalives do not");
  const std::string ignored="event: other\ndata: {}\n\nevent: profile.changed\n\n";
  stream.receive(ignored.data(),ignored.size());
  check(calls==1,"unrelated or incomplete invalidations never fetch");
  const auto fetching=changes.generation();
  const std::string event="event: profile.changed\ndata: {}\n\n";
  stream.receive(event.data(),event.size());
  check(changes.generation()!=fetching,"change during fetch remains pending");
  rejects([&]{stream.receive(std::string(8193,'x').data(),8193);},"oversized");
  Fixture sync;
  FakeWorkflowTransport transport;
  WorkflowConnector connector(sync.store,"00000000-0000-4000-8000-000000000100",transport);
  connector.cycle(true);
  const auto uploads=transport.uploads.size();
  for(unsigned i=0;i<5;++i) connector.cycle(true,false);
  check(transport.pending_calls==1 && transport.uploads.size()==uploads,
        "idle maintenance never polls the cloud queue or uploads unchanged snapshots");
  connector.cycle(true,true);
  check(transport.pending_calls==2,"notification or reconnect explicitly fetches durable queue");
}
void capture_context_tests() {
  Fixture f;
  auto snapshot = f.store.snapshot();
  const auto &binding = snapshot.at("binding");
  std::string camera;
  for (const auto &topic : binding.at("topics"))
    if (topic.value("role", "") == "camera") { camera = topic.at("name").get<std::string>(); break; }
  Json context = {{"schema_version", 1}, {"task", "Pick and place"},
      {"embodiment", {{"class_id", "so101"}, {"joint_names", binding.at("joint_order")}}},
      {"command_interface", "POSITION"}, {"cameras", Json::array({{{"name", camera}}})}};
  Json configured = {{"schema_version", 1}, {"profile_id", snapshot.at("profile_id")},
      {"profile_revision", snapshot.at("revision")}, {"binding_hash", snapshot.at("binding_hash")},
      {"configuration_revision", 7}, {"status", "complete"}, {"critic_context", context}};
  const auto frozen = freeze_capture_context(snapshot, configured);
  check(frozen.at("critic_context") == context && frozen.contains("capture_hash"),
        "configured context freezes without activating a model");
  check(f.store.snapshot().at("critic_context").is_null(), "capture metadata does not change inference context");
  configured["binding_hash"] = "wrong";
  rejects([&] { freeze_capture_context(snapshot, configured); }, "binding mismatch");
  configured["binding_hash"] = snapshot.at("binding_hash");
  configured["profile_revision"] = 999;
  rejects([&] { freeze_capture_context(snapshot, configured); }, "revision changed");
  check(freeze_capture_context(snapshot).at("status") == "partial", "missing context is explicit, raw evidence retained");

  Json coverage = Json::object();
  for (const auto &topic : binding.at("topics")) coverage[topic.at("name").get<std::string>()] = {{"valid_count", 5}};
  Json window = {{"id", "context-test"}, {"epoch", 0}, {"start_ns", 1}, {"mark_ns", 11},
      {"end_ns", 16}, {"status", "ready"}, {"coverage", coverage}, {"capture_context", frozen}};
  // Later profile edits must not relabel a captured window.
  f.apply("set_critic_context", {{"context", {{"schema_version", 1}, {"task", "Later task"},
      {"embodiment", {{"class_id", "so101"}, {"joint_names", binding.at("joint_order")}}}}}});
  const auto candidate = f.apply("candidate", {{"window", window}, {"session_id", "session"},
      {"binding_hash", snapshot.at("binding_hash")},
      {"detection", {{"detector_id", "operator"}, {"evidence_class", "hand"}, {"source", "operator_mark"}, {"confidence", 1.0}}}});
  check(candidate.at("critic_context") == context, "candidate uses trigger-time context, not later profile edits");
  check(candidate.at("capture_profile_revision") == snapshot.at("revision"), "capture revision stays frozen");
}

void incident_timing_tests() {
  // Browser and edge wall clocks deliberately differ from the server by 30 s.
  const Ns server = 1800000000000000000LL, local = server + 30000000000LL;
  Json command = {{"payload", {{"trigger", {{"source", "ui_click"},
      {"server_trigger_ms", static_cast<double>(server - 2000000000LL) / 1e6},
      {"clock_uncertainty_ms", 10}}}}},
      {"_server_clock", {{"received_ns", std::to_string(server + 40000000)},
                         {"sent_ns", std::to_string(server + 60000000)}}}};
  const auto aligned = align_incident_trigger(command, local, local + 100000000, 100000000);
  check(std::stoll(aligned.at("edge_trigger_wall_ns").get<std::string>()) == local - 2000000000LL,
        "click time mapped across a 30 second wall-clock offset");
  check(aligned.at("total_clock_uncertainty_ms") == 52,
        "browser and edge network uncertainty retained");
  rejects([&] { align_incident_trigger(command, local, local + 200000000, 100000000); }, "clock changed");
  rejects([&] { align_incident_trigger(command, local, local + 2000000000LL, 2000000000LL); }, "uncertainty");
  // A fresh clock probe after a slow poll still maps the original click,
  // rather than shifting the evidence window to the retry instant.
  auto probed = command;
  probed["_server_clock"] = {
      {"received_ns", std::to_string(server + 2040000000LL)},
      {"sent_ns", std::to_string(server + 2060000000LL)}};
  const auto retried = align_incident_trigger(
      probed, local + 2000000000LL, local + 2100000000LL, 100000000);
  check(retried.at("edge_trigger_wall_ns") == aligned.at("edge_trigger_wall_ns"),
        "fresh probe preserves original click after slow queue poll");
  check(retried.at("total_clock_uncertainty_ms") == 52,
        "fresh probe uses its own network bound");
  probed["_server_clock"] = {
      {"received_ns", std::to_string(server + 11040000000LL)},
      {"sent_ns", std::to_string(server + 11060000000LL)}};
  rejects([&] { align_incident_trigger(probed, local + 11000000000LL,
      local + 11100000000LL, 100000000); }, "expired");
  auto stale = command;
  stale["payload"]["trigger"]["server_trigger_ms"] = static_cast<double>(server - 20000000000LL)/1e6;
  rejects([&] { align_incident_trigger(stale, local, local + 100000000, 100000000); }, "expired");

  Fixture f;
  auto binding = f.binding; binding["clock"] = "ros_system";
  Evidence e(binding, "timed");
  const auto now = wall_ns();
  for (const auto &topic : binding.at("topics")) {
    const auto name = topic.at("name").get<std::string>();
    e.sample(name, now - 20000000000LL, nullptr, 1);
    e.sample(name, now - 1000000000LL, nullptr, 2);
  }
  e.tick(now);
  auto trigger = aligned;
  trigger["edge_trigger_wall_ns"] = std::to_string(now - 2000000000LL);
  auto window = e.capture(10, 5, "delayed click", trigger);
  check(window.at("mark_ns") == now - 2000000000LL && window.at("start_ns") == now - 12000000000LL,
        "delivery delay does not shift click mark or pre-roll");
  check(window.at("trigger_timing") == trigger, "timing provenance persists");
  trigger["edge_trigger_wall_ns"] = std::to_string(now - 6000000000LL);
  check(e.capture(10, 5, "already buffered", trigger).at("status") == "ready",
        "delayed click can complete from buffered post-roll");
  Evidence missing(binding, "missing"); missing.tick(wall_ns());
  rejects([&] { missing.capture(10, 5, "missing pre-roll", trigger); }, "pre-roll");
  binding["clock"] = "ros_sim";
  Evidence simulated(binding, "sim"); simulated.tick(now);
  rejects([&] { simulated.capture(10, 5, "sim", trigger); }, "system time");
}

void evidence_tests() {
  const auto config = load_config(HARNESS_OBSERVATION_CONFIG);
  Evidence e(config, "test");
  e.tick(10000000000LL, 100);
  rejects([&] { e.check_live(100); }, "topic");
  const auto id = e.capture(5, 3, "cube displacement")["id"].get<std::string>();
  rejects([&] { e.promote(id, "failure", "operator"); }, "finish");
  for (const auto &t : config["topics"])
    for (Ns seconds : {6, 10, 12})
      e.sample(t["name"], seconds * 1000000000LL, nullptr, 100);
  e.check_live(100);
  e.tick(13000000000LL, 100);
  check(e.state["windows"][0]["status"] == "ready", "window completes");
  check(e.state["failures"].empty(), "no automatic failure confirmation");
  const auto f = e.promote(id, "failure", "operator");
  check(e.promote(id, "again", "operator") == f, "legacy promotion idempotent");
  check(e.state["proposals"].size() == 2 &&
            e.state["proposals"][0]["executable"] == false,
        "legacy templates nonexecutable");
  for (double invalid :
       {0.0, -1.0, 21.0, std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()})
    rejects([&] { e.capture(invalid, 3, "bad"); });
  const auto &history = e.capture(10, 0, "history-only");
  check(history["end_ns"] == history["mark_ns"] &&
            history["mark_ns"].get<Ns>() - history["start_ns"].get<Ns>() ==
                10000000000LL,
        "history-only capture ends at the exact trigger timestamp");
  const auto &incident = e.capture(10, 5, "incident-contract");
  check(incident["mark_ns"].get<Ns>() - incident["start_ns"].get<Ns>() ==
                10000000000LL &&
            incident["end_ns"].get<Ns>() - incident["mark_ns"].get<Ns>() ==
                5000000000LL,
        "incident capture spans exactly T-10s through T+5s");
  e.capture(1, 2, "reset");
  e.tick(1, 100);
  check(e.state["windows"].back()["status"] == "clock_reset",
        "reset invalidates collecting window");
  e.capture(1, 2, "stalled");
  rejects([&] { e.check_live(20000000100LL); }, "clock stopped");
  e.expire(20000000100LL);
  check(e.state["windows"].back()["status"] == "incomplete",
        "stalled post-window expires");
  Evidence bad(config, "bad");
  bad.tick(10000000000LL);
  const auto bad_id =
      bad.capture(5, 3, "invalid action")["id"].get<std::string>();
  for (const auto &t : config["topics"])
    for (Ns seconds : {6, 12})
      bad.sample(t["name"], seconds * 1000000000LL, nullptr, monotonic_ns(),
                 t["role"] != "action");
  bad.tick(13000000000LL);
  rejects([&] { bad.promote(bad_id, "failure", "operator"); }, "insufficient");
}
void workflow_tests() {
  {
    const auto root = fs::temp_directory_path() /
                      ("harness-bound-profile-test-" + unique_id());
    const auto bound = Store::create(root / "bound-store",
                                     HARNESS_OBSERVATION_CONFIG,
                                     "hp_browser_authored");
    check(bound.snapshot()["profile_id"] == "hp_browser_authored",
          "edge store can inherit the browser-authored profile identity");
    fs::remove_all(root);
  }
  {
    Fixture f;
    const Json scope = {{"required_hz", 200}, {"max_input_age_ms", 10},
                         {"required_roles", {"joint_state", "action"}}};
    const auto proposition = f.apply("add_proposition",
        {{"proposition_id", "tracking_divergence"},
         {"description", "Commanded motion diverges from measured motion"}, {"scope", scope}});
    check(proposition["snapshots"].empty() && proposition["recovery"].is_null(),
          "guard can exist before any failure or recovery");
    check(!f.store.snapshot()["critic_profile_ready"],
          "proposition alone does not activate inference");
    f.apply("set_critic_context",
            {{"context",
              {{"schema_version", 1}, {"task", "Pick and place"},
               {"embodiment", {{"class_id", "so101"},
                                {"joint_names", f.binding["joint_order"]}}}}}});
    const auto first_compilation = f.store.snapshot();
    check(first_compilation["critic_profile_ready"] &&
              first_compilation["critic_deployment"]["runtime"] == "proposition_bank_v1" &&
              first_compilation["critic_compilation"]["generation"] == 1 &&
              first_compilation["critic_runtime_status"] == "awaiting_examples" &&
              first_compilation["critic_deployment"]["executable"] == false,
          "profile setup creates the first edge-compiled proposition model");
    const auto first_model_hash =
        first_compilation["critic_compilation"]["model_hash"];
    for (int i = 0; i < 2; ++i) {
      const auto candidate = f.candidate();
      f.apply("accept_failure", {{"candidate_id", candidate["id"]},
          {"description", "divergence"}, {"guidance", "hold"},
          {"proposition_id", "tracking_divergence"}});
    }
    const auto snapshots = f.store.snapshot()["propositions"]["tracking_divergence"]["snapshots"];
    check(snapshots.size() == 2 && snapshots[0]["evidence"]["kind"] == "evidence_mcap" &&
              snapshots[0]["failure_id"] != snapshots[1]["failure_id"],
          "accepted moments accumulate under one proposition with immutable MCAP evidence");
    const auto trained_input = f.store.snapshot();
    const auto compile_status =
        trained_input["critic_runtime_status"].get<std::string>();
    check(trained_input["critic_compilation"]["generation"] == 3 &&
              trained_input["critic_compilation"]["model_hash"] != first_model_hash &&
              (compile_status == "awaiting_ros_runtime" ||
               compile_status == "compile_failed") &&
              trained_input["critic_deployment"]["executable"] == false,
          "each accepted proposition moment rebuilds a new model generation");
    f.apply("add_proposition",
            {{"proposition_id", "collision"}, {"description", "Avoid collision"},
             {"scope", scope}});
    check(f.store.snapshot()["critic_compilation"]["generation"] == 4 &&
              f.store.snapshot()["critic_deployment"]["classes"].size() == 2,
          "adding a proposition rebuilds the edge model without reinstalling");
  }
  {
    Fixture empty_profile;
    const auto state = empty_profile.store.snapshot();
    check(state["critic_deployment"].is_null() &&
              state["critic_compilation"].is_null() &&
              state["enforcement_status"] == "unavailable" &&
              state["critic_runtime_status"] == "awaiting_profile_setup" &&
              std::find(state["placeholders"].begin(),
                        state["placeholders"].end(),
                        "critic_inference") != state["placeholders"].end(),
          "installation carries no bootstrap model and an empty profile cannot infer");
  }
  {
    const auto config_path = fs::path(HARNESS_OBSERVATION_CONFIG);
    require(::setenv("REARGUARD_OBSERVATION_CONFIG_DIR",
                     config_path.parent_path().c_str(), 1) == 0,
            "could not set config path for test");
    check(load_config("so101")["schema_version"] == 1,
          "installed config resolves by logical name");
    ::unsetenv("REARGUARD_OBSERVATION_CONFIG_DIR");
  }
  {
    Fixture sync;
    FakeWorkflowTransport transport;
    fs::create_directories(sync.store.root/"observation-coverage");
    atomic_json(sync.store.root/"observation-coverage"/"session.json",
                {{"profile_id",sync.store.snapshot()["profile_id"]},
                 {"start_ms",1000},{"end_ms",2500}});
    WorkflowConnector connector(sync.store,
                                "00000000-0000-4000-8000-000000000100",
                                transport);
    connector.cycle();
    check(transport.uploads.size() == 1 &&
              transport.uploads.back()["snapshot"]["revision"] == 0,
          "connector uploads initial snapshot");
    check(transport.uploads.back()["snapshot"]["observation_coverage"] ==
              Json::array({{{"start_ms",1000},{"end_ms",2500}}}),
          "connector includes persisted observer coverage without altering profile revision");
    connector.cycle();
    check(transport.uploads.size() == 1,
          "connector does not duplicate unchanged snapshots");
    transport.commands.push_back(
        {{"schema_version", 1},
         {"request_id", "00000000-0000-4000-8000-000000000001"},
         {"actor", "web-user"},
         {"expected_revision", 0},
         {"operation", "deactivate"},
         {"payload", {{"reason", "connector test"}}}});
    const auto applied = connector.cycle();
    check(applied["commands_received"] == 1 &&
              transport.uploads.size() == 2 &&
              transport.uploads.back()["snapshot"]["revision"] == 1 &&
              transport.uploads.back()["receipts"][0]["status"] == "applied",
          "connector applies command and uploads receipt with new snapshot");
    transport.commands.push_back(
        {{"schema_version", 1},
         {"request_id", "00000000-0000-4000-8000-000000000002"},
         {"actor", "web-user"},
         {"expected_revision", 0},
         {"operation", "deactivate"},
         {"payload", {{"reason", "stale command"}}}});
    connector.cycle();
    check(transport.uploads.size() == 3 &&
              transport.uploads.back()["snapshot"]["revision"] == 1 &&
              transport.uploads.back()["receipts"][0]["status"] == "rejected",
          "connector rejects stale command without changing profile");
    transport.commands.push_back(
        {{"schema_version", 1},
         {"request_id", "00000000-0000-4000-8000-000000000003"},
         {"actor", "web-user"},
         {"expected_revision", 1},
         {"operation", "deactivate"},
         {"payload", {{"reason", "offline receipt test"}}}});
    transport.fail_upload = true;
    rejects([&] { connector.cycle(); }, "offline");
    check(sync.store.snapshot()["revision"] == 2 &&
              sync.store.pending_sync_receipts().size() == 1,
          "applied command and receipt survive an upload failure");
    transport.fail_upload = false;
    connector.cycle();
    check(transport.uploads.size() == 4 &&
              transport.uploads.back()["snapshot"]["revision"] == 2 &&
              transport.uploads.back()["receipts"][0]["request_id"] ==
                  "00000000-0000-4000-8000-000000000003" &&
              sync.store.pending_sync_receipts().empty(),
          "durable command receipt uploads and clears after reconnecting");
    const auto profile = sync.store.snapshot();
    sync.store.record_enforcement(
        {{"schema_version", 1}, {"event_id", "enforcement-sync-test"},
         {"profile_id", profile["profile_id"]}, {"deployment_id", nullptr},
         {"failure_id", nullptr}, {"mode", "active"}, {"outcome", "fallback"},
         {"started_wall_ns", wall_ns()}, {"ended_wall_ns", wall_ns()},
         {"integrity", Json::object()}, {"record", Json::object()}});
    connector.cycle();
    check(transport.enforcement_uploads.size() == 1 &&
              sync.store.pending_enforcements().empty(),
          "sync uploads and acknowledges durable enforcement records");
  }
  {
    Fixture offline;
    FakeWorkflowTransport transport;
    transport.fail_upload = true;
    WorkflowConnector connector(offline.store,
                                "00000000-0000-4000-8000-000000000101",
                                transport);
    const auto local_profile = offline.store.snapshot();
    rejects([&] { connector.cycle(); }, "offline");
    check(offline.store.snapshot() == local_profile,
          "network failure leaves the local harness unchanged");
    transport.fail_upload = false;
    connector.cycle();
    check(transport.uploads.size() == 1 &&
              transport.uploads.back()["snapshot"] == local_profile,
          "connector uploads the retained harness after reconnecting");
  }
  {
    Fixture incident;
    FakeWorkflowTransport transport;
    transport.commands.push_back(
        {{"schema_version", 1},
         {"request_id", "00000000-0000-4000-8000-000000000010"},
         {"actor", "web-user"},
         {"expected_revision", 0},
         {"operation", "report_incident"},
         {"payload", {{"label", "operator report"}, {"before_s", 10},
                      {"after_s", 5}}}});
    int capture_calls = 0;
    WorkflowConnector connector(
        incident.store, "00000000-0000-4000-8000-000000000102", transport,
        [&](const Json &) {
          ++capture_calls;
          return Json{{"id", "w-web-report"}, {"epoch", 2},
                      {"start_ns", 100}, {"mark_ns", 10000000100LL},
                      {"end_ns", 15000000100LL},
                      {"label", "operator report"}, {"status", "collecting"},
                      {"trigger", "operator_mark"}};
        });
    connector.cycle();
    const auto profile = incident.store.snapshot();
    check(capture_calls == 1 && profile["revision"] == 1 &&
              profile["incident_requests"]["w-web-report"]["window"]["mark_ns"] == 10000000100LL &&
              transport.uploads.back()["receipts"][0]["status"] == "applied",
          "web incident command is timestamped by the observer and durably mirrored");
    transport.commands.push_back(
        {{"schema_version", 1},
         {"request_id", "00000000-0000-4000-8000-000000000010"},
         {"actor", "web-user"}, {"expected_revision", 0},
         {"operation", "report_incident"},
         {"payload", {{"label", "operator report"}, {"before_s", 10},
                      {"after_s", 5}}}});
    connector.cycle();
    check(capture_calls == 1 && incident.store.snapshot()["revision"] == 1,
          "incident command retry replays its receipt without marking a second window");
  }
  {
    Fixture invalid_window;
    FakeWorkflowTransport transport;
    transport.commands.push_back(
        {{"schema_version", 1},
         {"request_id", "00000000-0000-4000-8000-000000000011"},
         {"actor", "web-user"},
         {"expected_revision", 0},
         {"operation", "report_incident"},
         {"payload", {{"label", "operator report"}, {"before_s", 10},
                      {"after_s", 5}}}});
    WorkflowConnector connector(
        invalid_window.store, "00000000-0000-4000-8000-000000000103",
        transport, [&](const Json &) {
          return Json{{"id", "w-invalid-window"}, {"epoch", 2},
                      {"start_ns", 100}, {"mark_ns", 10000000100LL},
                      {"end_ns", 10000000100LL},
                      {"label", "operator report"}, {"status", "ready"},
                      {"trigger", "operator_mark"}};
        });
    connector.cycle();
    const auto profile = invalid_window.store.snapshot();
    const auto receipt = transport.uploads.back()["receipts"][0];
    check(profile["revision"] == 0 && profile["incident_requests"].empty() &&
              receipt["status"] == "rejected" &&
              receipt["error"].get<std::string>().find("T-10s") !=
                  std::string::npos,
          "edge rejects incident evidence outside the T-10s through T+5s contract");
  }
  Fixture f;
  {
    Fixture created;
    const auto candidate = created.candidate();
    const auto failure = created.apply(
        "accept_failure",
        {{"candidate_id", candidate["id"]}, {"description", "missed grasp"},
         {"guidance", "hold and retry"},
         {"new_proposition",
          {{"proposition_id", "incident_missed_grasp"},
           {"description", "The gripper must not miss the target"}}}});
    const auto profile = created.store.snapshot();
    check(failure["proposition_id"] == "incident_missed_grasp" &&
              profile["propositions"]["incident_missed_grasp"]["snapshots"].size() == 1,
          "incident review can create and attach a proposition atomically");
  }
  Json retry = {{"schema_version", 1},       {"request_id", "retry"},
                {"actor", "operator"},       {"expected_revision", 0},
                {"operation", "deactivate"}, {"payload", {{"reason", "test"}}}};
  const auto first = f.store.apply(retry);
  check(Store(f.store.root).apply(retry) == first, "durable idempotency");
  check(f.store.outbox().size() == 2, "retry does not duplicate event");
  check(f.store.outbox().front()["event"]["operation"] == "initialize",
        "profile creation enters sync outbox");
  retry["payload"]["reason"] = "changed";
  rejects([&] { f.store.apply(retry); }, "different content");
  retry["request_id"] = "conflict";
  const auto before = f.store.snapshot();
  rejects([&] { f.store.apply(retry); }, "revision conflict");
  check(f.store.snapshot() == before, "conflict rolls back");
  rejects([&] { Store::create(f.store.root, HARNESS_OBSERVATION_CONFIG); },
          "already exists");
  rejects(
      [&] { f.apply("candidate", {{"window", {{"status", "collecting"}}}}); },
      "completed");
  auto c = f.candidate(false);
  rejects(
      [&] {
        f.apply("accept_failure", {{"candidate_id", c["id"]},
                                   {"description", "failure"},
                                   {"guidance", "hold"}});
      },
      "artifact");
  f.apply("reject_candidate",
          {{"candidate_id", c["id"]}, {"reason", "normal motion"}});
  rejects([&] { f.apply("accept_failure", {{"candidate_id", c["id"]}}); },
          "already reviewed");
  auto b = f.bundle();
  rejects([&] { f.apply("deploy", {{"bundle_id", b["id"]}}); }, "approved");
  rejects(
      [&] {
        f.apply("approve_bundle",
                {{"bundle_id", b["id"]}, {"content_hash", "wrong"}});
      },
      "exact");
  f.apply("approve_bundle",
          {{"bundle_id", b["id"]}, {"content_hash", b["content_hash"]}});
  Json coverage = Json::object();
  for (const auto &topic : f.binding["topics"])
    coverage[topic["name"].get<std::string>()] = {{"valid_count", 5}};
  auto routed = f.apply(
      "candidate",
      {{"window", {{"id", unique_id()}, {"epoch", 3}, {"status", "ready"},
                    {"coverage", coverage}}},
       {"session_id", "trained-session"}, {"binding_hash", digest(f.binding)},
       {"detection", {{"detector_id", "validated-critic"},
                      {"deployment_id", "validated-deployment"},
                      {"deployment_validated", true}, {"source", "trained_critic"},
                      {"confidence", 0.95}, {"evidence_class", "target_moved"}}}});
  routed = f.apply("attach_evidence",
                   {{"candidate_id", routed["id"]},
                    {"artifact", f.artifact("evidence_mcap")}});
  check(routed["status"] == "pending_review" &&
            routed["approved_recovery_match"].is_null(),
        "detector claims cannot bypass the edge-compiled deployment identity");
  const auto new_job =
      f.apply("request_demonstration", {{"failure_id", b["failure_id"]},
                                        {"requested_model", "external"}});
  auto content = b["content"];
  content["job_input_hash"] = new_job["input_hash"];
  content["contract"]["timeout_ms"] = 1234;
  const auto snapshot = f.store.snapshot();
  rejects(
      [&] {
        f.apply("submit_bundle",
                {{"job_id", new_job["id"]}, {"bundle", content}});
      },
      "validation report");
  check(f.store.snapshot() == snapshot, "validation rollback");
  f.apply("set_guidance",
          {{"failure_id", b["failure_id"]}, {"guidance", "new guidance"}});
  rejects(
      [&] {
        f.apply("approve_bundle",
                {{"bundle_id", b["id"]}, {"content_hash", b["content_hash"]}});
      },
      "superseded");
  const auto d = f.deploy();
  check(Store(f.store.root).snapshot()["installed_deployment"] == d["id"],
        "deployment survives reopen");
  check(d["status"] == "installed_not_enforcing", "honest installed status");
  check(f.store.outbox().back()["profile"] == f.store.snapshot(),
        "outbox holds exact snapshot");
  rejects(
      [&] {
        f.apply("set_guidance", {{"failure_id", d["failure_id"]},
                                 {"guidance", "cannot change installed"}});
      },
      "deactivate");
  CriticInferencePlaceholder critic;
  RecoveryControllerPlaceholder controller;
  Runtime runtime(f.store, critic, controller);
  rejects([&] { runtime.activate(); }, "adapters");
  b = f.bundle();
  f.apply("approve_bundle",
          {{"bundle_id", b["id"]}, {"content_hash", b["content_hash"]}});
  {
    std::ofstream stream(f.store.root / "artifacts" /
                         b["content"]["critic"]["sha256"].get<std::string>());
    stream << "tampered";
  }
  rejects([&] { f.apply("deploy", {{"bundle_id", b["id"]}}); }, "hash/size");
}
void recipe_workflow_tests() {
  const auto config_path = fs::temp_directory_path() / ("recipe-config-" + unique_id());
  auto config = read_json(HARNESS_OBSERVATION_CONFIG);
  config["recovery_controller"] = {{"id", "so101"}};
  atomic_json(config_path, config);
  Fixture f(config_path);
  fs::remove(config_path);
  const auto legacy = f.bundle(true);
  const auto job = f.apply("request_recipe", {{"failure_id", legacy["failure_id"]}});
  check(job["status"] == "awaiting_recipe_validation" && !job.contains("requested_model"),
        "recipe request must not invoke generation");
  Json execution = {{"schema_version",1}};
  for (const auto *key : {"controller_manager","nominal_controller","recovery_controller","fallback_controller",
                         "recovery_adapters","recovery_environment"})
    execution[key] = f.binding.value(key,Json::object());
  const auto control_job = f.apply("request_recipe", {{"failure_id",legacy["failure_id"]},
    {"execution_binding",execution},{"execution_binding_hash",digest(execution)}});
  check(control_job.at("binding_hash") == job.at("binding_hash") &&
        control_job.at("execution_binding_hash").get<std::string>() == digest(execution), "execution setup preserves model input identity");
  rejects([&] { f.apply("request_recipe", {{"failure_id",legacy["failure_id"]},
    {"execution_binding",execution},{"execution_binding_hash","wrong"}}); }, "identity");
  auto content = legacy["content"];
  content.erase("demonstration");
  content["kind"] = "recovery_action_library";
  content["job_input_hash"] = job["input_hash"];
  content["contract"]["retry_budget"] = 0;
  content["contract"]["timeout_ms"] = 6000;
  Json recipe = {{"schema_version", 1}, {"kind", "recovery_action_library"},
      {"id", "fixture_recipe"}, {"version", "1"},
      {"binding_hash", digest(f.binding)}, {"controller_id", "so101"},
      {"rearm_predicate", "incident_cleared"}, {"stages", Json::array()},
      {"handback", {{"readiness_predicate", "physical_ready"}, {"max_age_ms", 100},
                    {"stability_ms", 100}, {"timeout_ms", 2000}}}};
  for (const auto *action : {"pause_reobserve", "retreat_checkpoint", "reset_end_effector",
                            "unload_disengage", "halt_until_operator"})
    recipe["stages"].push_back({{"id", action}, {"action", action},
        {"capability", "fixture_only"}, {"implementation_hash", std::string(64, 'a')},
        {"parameters", Json::object()}, {"entry_predicate", "entry"},
        {"completion_predicate", "complete"}, {"timeout_ms", 500}});
  content["recovery"] = f.artifact("recovery_model", recipe);
  Json report = {{"kind", "recovery_action_library_validation"}, {"passed", true},
      {"validator", "fixture"}, {"binding_hash", digest(f.binding)},
      {"job_input_hash", job["input_hash"]}, {"contract_hash", digest(content["contract"])},
      {"critic_sha256", content["critic"]["sha256"]},
      {"recovery_sha256", content["recovery"]["sha256"]},
      {"evidence_sha256", job["evidence"]["sha256"]}};
  const auto submit = [&] {
    return f.apply("submit_bundle", {{"job_id", job["id"]}, {"bundle", content}});
  };
  content["validation"] = f.artifact("validation_report", report);
  auto control_content = content;
  control_content["job_input_hash"] = control_job["input_hash"];
  rejects([&] { f.apply("submit_bundle", {{"job_id",control_job["id"]}, {"bundle",control_content}}); },
          "execution binding must match recipe request");
  control_content["contract"]["execution_binding"] = execution;
  control_content["contract"]["execution_binding_hash"] = "wrong";
  rejects([&] { f.apply("submit_bundle", {{"job_id",control_job["id"]}, {"bundle",control_content}}); },
          "execution binding must match recipe request");
  content["contract"]["execution_binding"] = execution;
  rejects(submit, "execution binding must match recipe request");
  content["contract"].erase("execution_binding");
  const auto before = f.store.snapshot();
  auto valid = content;
  content["contract"]["retry_budget"] = 1;
  rejects(submit, "zero implicit retries");
  content = valid;
  content["contract"]["evidence_class"] = "another_proposition";
  rejects(submit, "accepted failure proposition");
  content = valid;
  content.erase("kind");
  rejects(submit, "workflow");
  content = valid;
  auto invalid = recipe;
  invalid["stages"][0]["action"] = "invented_action";
  content["recovery"] = f.artifact("recovery_model", invalid);
  rejects(submit, "unknown recovery action");
  content = valid;
  report["evidence_sha256"] = std::string(64, '0');
  content["validation"] = f.artifact("validation_report", report);
  rejects(submit, "validation report");
  check(f.store.snapshot() == before, "failed recipe submissions must roll back");
  content = valid;
  const auto bundle = submit();
  check(bundle["status"] == "pending_approval" &&
            !bundle["content"].contains("demonstration"), "recipe requires independent approval");
  rejects(submit, "completed or superseded");
  rejects([&] { f.apply("deploy", {{"bundle_id", bundle["id"]}}); }, "approved");
  f.apply("approve_bundle", {{"bundle_id", bundle["id"]}, {"content_hash", bundle["content_hash"]}});
  const auto deployment = f.apply("deploy", {{"bundle_id", bundle["id"]}});
  check(deployment["status"] == "installed_not_enforcing", "recipe installation is not runtime activation");
  check(Store(f.store.root).snapshot()["installed_deployment"] == deployment["id"],
        "recipe deployment survives store reopen");
  f.apply("deactivate", {{"reason", "fixture cleanup"}});
  const auto stale = f.apply("request_recipe", {{"failure_id", legacy["failure_id"]}});
  f.apply("set_guidance", {{"failure_id", legacy["failure_id"]}, {"guidance", "revised"}});
  rejects([&] { f.apply("submit_bundle", {{"job_id", stale["id"]}, {"bundle", content}}); },
          "superseded");
}
void event_tests() {
  const auto root =
      fs::temp_directory_path() / ("harness-event-test-" + unique_id());
  require(::setenv("REARGUARD_STATE_DIR", root.c_str(), 1) == 0,
          "could not set event state path");
  record_event("setup_scan", "complete", "success", {{"domains", 1}});
  record_event("workflow_sync", "cycle", "failure", {{"message", "offline"}});
  const auto events = read_events();
  check(events.size() == 2 && events[0]["status"] == "success" &&
            events[1]["status"] == "failure" && events[1]["index"] == 2,
        "durable event journal preserves order and status");
  check(read_events(1).size() == 1,
        "event journal supports incremental inspection");
  ::unsetenv("REARGUARD_STATE_DIR");
  fs::remove_all(root);
}
struct FakeAuthority final : ControllerAuthority {
  bool acquire_ack = true, release_ack = true, owns_recovery = true,
       owns_nominal = true, configure_ack = true;
  int configurations = 0, acquisitions = 0, releases = 0, holds = 0;
  bool ready() const override { return true; }
  bool configure(const Json &, const Json &) override {
    ++configurations;
    return configure_ack;
  }
  bool acquire() override { ++acquisitions; return acquire_ack; }
  bool recovery_owns_commands() override { return owns_recovery; }
  bool release() override { ++releases; return release_ack; }
  bool nominal_owns_commands() override { return owns_nominal; }
  bool hold(const std::string &) override { ++holds; return true; }
};
void handover_tests() {
  FakeAuthority authority;
  FakeController executor;
  SwitchingRecoveryController controller(authority, executor);
  check(!controller.begin() && authority.acquisitions == 0,
        "unprepared controller cannot acquire authority");
  check(controller.prepare({}, {}, {}), "handover prepared");
  check(authority.configurations == 1,
        "handover binds authority to the approved deployment");
  check(controller.begin() && executor.begins == 1, "exclusive takeover starts executor");
  check(controller.begin() && authority.acquisitions == 1 && executor.begins == 2,
        "retries retain exclusive authority");
  executor.resume_ack = false;
  check(!controller.resume() && authority.releases == 0,
        "unready nominal reentry cannot release authority");
  executor.resume_ack = true;
  check(controller.resume() && authority.releases == 1, "verified handback");
  check(!controller.hold("monitoring disabled") && authority.holds == 0,
        "nominal controller does not acquire fallback authority");
  check(controller.begin(), "second takeover");
  authority.owns_recovery = false;
  check(controller.poll() == "authority_lost", "ownership loss is detected");
  check(!controller.resume(), "ownership loss forbids blind handback");
  check(controller.hold("ownership lost"), "ownership loss requests configured fallback");
  check(!controller.begin() && !controller.prepare({}, {}, {}),
        "held controller cannot automatically rearm");
  for (int failure = 0; failure < 2; ++failure) {
    FakeAuthority port;
    FakeController runner;
    SwitchingRecoveryController c(port, runner);
    c.prepare({}, {}, {});
    port.acquire_ack = failure != 0;
    port.owns_recovery = failure == 0;
    check(!c.begin() && runner.begins == 0,
          "switch failure or unconfirmed ownership prevents recovery commands");
    check(c.hold("takeover failed") && port.holds == 1,
          "partial acquisition enters fallback");
  }
  {
    FakeAuthority port;
    FakeController runner;
    SwitchingRecoveryController c(port, runner);
    port.configure_ack = false;
    check(!c.prepare({}, {}, {}) && runner.prepares == 0,
          "unbound authority prevents recovery preparation");
  }
  {
    FakeAuthority port;
    FakeController runner;
    SwitchingRecoveryController c(port, runner);
    c.prepare({}, {}, {});
    c.begin();
    port.owns_nominal = false;
    check(!c.resume(), "service success alone does not confirm handback");
    check(c.hold("handback failed"), "unconfirmed handback enters fallback");
  }
}
void authorization_tests() {
  {
    Fixture f;
    f.deploy();
    FakeCritic critic;
    FakeController controller;
    Runtime runtime(f.store, critic, controller);
    rejects([&] { runtime.activate(); }, "accepted failure proposition");
    check(controller.begins == 0 && controller.holds == 0,
          "approved legacy bundle alone cannot intervene");
  }
  {
    Fixture f;
    const auto b = f.bundle(true);
    f.apply("approve_bundle", {{"bundle_id", b["id"]},
                               {"content_hash", b["content_hash"]}});
    f.apply("deploy", {{"bundle_id", b["id"]}});
    FakeCritic critic;
    FakeController controller;
    Runtime runtime(f.store, critic, controller);
    runtime.activate();
    check(f.store.snapshot().at("propositions").at("target_moved").at("recovery").at("bundle_id") == b.at("id") &&
              controller.begins == 0 && controller.holds == 0,
          "deploy atomically attaches the approved recovery without intervention before detection");
  }
  {
    Fixture f;
    const auto d = f.deploy(true);
    FakeCritic critic;
    FakeController controller;
    Runtime runtime(f.store, critic, controller);
    runtime.activate();
    check(runtime.step({}, 0).is_null(), "unvalidated detection cannot intervene");
    critic.detection->deployment_validated = true;
    critic.detection->deployment_id = d["id"];
    critic.detection->proposition_id = "unrelated";
    check(runtime.step({}, 0.1).is_null(), "unrelated proposition cannot borrow approval");
    critic.detection->proposition_id = "target_moved";
    critic.detection->deployment_id = "old-deployment";
    check(runtime.step({}, 0.2).is_null(), "stale deployment cannot intervene");
    critic.detection->deployment_id = d["id"];
    critic.detection->source = "test_injection";
    check(runtime.step({}, 0.3).is_null(), "injected evidence cannot intervene");
    critic.detection->source = "trained_critic";
    critic.detection->confidence = std::numeric_limits<double>::quiet_NaN();
    check(runtime.step({}, 0.4)["kind"] == "blocked" && controller.holds == 0 &&
              controller.begins == 0, "invalid evidence does not acquire hold authority");
    runtime.deactivate();
    runtime.activate();
    runtime.deactivate();
    check(controller.holds == 0, "disarming monitoring does not stop the robot");
  }
}
struct RoutingCritic final : CriticAdapter {
  int decision_calls=0;
  double cooldown = 0;
  int starts = 0, completions = 0;
  double recovery_cooldown_s() const override { return cooldown; }
  void recovery_started(const Observations &) override { ++starts; }
  void recovery_completed(const Observations &) override { ++completions; }
  std::map<std::string, Detection> decisions;
  std::set<std::string> authorized;
  bool ready() const override { return true; }
  bool load(const fs::path &, const Json &, const Json &contract) override {
    authorized.insert(contract.at("runtime_activation").at("deployment_id")); return true;
  }
  void clear_deployment_authorization(const std::string &id) override { authorized.erase(id); }
  std::optional<Detection> evaluate(const Observations &) override { return std::nullopt; }
  std::optional<Detection> evaluate_for_deployment(const Observations &, const std::string &id) override {
    ++decision_calls;
    if (!authorized.contains(id) || !decisions.contains(id)) return std::nullopt;
    return decisions.at(id);
  }
  Json evaluate_exit(const Observations &v, const Json &gate) override {
    for (const auto &[id, d] : decisions) if (d.proposition_id == gate.at("proposition_id").get<std::string>())
      return {{"kind", "recovery_exit"}, {"query_id", gate.at("query_id")}, {"recovery_id", gate.at("recovery_id")},
        {"deployment_id", id}, {"deployment_validated", authorized.contains(id)}, {"observable", true},
        {"t_ns", v.receipt_ros_ns}, {"epoch", v.epoch}, {"score", 1.0}};
    return nullptr;
  }
  void set(const Json &deployment, const std::string &proposition, double probability) {
    const auto id = deployment.at("id").get<std::string>();
    Detection d{"model", proposition, probability, 10, 5, "trained_critic", id, true};
    d.proposition_id = proposition; decisions[id] = d;
  }
};
void profile_recovery_cooldown_tests() {
  Fixture f;
  const auto alpha = f.deploy(true, "alpha");
  const auto beta = f.deploy(true, "beta");
  f.apply("set_proposition_modes", {{"modes", {{"alpha", "online"}, {"beta", "online"}}}});
  RoutingCritic critic; critic.cooldown = 5;
  critic.set(alpha, "alpha", .99); critic.set(beta, "beta", .4);
  std::vector<FakeController *> controllers;
  ProfileRuntime runtime(f.store, critic, [&] {
    auto c = std::make_unique<FakeController>(); controllers.push_back(c.get()); return c;
  });
  runtime.step({}, -.1);
  check(runtime.step({}, 0).at("kind") == "recovery_started" && critic.starts == 1,
        "recovery notifies the source critic to snooze capture");
  controllers[0]->outcome = "succeeded";
  check(runtime.step({}, .2).at("kind") == "recovery_completed" && critic.completions == 1,
        "completion notifies the source critic without suppressing exit evaluation");
  critic.set(beta, "beta", .99);
  check(runtime.step({}, 1).is_null() && controllers[1]->begins == 0,
        "cross-proposition recovery cannot start inside the shared snooze");
  check(runtime.step({}, 5.19).is_null() && controllers[1]->begins == 0,
        "snooze lasts five seconds after completion");
  check(runtime.step({}, 5.21).at("kind") == "recovery_started" && controllers[1]->begins == 1,
        "fresh eligible evidence can start recovery after snooze");
}
void profile_routing_tests() {
  Fixture f;
  const auto alpha = f.deploy(true, "alpha");
  const auto beta = f.deploy(true, "beta");
  const auto gamma = f.deploy(true, "gamma");
  check(installed_recovery_routes(f.store.snapshot()).size() == 3, "install retains every proposition recovery");
  check(Store(f.store.root).snapshot().at("installed_deployments").at("alpha") == alpha.at("id"), "all recovery routes survive restart");
  f.apply("set_proposition_modes", {{"modes", {{"alpha", "online"}, {"beta", "online"}, {"gamma", "shadow"}}}});
  RoutingCritic critic;
  critic.set(alpha, "alpha", .96); critic.set(beta, "beta", .99); critic.set(gamma, "gamma", 1.0);
  std::vector<FakeController *> controllers;
  ProfileRuntime runtime(f.store, critic, [&] {
    auto result = std::make_unique<FakeController>(); controllers.push_back(result.get()); return result;
  });
  check(runtime.step({}, -.1).at("kind") == "recovery_routes_updated" && controllers[0]->begins == 0,
        "automatic setup waits for fresh observation after preparing all routes");
  const auto first = runtime.step({}, 0);
  check(first.at("kind") == "recovery_started" && first.at("proposition_id") == "beta", "highest online probability routes to its own recovery");
  check(controllers.size() == 2 && controllers[0]->prepares == 1 && controllers[1]->prepares == 1, "all online executors are preloaded before dispatch");
  check(controllers[0]->begins == 0 && controllers[1]->begins == 1, "shadow and simultaneous matches cannot start competing controllers");
  check(critic.authorized.size() == 2, "critic retains independent deployment authorizations");
  const auto calls_before_recovery=critic.decision_calls;
  runtime.step({}, .1);
  check(critic.decision_calls==calls_before_recovery && runtime.decisions_suspended(),
    "all proposition decisions stop while recovery owns commands");
  check(controllers[0]->begins == 0, "another recovery cannot acquire authority during an episode");
  controllers[1]->outcome = "succeeded";
  check(runtime.step({}, .2).at("kind") == "recovery_completed", "matching recovery completes its own exit gate");
  check(runtime.step({}, .3).at("proposition_id") == "alpha" && controllers[0]->begins == 1, "still-valid simultaneous match runs after handback");
  controllers[0]->outcome = "succeeded";
  runtime.step({}, .4);
  check(runtime.step({}, .5).is_null() && controllers[1]->begins == 1, "persistent positives do not repeat completed recoveries");
  critic.decisions.erase(alpha.at("id").get<std::string>()); runtime.step({}, .55);
  critic.set(alpha, "alpha", .96);
  check(runtime.step({}, .56).is_null() && controllers[0]->begins == 1, "unknown evidence cannot rearm a fired proposition");
  critic.set(alpha, "alpha", .90); runtime.step({}, .6);
  check(controllers[0]->begins == 1, "exactly ninety percent never enforces");
  critic.set(alpha, "alpha", .900001);
  check(runtime.step({}, .7).at("kind") == "recovery_started" && controllers[0]->begins == 2, "probability strictly above ninety percent enforces on a new crossing");
  f.apply("set_proposition_modes", {{"modes", {{"alpha", "shadow"}, {"beta", "online"}, {"gamma", "online"}}}});
  check(runtime.step({}, .8).at("kind") == "fallback" && runtime.status == "held", "switching active route to shadow holds authority");
  check(runtime.step({}, .9).is_null() && controllers.size() == 2, "held route prevents other recoveries from taking over");
  check(runtime.deactivate().at("authority_retained") == true, "deactivation reports retained hold authority");
}
void profile_probability_and_isolation_tests() {
  Fixture f;
  const auto alpha = f.deploy(true, "alpha");
  const auto beta = f.deploy(true, "beta");
  f.apply("set_proposition_modes", {{"modes", {{"alpha", "online"}, {"beta", "online"}}}});
  RoutingCritic critic;
  critic.set(alpha, "alpha", .9); critic.set(beta, "beta", .89);
  std::vector<FakeController *> controllers;
  ProfileRuntime runtime(f.store, critic, [&] {
    auto result = std::make_unique<FakeController>(); controllers.push_back(result.get()); return result;
  });
  runtime.step({}, -.1);
  check(runtime.step({}, 0).is_null(), "subthreshold routes remain monitoring");
  critic.set(alpha, "alpha", 1.0); critic.decisions.at(alpha.at("id")).deployment_validated = false;
  critic.set(beta, "beta", std::numeric_limits<double>::quiet_NaN());
  check(runtime.step({}, .1).is_null(), "unvalidated and nonfinite scores cannot acquire authority");
  critic.set(alpha, "beta", 1.0); critic.set(beta, "beta", .95);
  check(runtime.step({}, .2).at("proposition_id") == "beta" && controllers[0]->begins == 0, "mismatched proposition cannot borrow another route authorization");
  controllers[1]->outcome = "succeeded"; runtime.step({}, .3);
  critic.set(alpha, "alpha", .99); critic.set(beta, "beta", .99);
  critic.decisions.at(beta.at("id")).confidence = .1; runtime.step({}, .4); // alpha starts
  critic.set(beta, "beta", .99); runtime.step({}, .5);
  critic.set(beta, "beta", .1); runtime.step({}, .6);
  controllers[0]->outcome = "succeeded"; runtime.step({}, .7);
  check(runtime.step({}, .8).is_null() && controllers[1]->begins == 1, "queued match expires when current evidence clears");
  f.apply("deactivate", {{"reason", "all routes disabled"}});
  runtime.step({}, .9);
  check(runtime.snapshot().at("routes").empty(), "profile deactivation removes every route");
}
void profile_replacement_tests() {
  Fixture f;
  const auto alpha = f.deploy(true, "alpha");
  const auto beta = f.deploy(true, "beta");
  f.apply("set_proposition_modes", {{"modes", {{"alpha", "online"}, {"beta", "online"}}}});
  RoutingCritic critic;
  critic.set(alpha, "alpha", .1); critic.set(beta, "beta", .1);
  std::vector<FakeController *> controllers;
  ProfileRuntime runtime(f.store, critic, [&] {
    auto result = std::make_unique<FakeController>(); controllers.push_back(result.get()); return result;
  });
  runtime.step({}, 0); runtime.step({}, .1);
  const auto replacement = f.deploy(true, "alpha");
  check(replacement.at("previous") == alpha.at("id") &&
        installed_recovery_routes(f.store.snapshot()).at("beta") == beta.at("id"), "redeployment replaces only its own proposition");
  critic.set(replacement, "alpha", .99);
  check(runtime.step({}, .2).at("kind") == "recovery_routes_updated", "replacement is prepared before the next live observation");
  check(!critic.authorized.contains(alpha.at("id").get<std::string>()) && critic.authorized.contains(beta.at("id").get<std::string>()),
        "replacing one critic authorization preserves unrelated routes");
  check(runtime.step({}, .3).at("deployment_id") == replacement.at("id"), "updated proposition dispatches its replacement recovery");
  f.apply("deactivate", {{"reason", "revoke all"}});
  check(runtime.step({}, .4).at("kind") == "fallback" && runtime.status == "held", "revoking deployed routes during recovery retains a hold");
}
void profile_failed_route_isolation_test() {
  Fixture f;
  const auto alpha = f.deploy(true, "alpha");
  const auto beta = f.deploy(true, "beta");
  f.apply("set_guidance", {{"failure_id", alpha.at("failure_id")}, {"guidance", "Replacement guidance invalidates this approval"}});
  f.apply("set_proposition_modes", {{"modes", {{"alpha", "online"}, {"beta", "online"}}}});
  RoutingCritic critic; critic.set(alpha, "alpha", 1.0); critic.set(beta, "beta", .99);
  ProfileRuntime runtime(f.store, critic, [] { return std::make_unique<FakeController>(); });
  runtime.step({}, 0);
  check(runtime.snapshot().at("route_errors").contains("alpha"), "unapproved route has its own diagnostic");
  check(runtime.step({}, .1).at("proposition_id") == "beta", "an invalid route cannot disable another approved recovery");
}
void profile_threshold_and_tie_tests() {
  Fixture f;
  const auto alpha = f.deploy(true, "alpha");
  const auto beta = f.deploy(true, "beta");
  const auto strict = f.deploy(true, "strict", .98);
  f.apply("set_proposition_modes", {{"modes", {{"alpha", "online"}, {"beta", "online"}, {"strict", "online"}}}});
  RoutingCritic critic;
  critic.set(alpha, "alpha", .95); critic.set(beta, "beta", .95); critic.set(strict, "strict", .97);
  std::vector<FakeController *> controllers;
  ProfileRuntime runtime(f.store, critic, [&] {
    auto result = std::make_unique<FakeController>(); controllers.push_back(result.get()); return result;
  });
  runtime.step({}, 0);
  check(runtime.step({}, .1).at("proposition_id") == "alpha", "equal eligible probabilities use deterministic proposition ordering");
  check(controllers[2]->begins == 0, "ninety percent floor never weakens a stricter approved threshold");
  controllers[0]->outcome = "succeeded"; runtime.step({}, .2);
  check(runtime.step({}, .3).at("proposition_id") == "beta", "second equal-probability match remains pending");
  controllers[1]->outcome = "succeeded"; runtime.step({}, .4);
  critic.set(strict, "strict", .981);
  check(runtime.step({}, .5).at("proposition_id") == "strict", "stricter route triggers once its approved threshold is met");
}
void execution_mode_tests() {
  Fixture f;
  const auto d = f.deploy(true);
  FakeCritic critic;
  FakeController controller;
  critic.detection->deployment_validated = true;
  critic.detection->deployment_id = d["id"];
  critic.detection->proposition_id = "target_moved";
  f.apply("set_proposition_modes", {{"modes", {{"target_moved", "shadow"}}}});
  const auto shadow_candidate = f.candidate();
  check(shadow_candidate.at("execution_mode") == "shadow" &&
        !f.store.snapshot().at("candidates").at(shadow_candidate.at("id").get<std::string>()).at("evidence").is_null(),
        "shadow still creates incidents with attached evidence");
  Runtime runtime(f.store, critic, controller);
  check(runtime.step({}, 0).is_null() && controller.begins == 0, "shadow does not auto activate");
  runtime.activate();
  check(runtime.step({}, 0.1).is_null() && controller.begins == 0 && controller.holds == 0, "shadow does not enforce even after activation");
  f.apply("set_proposition_modes", {{"modes", {{"target_moved", "online"}}}});
  check(runtime.step({}, 0.2)["kind"] == "recovery_started" && controller.begins == 1, "online immediately enforces without incident review");
  f.apply("set_proposition_modes", {{"modes", {{"target_moved", "shadow"}}}});
  check(runtime.step({}, 0.3)["kind"] == "fallback" && controller.holds == 1, "switch during recovery retains safe hold");
  rejects([&] { f.apply("set_proposition_modes", {{"modes", {{"target_moved", "invalid"}}}}); }, "invalid execution mode");
  Fixture automatic;
  const auto deployed = automatic.deploy(true);
  FakeCritic automatic_critic;
  FakeController automatic_controller;
  automatic_critic.detection->deployment_validated = true;
  automatic_critic.detection->deployment_id = deployed["id"];
  automatic_critic.detection->proposition_id = "target_moved";
  automatic.apply("set_proposition_modes", {{"modes", {{"target_moved", "online"}}}});
  Runtime online(automatic.store, automatic_critic, automatic_controller);
  check(online.step({}, 0)["kind"] == "recovery_started", "online installs activate automatically");
  online.deactivate();
  check(online.step({}, 1).is_null(), "manual deactivation stays disabled");
}
void authorized_handover_test() {
  Fixture f;
  const auto d = f.deploy(true);
  FakeCritic critic;
  FakeController executor;
  FakeAuthority authority;
  SwitchingRecoveryController controller(authority, executor);
  Runtime runtime(f.store, critic, controller);
  runtime.activate();
  runtime.step({}, 0);
  check(authority.acquisitions == 0, "arming alone does not switch controllers");
  critic.detection->deployment_validated = true;
  critic.detection->deployment_id = d["id"];
  critic.detection->proposition_id = "target_moved";
  check(runtime.step({}, 0.1)["kind"] == "recovery_started" &&
            authority.acquisitions == 1 && executor.begins == 1,
        "approved proposition drives verified controller takeover");
  executor.outcome = "succeeded";
  check(runtime.step({}, 0.2)["kind"] == "recovery_completed" &&
            authority.releases == 1, "runtime confirms complete handover round trip");
  critic.detection.reset();
  runtime.step({}, 0.3);
  critic.detection = Detection{"tiny", "target_moved", 0.99};
  critic.detection->deployment_validated = true;
  critic.detection->deployment_id = d["id"];
  critic.detection->proposition_id = "target_moved";
  runtime.step({}, 0.4);
  f.apply("deactivate", {{"reason", "operator revoked deployment"}});
  check(runtime.step({}, 0.5)["kind"] == "fallback" && authority.holds == 1 &&
            authority.releases == 1,
        "revocation during recovery retains fallback instead of blind release");
}
void runtime_handback_failure_tests() {
  for (int fault = 0; fault < 4; ++fault) {
    Fixture f;
    const auto deployment = f.deploy(true);
    FakeCritic critic;
    FakeController controller;
    Runtime runtime(f.store, critic, controller);
    critic.detection->deployment_id = deployment["id"];
    critic.detection->deployment_validated = true;
    critic.detection->proposition_id = "target_moved";
    runtime.activate();
    runtime.step({}, 0);
    controller.outcome = "succeeded";
    controller.handback = ControllerAdapter::Handback::pending;
    check(runtime.step({}, 0.1).is_null(), "handback can remain pending");
    if (fault == 0) controller.handback = ControllerAdapter::Handback::failed;
    if (fault == 1) controller.outcome = "authority_lost";
    if (fault == 3) f.apply("deactivate", {{"reason", "operator"}});
    const auto result = runtime.step({}, fault == 2 ? 2 : 0.2);
    check(result["kind"] == "fallback" && controller.resumes == 0 &&
              controller.holds == 1 && runtime.status == "held",
          "failed readiness, ownership loss, timeout or revoked approval forbids handback");
  }
}
void runtime_operator_halt_tests() {
  Fixture f;
  const auto deployment = f.deploy(true);
  FakeCritic critic;
  FakeController controller;
  Runtime runtime(f.store, critic, controller);
  critic.detection->deployment_id = deployment["id"];
  critic.detection->deployment_validated = true;
  critic.detection->proposition_id = "target_moved";
  runtime.activate();
  runtime.step({}, 0);
  controller.outcome = "operator_halt";
  const auto result = runtime.step({}, 0.1);
  check(result["reason"] == "operator intervention required" && runtime.status == "held",
        "explicit operator halt uses confirmed fallback authority");
  controller.outcome = "succeeded";
  check(runtime.step({}, 1000).is_null() && controller.resumes == 0 && controller.holds == 1,
        "later success and elapsed time cannot release operator halt");
}
void runtime_activation_rollback_tests() {
  for (const bool prepares : {false, true}) {
    Fixture f; f.deploy(true);
    FakeCritic critic; FakeController controller; controller.prepare_ack = prepares;
    Runtime runtime(f.store, critic, controller);
    if (prepares) { runtime.activate(); runtime.deactivate(); }
    else { rejects([&] { runtime.activate(); }, "controller adapter refused"); check(runtime.status == "blocked", "failed activation remains blocked"); }
    check(critic.authorization_clears == 1 && controller.begins == 0 && controller.holds == 0,
          "failed activation or disarming clears critic authority without actuator intervention");
  }
}
void critic_reconfiguration_tests() {
  Json profile = {{"installed_deployment", nullptr}, {"revision", 1}};
  Json state = {{"runtime", {{"status", "disabled"}, {"authority_retained", false}, {"profile_revision", 1}}}};
  check(critic_reconfiguration_allowed(profile, state), "passive observation can adopt next model");
  for (const auto *status : {"nominal", "recovering", "held", "fault_unconfirmed_hold"}) {
    state["runtime"]["status"] = status;
    check(!critic_reconfiguration_allowed(profile, state), "model switch cannot interrupt armed or retained recovery");
  }
  state["runtime"]["status"] = "disabled";
  state["runtime"]["authority_retained"] = true;
  check(!critic_reconfiguration_allowed(profile, state), "disarmed fallback still retains authority");
  state["runtime"]["authority_retained"] = false; profile["installed_deployment"] = "approved";
  check(!critic_reconfiguration_allowed(profile, state), "installed recovery pins observer model generation");
  profile["installed_deployment"] = nullptr;
  profile["revision"] = 2;
  check(!critic_reconfiguration_allowed(profile, state), "stale pre-deactivation snapshot cannot authorize model switch");
  check(!critic_reconfiguration_allowed(profile, Json::object()), "unknown runtime receipt defers model switch");
}
void runtime_tests() {
  Fixture f;
  const auto deployment = f.deploy(true);
  FakeCritic critic;
  FakeController controller;
  Runtime r(f.store, critic, controller);
  critic.detection->deployment_id = deployment["id"];
  critic.detection->deployment_validated = true;
  critic.detection->proposition_id = "target_moved";
  r.activate();
  check(critic.loaded_contract.at("runtime_activation").at("deployment_id") == deployment.at("id"),
        "critic activation binds approved deployment identity");
  critic.consume_monitor = true;
  check(critic.evaluate({}).has_value() && !critic.evaluate({}), "monitor notification is consumed once");
  check(r.step({}, 0)["kind"] == "recovery_started", "recovery begins");
  const auto started = f.store.pending_enforcements();
  check(started.size() == 1 && started[0]["outcome"] == "unknown",
        "enforcement start is durably queued");
  controller.outcome = "succeeded";
  critic.exit_observable = false;
  check(r.step({}, 0.04).is_null() && r.status == "recovering",
        "controller success with unknown exit evidence cannot resume nominal");
  critic.exit_observable = true;
  critic.exit_score = 0;
  check(r.step({}, 0.06).is_null(), "exit gate must be positively satisfied");
  critic.exit_score = 1;
  controller.handback = ControllerAdapter::Handback::pending;
  check(r.step({}, 0.08).is_null() && r.status == "recovering" && controller.resumes == 0,
        "runtime waits for client readiness after action and critic exit success");
  check(!controller.handback_context.at("episode_id").get<std::string>().empty() &&
            controller.handback_context.at("deployment_id") == deployment["id"],
        "handback preparation binds the active episode and approved deployment");
  controller.handback = ControllerAdapter::Handback::ready;
  check(r.step({}, 0.1)["kind"] == "recovery_completed",
        "completion acknowledged");
  const auto completed = f.store.pending_enforcements();
  check(completed.size() == 1 && completed[0]["outcome"] == "completed" &&
            completed[0]["ended_wall_ns"].is_number_integer(),
        "terminal enforcement outcome replaces the pending start record");
  f.store.acknowledge_enforcements(started);
  check(f.store.pending_enforcements().size() == 1 &&
            f.store.pending_enforcements()[0]["outcome"] == "completed",
        "acknowledging an in-flight start cannot erase its terminal update");
  f.store.acknowledge_enforcements(completed);
  check(f.store.pending_enforcements().empty(),
        "acknowledged enforcement leaves the durable outbox");
  check(r.step({}, 0.2).is_null(), "latched evidence does not retrigger");
  critic.detection.reset();
  r.step({}, 0.3);
  critic.detection = Detection{"tiny", "target_moved", 0.99};
  critic.detection->deployment_id = deployment["id"];
  critic.detection->deployment_validated = true;
  critic.detection->proposition_id = "target_moved";
  check(r.step({}, 0.4)["kind"] == "recovery_started",
        "new rising evidence triggers");
  check(r.step({}, 1.4)["kind"] == "fallback", "monotonic timeout");
  r.deactivate();
  r.activate();
  r.step({}, 2);
  controller.outcome = "failed";
  check(r.step({}, 2.1)["kind"] == "recovery_retry", "bounded retry");
  check(r.step({}, 2.2)["kind"] == "fallback", "retry exhaustion");
  r.deactivate();
  r.activate();
  check(r.step({}, 3, false)["kind"] == "blocked",
        "stale observations cannot initiate intervention");
  r.deactivate();
  r.activate();
  controller.hold_ack = false;
  r.step({}, 3.9);
  check(r.step({}, 4, false)["hold_acknowledged"] == false &&
            r.status == "fault_unconfirmed_hold",
        "no false hold claim");
  controller.hold_ack = true;
  r.deactivate();
  r.activate();
  f.apply("deactivate", {{"reason", "operator"}});
  check(r.step({}, 5)["kind"] == "blocked", "deployment change blocks without takeover");
}
} // namespace
void profile_configuration_tests() {
  Fixture f;
  Json desired={{"configuration_revision",8},{"propositions",{
    {"grasp",{{"id","grasp"},{"boundary","Grasp was not established"},{"execution_mode","online"},
      {"recovery_action","retreat_checkpoint"}}},
    {"retention",{{"id","retention"},{"boundary","Object was dropped"},{"execution_mode","shadow"},
      {"recovery_action","retreat_checkpoint"}}}}}};
  f.apply("set_profile_configuration",desired);
  auto state=f.store.snapshot();
  check(state.at("propositions").size()==2 && state.at("proposition_modes").at("grasp")=="online",
    "authoritative profile installs new propositions and modes atomically");
  check(state.at("propositions").at("grasp").at("recovery_action")=="retreat_checkpoint" &&
    state.at("propositions").at("grasp").at("recovery").is_null(),"selected recovery never fabricates approval");
  check(!state.at("recovery_preparation").at("grasp").at("blockers").empty(),
    "new propositions prepare controllers without needing failure evidence");
  check(state.at("recovery_preparation").at("grasp").at("controller_preparation_id")==
    state.at("recovery_preparation").at("retention").at("controller_preparation_id") &&
    state.at("failures").empty() && state.at("candidates").empty(),
    "same action and embodiment share a controller before either failure has occurred");
  check(Store(f.store.root).snapshot().at("recovery_preparation")==state.at("recovery_preparation"),
    "controller preparation reconciles at startup without a new profile edit");
  const auto original=state.at("propositions").at("grasp");
  f.apply("set_profile_configuration",desired);
  check(f.store.snapshot().at("propositions").at("grasp")==original,"same configuration preserves runtime state");
  auto c=f.candidate();
  f.apply("accept_failure",{{"candidate_id",c.at("id")},{"proposition_id","grasp"},
    {"description","Grasp was not established"},{"guidance","Retreat and realign"}});
  state=f.store.snapshot();
  check(state.at("jobs").empty() && state.at("controller_preparations").size()==1,
    "two triggers share one embodiment/action preparation independently of accepted evidence");
  check(state.at("recovery_preparation").at("grasp").at("status")=="workcell_integration_required",
    "missing physical topology is explicit and never fabricated");
  desired["configuration_revision"]=9;
  desired["propositions"]["grasp"]["execution_mode"]="shadow";
  f.apply("set_profile_configuration",desired);
  state=f.store.snapshot();
  check(state.at("controller_preparations").size()==1 && state.at("propositions").at("grasp").at("snapshots").size()==1,
    "mode changes retain evidence and do not duplicate preparation");
  desired["configuration_revision"]=10;
  desired["propositions"]["grasp"]["recovery_action"]="halt_until_operator";
  f.apply("set_profile_configuration",desired);
  state=f.store.snapshot();
  check(state.at("controller_preparations").size()==2 && state.at("propositions").at("grasp").at("snapshots").size()==1,
    "action edits supersede preparation without losing detection evidence");
  desired["configuration_revision"]=11;
  desired["propositions"].erase("retention");
  desired["propositions"]["grasp"]["boundary"]="Different semantic boundary";
  f.apply("set_profile_configuration",desired);
  state=f.store.snapshot();
  check(!state.at("propositions").contains("retention") && state.at("proposition_history").contains("retention") &&
    !state.at("proposition_modes").contains("retention"),"deleted propositions leave the active set but retain audit history");
  check(state.at("propositions").at("grasp").at("snapshots").empty() && !state.at("failures").empty(),
    "semantic edits invalidate old training examples while retaining incident history");
  rejects([&]{ auto bad=desired;bad["configuration_revision"]=10;f.apply("set_profile_configuration",bad); },"stale profile");
  rejects([&]{ auto bad=desired;bad["propositions"]=Json::object();f.apply("set_profile_configuration",bad); },"revision reused");
  rejects([&]{ auto bad=desired;bad["configuration_revision"]=12;bad["propositions"]["grasp"]["recovery_action"]="invented";
    f.apply("set_profile_configuration",bad); },"unknown recovery action");
  check(f.store.snapshot().at("profile_configuration")==desired,"rejected edits roll back atomically");
  desired["configuration_revision"]=12;desired["propositions"]=Json::object();
  f.apply("set_profile_configuration",desired);
  check(f.store.snapshot().at("propositions").empty() && installed_recovery_routes(f.store.snapshot()).empty(),
    "removing the final proposition clears the runtime set");
  Fixture live;
  const auto deployed=live.deploy(true);
  FakeCritic critic;FakeController controller;
  critic.detection->deployment_validated=true;critic.detection->deployment_id=deployed.at("id");
  critic.detection->proposition_id="target_moved";
  Runtime runtime(live.store,critic,controller);runtime.activate();
  check(runtime.step({},0).at("kind")=="recovery_started","fixture has actual recovery authority before the edit");
  live.apply("set_profile_configuration",{{"configuration_revision",1},{"propositions",Json::object()}});
  check(runtime.step({},.1).at("kind")=="fallback" && controller.holds==1,
    "deleting an active proposition retains a verified hold instead of releasing to policy");
  check(live.store.snapshot().at("deployments").contains(deployed.at("id").get<std::string>()) &&
    installed_recovery_routes(live.store.snapshot()).empty(),"deletion revokes the active route but preserves its audit record");
  Fixture managed;
  Json configured={{"configuration_revision",1},{"propositions",{{"target_moved",{
    {"boundary","Target moved"},{"recovery_action","retreat_checkpoint"},{"execution_mode","online"}}}}}};
  managed.apply("set_profile_configuration",configured);
  const auto installed=managed.deploy(true);
  configured["configuration_revision"]=2;configured["propositions"]["target_moved"]["execution_mode"]="shadow";
  managed.apply("set_profile_configuration",configured);
  check(installed_recovery_routes(managed.store.snapshot()).at("target_moved")==installed.at("id"),
    "mode-only edits preserve the exact approved deployment for later reactivation");
  configured["configuration_revision"]=3;configured["propositions"]["target_moved"]["recovery_action"]="pause_reobserve";
  managed.apply("set_profile_configuration",configured);
  check(installed_recovery_routes(managed.store.snapshot()).empty() &&
    managed.store.snapshot().at("propositions").at("target_moved").at("recovery").is_null(),
    "changing recovery action revokes the previous route and attachment");
  rejects([&]{managed.apply("deploy",{{"bundle_id",installed.at("bundle_id")}});},"only current approved");
}
void inference_suspension_tests() {
  Fixture f;
  Json execution={{"schema_version",1},{"controller_manager",Json::object()},
    {"nominal_controller",Json::object()},{"recovery_controller",Json::object()},
    {"fallback_controller",Json::object()},{"recovery_adapters",Json::object()},
    {"recovery_environment",{{"provider_id","cell"},{"predicate_ids",{"physical_ready"}}}}};
  Json gate={{"kind","workcell_ready"},{"proposition_id","target_moved"},
    {"query_id","physical-ready"},{"predicate_id","physical_ready"},{"recovery_id","retreat"},
    {"threshold",.5},{"max_age_ms",100},{"persistence_ms",0}};
  const auto bundle=f.bundle(true,"target_moved",.7,{{"exit_gate",gate},{"execution_binding",execution},
    {"execution_binding_hash",digest(execution)}});
  f.apply("approve_bundle",{{"bundle_id",bundle.at("id")},{"content_hash",bundle.at("content_hash")}});
  const auto deployment=f.apply("deploy",{{"bundle_id",bundle.at("id")}});
  FakeCritic critic;FakeController controller;
  critic.detection->deployment_validated=true;critic.detection->deployment_id=deployment.at("id");
  critic.detection->proposition_id="target_moved";
  Runtime runtime(f.store,critic,controller);runtime.activate();
  Observations observations;observations.receipt_ros_ns=1000000000;
  check(runtime.step(observations,0).at("kind")=="recovery_started" && critic.pauses==1 && runtime.decisions_suspended(),
    "failure inference is quiesced before control takeover");
  controller.outcome="succeeded";controller.handback=ControllerAdapter::Handback::pending;
  observations.receipt_ros_ns+=1000000;
  controller.report={{"workcell_state",{{"binding_hash",digest(f.binding)},
    {"execution_binding_hash",digest(execution)},{"provider_id","cell"},{"epoch",0},
    {"t_ns",observations.receipt_ros_ns},{"scene_revision","scene"},{"quiescent",true},
    {"predicates",{{"physical_ready",{{"observable",true},{"satisfied",true}}}}}}}};
  check(runtime.step(observations,.1).is_null() && runtime.decisions_suspended() && critic.completions==0 &&
    critic.exit_calls==0 && controller.resumes==0,"completed motion does not resume failure inference while handback is pending");
  controller.handback=ControllerAdapter::Handback::ready;
  check(runtime.step(observations,.2).at("kind")=="recovery_completed" && !runtime.decisions_suspended() &&
    critic.completions==1 && critic.exit_calls==0 && controller.resumes==1,
    "measured completion and verified nominal transfer resume inference without evaluating the failure model for exit");
  Fixture refused;const auto d=refused.deploy(true);
  FakeCritic busy;FakeController untouched;busy.pause_ack=false;
  busy.detection->deployment_validated=true;busy.detection->deployment_id=d.at("id");busy.detection->proposition_id="target_moved";
  Runtime blocked(refused.store,busy,untouched);blocked.activate();
  check(blocked.step({},0).at("kind")=="blocked" && untouched.begins==0 && busy.completions==0,
    "an inference that cannot drain prevents recovery motor takeover");
}
void autonomous_controller_tests() {
  Fixture f;
  f.apply("set_profile_configuration",{{"configuration_revision",1},{"propositions",{
    {"grasp",{{"boundary","Grasp failed"},{"recovery_action","retreat_checkpoint"},{"execution_mode","online"}}},
    {"drop",{{"boundary","Object dropped"},{"recovery_action","retreat_checkpoint"},{"execution_mode","online"}}}}}});
  Json bootstrap={{"schema_version",1},{"kind","so101_control_provisioning"},{"profile_id",f.store.snapshot().at("profile_id")},
    {"binding_hash",digest(f.binding)},{"ready_for_routes",false},{"blockers",{"workspace geometry required"}},
    {"snapshot",{{"binding",f.binding},{"binding_hash",digest(f.binding)}}}};
  f.apply("reconcile_controller_routes",{{"reconciliation_key","bootstrap"},{"provisioning",bootstrap},{"physical_model",nullptr}});
  check(f.store.snapshot().at("controller_route_blockers").at("installation").at(0)=="workspace geometry required",
    "bootstrap works without a model, incident, or actuation permission");
  const auto params=f.root/"planning.yaml";{ std::ofstream out(params);out<<"unit test fixture"; }
  const auto site=f.root/"site.json";
  Json qualification={{"scope","physical_workcell"},{"reviewer","unit test fixture"}};
  atomic_json(site,{{"qualification",qualification}});
  Json calibration={{"fixture","verified by the separate driver tests"}};
  Json execution={{"schema_version",1},{"controller_manager",{{"id","rearguard_manager"}}},
    {"nominal_controller",{{"id","rearguard_nominal"}}},{"recovery_controller",{{"id","rearguard_recovery"}}},
    {"fallback_controller",{{"id","rearguard_hold"}}},{"recovery_adapters",Json::object()},
    {"recovery_environment",{{"provider_id","cell"},{"calibration_sha256",digest(calibration)},
      {"predicate_ids",{"physical_ready"}},
      {"workcell",{{"planner",{{"parameters_file",params.string()},{"sha256",file_hash(params)}}}}}}}};
  auto provision=bootstrap;provision["ready_for_routes"]=true;provision["blockers"]=Json::array();
  provision["calibration"]=calibration;provision["qualification"]=qualification;
  provision["site_config_path"]=site.string();provision["site_config_sha256"]=file_hash(site);
  provision["snapshot"]["execution_binding"]=execution;provision["snapshot"]["execution_binding_hash"]=digest(execution);
  const auto model=f.root/"physical-model";fs::create_directories(model);
  Json manifest={{"trained",true},{"tensor_contract_version",2},{"propositions",{
    {{"id","grasp"},{"definition","Grasp failed"}},{{"id","drop"},{"definition","Object dropped"}}}}};
  atomic_json(model/"manifest.json",manifest);
  Json files=Json::array();
  for (const auto *name : {"vision.onnx","sensor.onnx","embodiment.onnx","fusion.onnx","decision.onnx"}) {
    std::ofstream out(model/name);out<<"unit test graph fixture";
  }
  for (const auto *name : {"manifest.json","vision.onnx","sensor.onnx","embodiment.onnx","fusion.onnx","decision.onnx"})
    files.push_back({{"name",name},{"sha256",file_hash(model/name)}});
  Json physical={{"admitted",true},{"model_id","unit-test-physical-model"},
    {"profile_id",f.store.snapshot().at("profile_id")},{"binding_hash",digest(f.binding)},
    {"path",model.string()},{"files",files},{"active_proposition_ids",{"grasp","drop"}}};
  const auto result=f.apply("reconcile_controller_routes",{{"reconciliation_key","qualified"},
    {"provisioning",provision},{"physical_model",physical}});
  auto state=f.store.snapshot();
  check(state.at("failures").empty() && state.at("candidates").empty() && state.at("jobs").empty(),
    "controller installation never synthesizes failure evidence or an incident");
  if (!result.at("installed").empty()) {
    check(result.at("installed").size()==2,"ROS action compiler installs both configured trigger routes");
    const auto &a=state.at("deployments").at(result.at("installed").at("grasp").get<std::string>());
    const auto &b=state.at("deployments").at(result.at("installed").at("drop").get<std::string>());
    check(a.at("controller_id")==b.at("controller_id") && !a.contains("failure_id"),
      "two independent decision routes share one controller without failure IDs");
    FakeCritic critic;FakeController controller;
    Runtime runtime(f.store,critic,controller,result.at("installed").at("grasp"));runtime.activate();
    check(runtime.status=="nominal","runtime activation does not require accepted failures");
    // A real robot package plus a bounded controller envelope needs no room
    // model, planner configuration, incident, reviewer or external facts node.
    const auto urdf=f.root/"robot.urdf";{std::ofstream out(urdf);out<<"<robot name='fixture'/>";}
    const auto description_manifest=f.root/"description.json";atomic_json(description_manifest,{{"robot","so101"}});
    Json description={{"robot","so101"},{"version","1.0.0"},{"path",urdf.string()},
      {"urdf_sha256",file_hash(urdf)},{"manifest_path",description_manifest.string()},{"manifest_sha256",file_hash(description_manifest)}};
    auto bounded=provision;
    bounded["installation_kind"]="bounded_measured";bounded["robot_description"]=description;
    bounded.erase("site_config_path");bounded.erase("qualification");
    auto bounded_execution=execution;
    bounded_execution["recovery_adapters"]["history"]={{"mode","bounded_measured"},{"max_excursion_rad",.5},{"max_duration_s",30}};
    bounded_execution["recovery_environment"]["workcell"]={{"facts_mode","bounded_measured"},
      {"workspace_collision_checked",false},{"robot_description",description}};
    bounded["snapshot"]["execution_binding"]=bounded_execution;
    bounded["snapshot"]["execution_binding_hash"]=digest(bounded_execution);
    bounded["site_config_sha256"]=digest(bounded_execution);
    const auto bounded_result=f.apply("reconcile_controller_routes",{{"reconciliation_key","bounded"},
      {"provisioning",bounded},{"physical_model",physical}});
    check(bounded_result.at("installed").size()==2,"bounded installed route does not require table or scene geometry");
    const auto untrained=f.apply("reconcile_controller_routes",{{"reconciliation_key","no-model"},
      {"provisioning",bounded},{"physical_model",nullptr}});
    check(untrained.at("installed").empty() && f.store.snapshot().contains("control_provisioning"),
      "untrained decision routes cannot prevent independent controller provisioning");
    const auto preparation=f.store.snapshot().at("recovery_preparation");
    check(preparation.at("grasp").at("controller_preparation_id")==preparation.at("drop").at("controller_preparation_id"),
      "controller preparation remains shared without a decision model");
    auto changed=bounded;changed["robot_description"]["urdf_sha256"]=std::string(64,'0');
    rejects([&]{f.apply("reconcile_controller_routes",{{"reconciliation_key","tampered"},
      {"provisioning",changed},{"physical_model",physical}});},"robot-description artifact changed");
    physical["active_proposition_ids"]={"grasp"};
    f.apply("reconcile_controller_routes",{{"reconciliation_key","model-change"},{"provisioning",provision},{"physical_model",physical}});
    check(!installed_recovery_routes(f.store.snapshot()).contains("drop") &&
      f.store.snapshot().at("controller_route_blockers").contains("drop"),"unsupported decision routes are revoked independently of shared controller preparation");
  } else check(result.at("blockers").at("grasp").get<std::string>().find("compiler is unavailable")!=std::string::npos,
    "builds without ROS never claim a physical controller was installed");
}
int main() {
  try {
    event_tests();
    change_notification_tests();
    check(encoded(Json::parse(
              "{\"z\":1e-5,\"a\":1e15,\"x\":1e16,\"unicode\":\"α\"}")) ==
              "{\"a\":1000000000000000.0,\"unicode\":\"\\u03b1\",\"x\":1e+16,"
              "\"z\":1e-05}",
          "legacy hash encoding");
    check(
        digest(Json::object()) ==
            "44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a",
        "SHA256 known vector");
    binding_tests();
    evidence_tests();
    incident_timing_tests();
    capture_context_tests();
    workflow_tests();
    profile_configuration_tests();
    inference_suspension_tests();
    autonomous_controller_tests();
    recipe_workflow_tests();
    handover_tests();
    authorization_tests();
    profile_routing_tests();
    profile_recovery_cooldown_tests();
    profile_probability_and_isolation_tests();
    profile_replacement_tests();
    profile_failed_route_isolation_test();
    profile_threshold_and_tie_tests();
    execution_mode_tests();
    authorized_handover_test();
    runtime_handback_failure_tests();
    runtime_operator_halt_tests();
    runtime_activation_rollback_tests();
    critic_reconfiguration_tests();
    runtime_tests();
    std::cout << checks << " native observation/workflow checks passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
