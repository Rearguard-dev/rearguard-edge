#include "common.hpp"
#include "store.hpp"
#include "sync.hpp"
#include "service.hpp"
#include "history_recovery.hpp"
#include "execution_binding.hpp"
#ifdef HARNESS_WITH_RECOVERY_ROS
#include "ros_library_recovery.hpp"
#endif
#include <iostream>
namespace harness::observation {
namespace {
Json workflow(const Options &o) {
  const auto root = o.path("--store");
  if (o.command == "sync" || o.command == "sync-once")
    return run_workflow_sync(o, o.command == "sync-once");
  if (o.command == "init") {
    o.allow("--store --config --profile-id");
    return Store::create(root, o.need("--config"),
                         o.get("--profile-id")).snapshot();
  }
  Store store(root);
  if (o.command == "recovery-capabilities") {
    o.allow("--store");
#ifdef HARNESS_WITH_RECOVERY_ROS
    return {{"schema_version", 1}, {"binding_hash", store.snapshot().at("binding_hash")},
            {"implementations", installed_recovery_implementations("/proc/self/exe")},
            {"workcell_qualified", false}, {"enforcement_authorized", false}};
#else
    throw std::runtime_error("this executable was built without the ROS recovery library");
#endif
  }
  if (o.command == "show") {
    o.allow("--store");
    return store.snapshot();
  }
  if (o.command == "outbox") {
    o.allow("--store --after");
    return {{"connector", "profile_snapshot_sync"},
            {"delivery_status", "local_audit_history"},
            {"events", store.outbox(o.integer("--after", 0))}};
  }
  if (o.command == "artifact") {
    o.allow("--store --kind --file");
    const auto kind = o.need("--kind");
    require(kind != "evidence_mcap",
            "use export-window to attach recorded evidence");
    return store.import_artifact(o.need("--file"), kind);
  }
  if (o.command == "apply") {
    o.allow("--store --operation --payload --actor --expected-revision "
            "--request-id");
    o.need("--expected-revision");
    const auto op = o.need("--operation");
    require(
        op != "candidate" && op != "attach_evidence",
        "candidate and evidence registration require the observer/exporter");
    return store.apply(
        {{"schema_version", 1},
         {"request_id", o.get("--request-id", unique_id())},
         {"actor", o.need("--actor")},
         {"expected_revision", o.integer("--expected-revision", -1)},
         {"operation", op},
         {"payload", read_json(o.need("--payload"))}});
  }
  if (o.command == "generation-request" || o.command == "recipe-request") {
    o.allow("--store --job --out");
    const auto job = store.snapshot()["jobs"].at(o.need("--job"));
    const bool recipe = o.command == "recipe-request";
    require(job["status"] == (recipe ? "awaiting_recipe_validation" : "awaiting_external_generator"),
            "request no longer pending or has a different workflow kind");
    const auto artifact =
        store.verify_artifact(job["evidence"], "evidence_mcap");
    const auto out = o.path("--out");
    require(fs::create_directory(out), "output directory already exists");
    fs::copy_file(artifact, out / "evidence.mcap");
    atomic_json(out / "request.json", job);
    if (recipe && (job.value("recovery_action", "") == "retreat_checkpoint" ||
        (!job.contains("recovery_action") && job.value("guidance", "") == "Retreat to checkpoint"))) {
      const auto binding = job.at("binding");
      require(digest(binding) == job.at("binding_hash").get<std::string>(), "recipe request binding changed");
      Json contract = Json::object();
      if (job.contains("recovery_action")) contract["selected_recovery_action"]=job.at("recovery_action");
      if (job.contains("execution_binding")) {
        contract["execution_binding"] = job.at("execution_binding");
        contract["execution_binding_hash"] = job.at("execution_binding_hash");
      }
      const auto execution = resolve_execution_binding(binding,contract);
      if (execution.contains("recovery_controller") && execution.contains("recovery_adapters")) {
#ifdef HARNESS_WITH_RECOVERY_ROS
        const auto implementations = installed_recovery_implementations("/proc/self/exe");
        contract["controller_id"] = execution.at("recovery_controller").at("id");
        atomic_json(out / "recipe.json", automatic_history_retreat_recipe(binding,contract,implementations));
        Json deployment = {{"binding",binding},{"binding_hash",job.at("binding_hash")},{"status","awaiting_validation"}};
        if (contract.contains("execution_binding")) {
          deployment["execution_binding"] = contract.at("execution_binding");
          deployment["execution_binding_hash"] = contract.at("execution_binding_hash");
        }
        atomic_json(out / "execution-binding.json",deployment);
#endif
      } else {
        atomic_json(out / "preparation.json", {{"status","requires_workcell_integration"},
          {"checkpoint_source","measured_joint_history"},{"lookback_ms",5000},{"alignment_lead_ms",500},
          {"named_checkpoint_required",false},
          {"reason","Recovery controller, arm limits, current-scene validation and client handback are not bound."}});
      }
    }
    return {{"path", out.string()},
            {"status", recipe ? "ready_for_recipe_validation" : "ready_for_external_generator"},
            {"input_hash", job["input_hash"]},
            {"network_request_sent", false}};
  }
  if (o.command == "export-window") {
    o.allow("--store --session --candidate");
    const auto state = store.snapshot();
    const auto id = o.need("--candidate");
    const auto &candidate = state["candidates"].at(id);
    const auto session = o.path("--session");
    const auto meta = read_json(session / "session.json");
    require(candidate["session_id"] == meta["session_id"],
            "candidate belongs to a different recording session");
    if (!candidate["evidence"].is_null()) {
      store.verify_artifact(candidate["evidence"], "evidence_mcap");
      return {{"artifact", candidate["evidence"]}, {"already_attached", true}};
    }
    const auto temp =
        fs::temp_directory_path() / ("harness-window-" + unique_id());
    try {
      const auto path = export_window(session, candidate["window"], temp);
      const auto artifact = store.import_artifact(path, "evidence_mcap");
      fs::remove_all(temp);
      return store.apply(
          {{"schema_version", 1},
           {"request_id", "evidence-" + id},
           {"actor", "edge_exporter"},
           {"expected_revision", state["revision"]},
           {"operation", "attach_evidence"},
           {"payload", {{"candidate_id", id}, {"artifact", artifact}}}});
    } catch (...) {
      fs::remove_all(temp);
      throw;
    }
  }
  throw std::runtime_error("unknown workflow command: " + o.command);
}
Json observe(const Options &o) {
  if (o.command == "start") {
    o.allow("--config --session --store --storage --domain-id --wall-timeout --critic-bundle --critic-client --physical-critic-bundle --physical-critic-selection");
    return ros_start(o);
  }
  if (o.command == "profile" && o.values.contains("--config")) {
    o.allow("--config");
    return load_config(o.need("--config"));
  }
  const auto session = o.path("--session");
  const auto meta = read_json(session / "session.json");
  if (o.command == "profile") {
    o.allow("--session");
    return !meta.value("workflow_store", Json()).is_null()
               ? Store(meta["workflow_store"].get<std::string>()).snapshot()
               : meta["config"];
  }
  if (o.command == "status" || o.command == "windows" ||
      o.command == "proposals") {
    o.allow("--session");
    auto state = read_json(session / "state.json");
    if (o.command != "status")
      return state.at(o.command);
    state["heartbeat_age_wall_s"] =
        static_cast<double>(wall_ns() -
                            state.value<Ns>("heartbeat_wall_ns", 0)) /
        1e9;
    return state;
  }
  if (o.command == "capture") {
    o.allow("--session --before --after --label");
    o.need("--label");
  } else if (o.command == "candidate") {
    o.allow("--session --before --after --label --detector-id --evidence-class "
            "--confidence");
    o.need("--evidence-class");
    o.need("--confidence");
  } else if (o.command == "promote") {
    o.allow("--session --window --description --operator");
    o.need("--window");
    o.need("--description");
    o.need("--operator");
  } else if (o.command == "activate")
    o.allow("--session");
  else
    throw std::runtime_error("unknown observation command: " + o.command);
  return ros_request(o, meta);
}
Json scan(const Options &o) {
  if (o.command == "setup") {
    o.allow("--out --domain-min --domain-max --parallelism --settle-ms");
    require(o.integer("--settle-ms", 750) >= 0 &&
                o.integer("--settle-ms", 750) <= 10000,
            "settle-ms must be between 0 and 10000");
    auto result = ros_discover(o);
    if (o.values.contains("--out")) {
      const auto output = fs::absolute(o.need("--out"));
      require(output.filename() != ".", "--out must name a file");
      if (!output.parent_path().empty())
        fs::create_directories(output.parent_path());
      atomic_json(output, result);
      result["output"] = output.string();
    }
    return result;
  }
  if (o.command == "runtime") {
    o.allow("--config --session --store --storage --domain-id --wall-timeout");
    o.need("--domain-id");
    return ros_start(o);
  }
  throw std::runtime_error("unknown scan command: " + o.command);
}
} // namespace
int command_main(const std::string &group, int argc, char **argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--help") {
      const std::map<std::string, std::string> usage =
          group == "observe"
              ? std::map<
                    std::string,
                    std::string>{{"start",
                                  "--config FILE|so101 --session DIR [--store DIR] "
                                  "[--storage mcap|sqlite3] [--domain-id 71] "
                                  "[--wall-timeout 1800]"},
                                 {"profile", "--config FILE|so101 | --session DIR"},
                                 {"status", "--session DIR"},
                                 {"windows", "--session DIR"},
                                 {"proposals", "--session DIR"},
                                 {"activate", "--session DIR"},
                                 {"capture", "--session DIR --label TEXT "
                                             "[--before 5] [--after 3]"},
                                 {"candidate",
                                  "--session DIR --evidence-class TEXT "
                                  "--confidence NUMBER [--detector-id TEXT] "
                                  "[--before 5] [--after 3] [--label TEXT]"},
                                 {"promote",
                                  "--session DIR --window ID --description "
                                  "TEXT --operator TEXT"}}
              : group == "scan"
                    ? std::map<std::string, std::string>{
                          {"setup", "[--domain-min 0] [--domain-max 232] "
                                    "[--settle-ms 750] [--parallelism 16] "
                                    "[--out inventory.json]"},
                          {"runtime", "--config FILE|so101 --session DIR [--store "
                                      "DIR] [--storage mcap|sqlite3] "
                                      "--domain-id N [--wall-timeout 1800]"}}
              : group == "service"
                    ? std::map<std::string, std::string>{
                          {"start", "[--config FILE|so101] [--robot-id UUID] "
                                    "[--domain-id N] [--storage mcap|sqlite3]"},
                          {"status", ""}, {"stop", ""},
                          {"uploader", "--store DIR (--session DIR|--sessions-root DIR) [--credentials FILE] "
                                       "[--backend-url URL] [--interval-ms 2000]"}}
                    : std::map<std::string, std::string>{
                    {"init", "--store DIR --config FILE|so101 [--profile-id ID]"},
                    {"show", "--store DIR"},
                    {"outbox", "--store DIR [--after 0]"},
                    {"artifact", "--store DIR --kind "
                                 "demonstration_mcap|critic_model|recovery_"
                                 "model|validation_report --file FILE"},
                    {"apply",
                     "--store DIR --operation OP --payload FILE --actor TEXT "
                     "--expected-revision N [--request-id ID]"},
                    {"export-window",
                     "--store DIR --session DIR --candidate ID"},
                    {"generation-request", "--store DIR --job ID --out DIR"},
                    {"recipe-request", "--store DIR --job ID --out DIR"},
                    {"recovery-capabilities", "--store DIR"},
                    {"sync", "--store DIR --robot-id UUID [--credentials FILE] "
                             "[--backend-url URL] [--interval-ms 2000]"},
                    {"sync-once", "--store DIR --robot-id UUID [--credentials FILE] "
                                  "[--backend-url URL] [--interval-ms 2000]"}};
      require(usage.contains(argv[0]), "unknown subcommand");
      std::cout << "rearguard " << group << ' ' << argv[0] << ' '
                << usage.at(argv[0]) << '\n';
      return 0;
    }
    if (argc == 0 || (argc == 1 && std::string(argv[0]) == "--help")) {
      std::cout
          << "rearguard " << group
          << (group == "observe" ? " <start|profile|status|windows|proposals|"
                                   "capture|candidate|promote|activate>\n"
              : group == "scan" ? " <setup|runtime>\n"
              : group == "service" ? " <start|status|stop|uploader>\n"
                                 : " <init|show|outbox|artifact|apply|export-"
                                   "window|generation-request|sync|sync-once>\n")
          << "See edge/observation/README.md and WORKFLOW.md for options.\n";
      return argc == 0 ? 1 : 0;
    }
    Options o(argc, argv);
    const auto result = group == "observe" ? observe(o)
                        : group == "scan"  ? scan(o)
                        : group == "service" ? service_command(o)
                                               : workflow(o);
    if (!result.is_null())
      std::cout << result.dump(2) << std::endl;
    return result.is_object() && result.contains("ok") && result["ok"] == false
               ? 1
               : 0;
  } catch (const std::exception &error) {
    std::cerr << "harness " << group << ": " << error.what() << '\n';
    return 1;
  }
}
} // namespace harness::observation
