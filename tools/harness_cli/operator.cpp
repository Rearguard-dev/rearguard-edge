#include "operator.hpp"
#include "common.hpp"
#include "events.hpp"
#include "service.hpp"
#include "terminal.hpp"
#include <sqlite3.h>
#include <algorithm>
#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <vector>

namespace harness::cli {
namespace {
using namespace harness::observation;
namespace ui = harness::terminal;

Json optional_json(const fs::path &path) {
  if (!fs::exists(path)) return Json::object();
  try {
    const auto result = read_json(path);
    require(result.is_object(), "saved state must be an object");
    return result;
  }
  catch (const std::exception &) {
    throw std::runtime_error("cannot read " + path.string());
  }
}
std::string text(const Json &object, const std::string &key, const std::string &fallback = "unknown") {
  if (!object.is_object() || !object.contains(key) || object.at(key).is_null()) return fallback;
  return object.at(key).is_string() ? object.at(key).get<std::string>() : object.at(key).dump();
}
const Json &object(const Json &value, const std::string &key) {
  static const Json empty = Json::object();
  if (value.is_object() && value.contains(key) && value.at(key).is_object()) return value.at(key);
  return empty;
}
auto entries(const Json &value, const std::string &key) {
  return object(value, key).items();
}
std::string label(std::string value) {
  static const std::map<std::string, std::string> labels{
    {"trained_critic", "model detection"}, {"experimental_critic", "experimental model detection"},
    {"operator_mark", "operator report"}, {"ready_shadow", "ready in shadow"},
    {"pending_review", "awaiting review"}, {"approved_recovery_match", "approved recovery matched"},
    {"awaiting_profile_setup", "awaiting profile setup"}, {"ros_system", "ROS system time"},
    {"ros_sim", "ROS simulation time"}};
  if (labels.contains(value)) return labels.at(value);
  std::replace(value.begin(), value.end(), '_', ' ');
  return value;
}
Ns nanoseconds(const Json &value) {
  try {
    if (value.is_number_integer()) return value.get<Ns>();
    if (value.is_string()) {
      std::size_t used = 0;
      const auto s = value.get<std::string>();
      const auto n = std::stoll(s, &used);
      if (used == s.size()) return n;
    }
  } catch (const std::exception &) {}
  return 0;
}
Ns stamp(const Json &w) {
  const auto trigger = object(w, "trigger_timing");
  if (trigger.contains("edge_trigger_wall_ns")) return nanoseconds(trigger.at("edge_trigger_wall_ns"));
  const auto context = object(w, "capture_context");
  if (context.contains("captured_edge_wall_ns")) return nanoseconds(context.at("captured_edge_wall_ns"));
  // mark_ns is ROS time and may use a simulation clock.
  return 0;
}
std::string timestamp(Ns value) {
  if (value <= 0) return "time unavailable";
  const auto seconds = static_cast<std::time_t>(value / 1000000000LL);
  std::tm tm{}; gmtime_r(&seconds, &tm);
  std::ostringstream result; result << std::put_time(&tm, "%Y-%m-%d %H:%M:%S UTC");
  return result.str();
}
Json snapshot(const fs::path &path) {
  sqlite3 *database = nullptr;
  if (sqlite3_open_v2(path.c_str(), &database, SQLITE_OPEN_READONLY, nullptr) != SQLITE_OK) {
    if (database) sqlite3_close(database);
    throw std::runtime_error("profile store is unavailable: " + path.string());
  }
  struct Close { sqlite3 *value; ~Close() { sqlite3_close(value); } } close{database};
  sqlite3_busy_timeout(database, 2000);
  sqlite3_stmt *statement = nullptr;
  require(sqlite3_prepare_v2(database, "SELECT body FROM profile WHERE id=1", -1, &statement, nullptr) == SQLITE_OK,
          "profile snapshot cannot be read");
  struct Finalize { sqlite3_stmt *value; ~Finalize() { sqlite3_finalize(value); } } finalize{statement};
  require(sqlite3_step(statement) == SQLITE_ROW, "profile snapshot is missing");
  const auto *bytes = sqlite3_column_text(statement, 0);
  require(bytes != nullptr, "profile snapshot is empty");
  const auto result = Json::parse(reinterpret_cast<const char *>(bytes));
  require(result.is_object() && result.contains("schema_version") &&
          result.at("schema_version").is_number_integer() && result.at("schema_version") == 1 &&
          result.contains("profile_id") && result.at("profile_id").is_string() &&
          !result.at("profile_id").get<std::string>().empty() &&
          result.contains("revision") && result.at("revision").is_number_integer() &&
          result.at("revision").get<Ns>() >= 0 && result.contains("binding") && result.at("binding").is_object(),
          "profile snapshot has an invalid schema or identity");
  for (const auto *key : {"propositions", "proposition_modes", "candidates", "incident_requests", "failures", "bundles", "jobs", "deployments"})
    require(!result.contains(key) || result.at(key).is_object(), std::string("profile snapshot has an invalid ") + key + " collection");
  return result;
}
struct Context {
  Json status, config;
  Json profile = Json::object();
  fs::path store;
  bool explicit_store = false;
  explicit Context(const std::string &requested) {
    explicit_store = !requested.empty();
    if (explicit_store) {
      store = fs::absolute(requested);
      profile = snapshot(store / "workflow.sqlite3");
      return;
    }
    (void)optional_json(state_root() / "service/status.json");
    status = service_command(Options(1, status_args()));
    config = optional_json(state_root() / "service/config.json");
    if (config.empty()) config = object(status, "config");
    explicit_store = !requested.empty();
    if (explicit_store) store = fs::absolute(requested);
    else if (text(status, "store", "") != "") store = text(status, "store");
    else if (text(config, "robot_id", "") != "") {
      const auto robot = text(config, "robot_id");
      require(fs::path(robot).filename() == fs::path(robot) && robot != "." && robot != "..", "invalid robot assignment");
      store = state_root() / "service/profiles" / robot;
    }
    if (!store.empty()) {
      profile = snapshot(store / "workflow.sqlite3");
      if (!explicit_store) {
        const auto assigned = text(config, "profile_id", "");
        require(assigned.empty() || assigned == text(profile, "profile_id"),
                "assigned profile differs from the saved store; run rearguard status");
      }
    }
  }
  static char **status_args() {
    static char name[] = "status"; static char *args[]{name}; return args;
  }
  bool monitoring() const {
    if (explicit_store || !status.value("running", false) || text(status, "state") != "running") return false;
    const auto updated = nanoseconds(status.value("updated_wall_ns", Json()));
    return updated > 0 && updated <= wall_ns() && wall_ns() - updated < 15000000000LL;
  }
};

bool automatic(const std::string &source) {
  return source == "trained_critic" || source == "experimental_critic";
}
Json incidents(const Context &context, bool include_journal) {
  // Windows are immutable incident identities, shared by reports and candidates.
  std::map<std::string, Json> rows;
  const auto profile_id = text(context.profile, "profile_id", "");
  auto add = [&](const Json &value, const Json &window, const std::string &id, bool candidate) {
    const auto key = text(window, "id", id);
    if (key.empty()) return;
    const auto detection = object(value, "detection").empty() ? object(window, "detection") : object(value, "detection");
    const auto source = text(detection, "source", text(window, "trigger", "operator_mark") == "operator_mark" ? "operator_mark" : "unknown");
    const auto mode = automatic(source) ? text(value, "execution_mode", text(detection, "execution_mode")) : "—";
    Json row = {{"id", id}, {"window_id", key}, {"wall_ns", stamp(window)},
      {"source", source}, {"mode", mode}, {"status", text(value, "status", text(window, "status"))},
      {"description", text(detection, "evidence_class", text(window, "label", "Reported incident"))},
      {"window", window}, {"candidate", candidate ? value : Json(nullptr)}};
    const auto failure = object(object(context.profile, "failures"), text(value, "failure_id", ""));
    const auto proposition = object(object(context.profile, "propositions"), text(detection, "proposition_id", ""));
    row["description"] = text(failure, "description", text(proposition, "description", text(row, "description")));
    if (rows.contains(key)) {
      const auto &old = rows.at(key);
      if (row.at("wall_ns") == 0 && old.at("wall_ns") != 0) row["wall_ns"] = old.at("wall_ns");
      if (!candidate && !old.at("candidate").is_null()) return;
    }
    rows[key] = std::move(row);
  };
  // History may recover older marked windows from the append-only audit log.
  // A profile summary must never scan this unbounded file.
  if (include_journal) {
    std::ifstream journal(state_root() / "events.jsonl");
    std::string line;
    while (std::getline(journal, line)) {
      if (line.find("\"candidate_marked\"") == std::string::npos) continue;
      auto event = Json::parse(line, nullptr, false);
      if (event.is_discarded() || text(event, "component", "") != "observer" ||
          text(event, "action", "") != "candidate_marked") continue;
      const auto &window = object(object(event, "detail"), "window");
      if (text(object(window, "capture_context"), "profile_id", "") != profile_id) continue;
      add(window, window, text(window, "id", ""), false);
    }
  }
  // Pending windows are already persisted in the observer's local state. Read
  // that snapshot instead of replaying every historical device event.
  const auto session = text(context.status, "session", "");
  if (!session.empty()) {
    const auto state = optional_json(fs::path(session) / "state.json");
    if (state.contains("windows")) {
      require(state.at("windows").is_array(), "recording session windows are invalid");
      for (const auto &window : state.at("windows")) {
        if (text(window, "trigger", "") != "critic_candidate" ||
            text(object(window, "capture_context"), "profile_id", "") != profile_id) continue;
        add(window, window, text(window, "id", ""), false);
      }
    }
  }
  for (const auto &[id, report] : entries(context.profile, "incident_requests"))
    add(report, object(report, "window"), id, false);
  for (const auto &[id, candidate] : entries(context.profile, "candidates"))
    add(candidate, object(candidate, "window"), id, true);
  Json result = Json::array();
  for (auto &[key, row] : rows) { (void)key; result.push_back(std::move(row)); }
  std::sort(result.begin(), result.end(), [](const Json &a, const Json &b) {
    if (a.at("wall_ns") != b.at("wall_ns")) return a.at("wall_ns").get<Ns>() > b.at("wall_ns").get<Ns>();
    return a.at("id").get<std::string>() < b.at("id").get<std::string>();
  });
  return result;
}
Json counts(const Json &rows, Ns now) {
  Ns total = 0, shadow = 0, online = 0, reported = 0, unknown_time = 0, tests = 0, unknown_mode = 0;
  for (const auto &row : rows) {
    if (row.at("source") == "test_injection") { ++tests; continue; }
    const auto t = row.at("wall_ns").get<Ns>();
    if (t <= 0 || t > now) { ++unknown_time; continue; }
    if (t < now - 3600000000000LL) continue;
    ++total;
    if (automatic(text(row, "source"))) {
      if (row.at("mode") == "shadow") ++shadow;
      else if (row.at("mode") == "online") ++online;
      else ++unknown_mode;
    } else ++reported;
  }
  return {{"incidents", total}, {"shadow_detected", shadow}, {"online_detected", online},
          {"reported_or_other", reported}, {"unknown_detection_mode", unknown_mode},
          {"excluded_unknown_time", unknown_time}, {"excluded_test_injections", tests}};
}
void print_counts(const Json &value) {
  ui::section("Incidents in the last hour");
  ui::line(text(value, "incidents") + " total  ·  " + text(value, "shadow_detected") + " shadow detected  ·  " +
           text(value, "online_detected") + " online detected");
  ui::line(text(value, "reported_or_other") + " reported or other  ·  " + text(value, "unknown_detection_mode") + " detection mode unknown");
  if (value.at("excluded_unknown_time") != 0)
    ui::line(text(value, "excluded_unknown_time") + " incident(s) excluded: wall time unavailable or in the future");
  if (value.at("excluded_test_injections") != 0)
    ui::line(text(value, "excluded_test_injections") + " test injection(s) excluded");
}
std::string mode(const Json &profile, const std::string &id) {
  if (!profile.contains("proposition_modes")) return "online";
  return text(object(profile, "proposition_modes"), id, "shadow");
}
Json profile_view(const Context &context, const Json &rows) {
  const auto &s = context.profile;
  Json propositions = Json::array();
  for (const auto &[id, proposition] : entries(s, "propositions")) {
    const auto link = object(proposition, "recovery");
    const auto bundle = object(object(s, "bundles"), text(link, "bundle_id", ""));
    const auto failure = object(object(s, "failures"), text(bundle, "failure_id", ""));
    Json recovery = nullptr;
    if (!link.empty()) recovery = {{"bundle_id", text(link, "bundle_id")},
      {"action", text(failure, "guidance", "Action description unavailable")},
      {"status", text(bundle, "status", "unavailable")}};
    const auto runtime = context.monitoring() ? object(context.status, "recovery_runtime") : Json::object();
    const auto route = runtime.value("profile_revision", Json(nullptr)) == s.value("revision", Json(nullptr))
      ? object(object(runtime, "routes"), id) : Json::object();
    propositions.push_back({{"runtime_status", text(route, "status", "not confirmed")}, {"id", id}, {"description", text(proposition, "description", id)},
      {"configured_mode", mode(s, id)}, {"detector_status", text(proposition, "detector_status")}, {"recovery", recovery},
      {"recovery_action",proposition.value("recovery_action",Json(nullptr))},
      {"recovery_preparation",object(object(s,"recovery_preparation"),id)}});
  }
  const auto embodiment = object(object(s, "critic_context"), "embodiment");
  return {{"profile_id", s.value("profile_id", Json(nullptr))}, {"revision", s.value("revision", Json(nullptr))},
    {"configuration_revision",object(s,"profile_configuration").value("configuration_revision",Json(nullptr))},
    {"selection", context.explicit_store ? "explicit_store" : "service_assignment"},
    {"monitoring", context.monitoring()},
    {"embodiment", text(embodiment, "class_id", text(context.config, "embodiment", text(object(s, "binding"), "robot")))},
    {"critic_status", text(s, "critic_runtime_status", "unavailable")},
    {"propositions", propositions}, {"last_hour", counts(rows, wall_ns())}};
}
void print_profile(const Context &context, const Json &view) {
  ui::heading("Profile");
  if (context.profile.empty()) {
    ui::line("No profile is assigned to this device.");
    ui::line("Run rearguard connect, then assign a robot in the web app."); return;
  }
  ui::field(view.at("monitoring") == true ? "Active profile" : "Selected profile", text(view, "profile_id"));
  ui::field("Revision", text(view, "revision"));
  ui::field("Embodiment", text(view, "embodiment"));
  ui::field("Monitoring", view.at("monitoring") == true ? "running" : "not confirmed running");
  ui::field("Critic", label(text(view, "critic_status")));
  ui::section("Failure propositions and recoveries");
  if (view.at("propositions").empty()) ui::line("No failure propositions configured.");
  for (const auto &p : view.at("propositions")) {
    ui::line(text(p, "description") + "  ·  " + text(p, "configured_mode"));
    ui::line(text(p, "id") + "  ·  detector " + label(text(p, "detector_status")), 4);
    const auto &recovery = p.at("recovery");
    ui::line(recovery.is_null() ? "Recovery: none linked" :
      "Recovery: " + text(recovery, "action") + "  ·  " + text(recovery, "status"), 4);
    if (!recovery.is_null()) ui::line("Runtime: " + text(p, "runtime_status"), 4);
  }
  ui::line("Modes are configured settings; recovery readiness is shown by rearguard status.");
  print_counts(view.at("last_hour"));
}
void print_history(const Json &rows, Ns limit, Ns hours) {
  ui::heading("Incident history");
  ui::line(hours == 0 ? "All locally recorded incidents · newest first" :
           "Last " + std::to_string(hours) + " hour(s) · newest first");
  if (rows.empty()) { ui::line("No incidents in this view."); return; }
  Ns printed = 0;
  for (const auto &row : rows) {
    if (printed++ >= limit) break;
    ui::section(timestamp(row.at("wall_ns").get<Ns>()) + "  ·  " + text(row, "mode"));
    ui::line(text(row, "description"));
    ui::line(label(text(row, "status")) + "  ·  " + label(text(row, "source")));
    ui::line(text(row, "id"));
  }
  if (rows.size() > static_cast<std::size_t>(limit)) ui::line("Showing " + std::to_string(limit) + " of " + std::to_string(rows.size()) + "; use --limit to show more.");
  ui::line("Inspect an incident: rearguard investigate <id>");
}
Json investigation(const Context &context, const Json &rows, const std::string &id) {
  for (const auto &row : rows) {
    const auto c = object(row, "candidate");
    if (text(row, "id") != id && text(row, "window_id") != id && text(c, "failure_id", "") != id) continue;
    Json result = row;
    const auto failure_id = text(c, "failure_id", "");
    result["failure"] = object(object(context.profile, "failures"), failure_id);
    result["jobs"] = Json::object(); result["bundles"] = Json::object();
    if (!failure_id.empty()) {
      for (const auto &[job_id, job] : entries(context.profile, "jobs"))
        if (text(job, "failure_id", "") == failure_id) result["jobs"][job_id] = job;
      for (const auto &[bundle_id, bundle] : entries(context.profile, "bundles"))
        if (text(bundle, "failure_id", "") == failure_id) result["bundles"][bundle_id] = bundle;
    }
    return result;
  }
  throw std::runtime_error("incident '" + id + "' was not found in this profile; run rearguard history");
}
void print_investigation(const Json &value) {
  ui::heading("Investigate incident");
  ui::field("Incident", text(value, "id"));
  ui::field("Captured", timestamp(value.at("wall_ns").get<Ns>()));
  ui::field("Incident description", text(value, "description"));
  ui::field("Status", label(text(value, "status")));
  ui::field("Source", label(text(value, "source")));
  ui::field("Detection mode", text(value, "mode"));
  const auto candidate = object(value, "candidate");
  const auto window = object(value, "window");
  const auto detection = object(candidate, "detection").empty() ? object(window, "detection") : object(candidate, "detection");
  ui::field("Evidence class", text(detection, "evidence_class", "unavailable"));
  ui::field("Confidence", text(detection, "confidence", "unavailable"));
  ui::section("Evidence");
  ui::field("Window", text(window, "id"));
  ui::field("Clock", label(text(window, "clock")));
  ui::field("ROS bounds (ns)", text(window, "start_ns") + " → " + text(window, "end_ns"));
  const auto artifact = object(candidate, "evidence");
  ui::field("Recording", text(artifact, "sha256", "not attached"));
  for (const auto &[topic, coverage] : entries(window, "coverage"))
    ui::line(topic + "  ·  " + text(coverage, "valid_count") + " valid samples");
  const auto failure = object(value, "failure");
  ui::section("Review and recovery");
  if (failure.empty()) ui::line("No locally accepted failure linked.");
  else {
    ui::field("Description", text(failure, "description"));
    ui::field("Recovery guidance", text(failure, "guidance"));
    ui::field("Accepted by", text(failure, "accepted_by"));
  }
  for (const auto &[id, job] : entries(value, "jobs")) ui::line(id + "  ·  " + text(job, "status"));
  for (const auto &[id, bundle] : entries(value, "bundles")) ui::line(id + "  ·  " + text(bundle, "status"));
  if (!object(candidate, "approved_recovery_match").empty()) ui::line("An approved recovery matched this detection; execution is not confirmed by this record.");
}
} // namespace

int lifecycle_main(const std::string &command, int argc, char **argv) {
  bool json = false;
  try {
    std::vector<char *> args;
    args.push_back(const_cast<char *>(command.c_str()));
    for (int i = 0; i < argc; ++i) {
      if (std::string(argv[i]) == "--json") { require(!json, "--json given more than once"); json = true; }
      else args.push_back(argv[i]);
    }
    if (command == "status") (void)optional_json(state_root() / "service/status.json");
    auto result = service_command(Options(static_cast<int>(args.size()), args.data()));
    const bool show_status = command == "status" || command == "restart";
    if (show_status) {
      const auto saved_config = optional_json(state_root() / "service/config.json");
      if (!saved_config.empty()) result["config"] = saved_config;
    }
    if (json) { std::cout << result.dump(2) << '\n'; return 0; }
    ui::heading(show_status ? "Status" : "Service");
    if (command == "restart") {
      ui::success("Service restarted.");
      ui::field("Process", text(result, "pid"));
    }
    if (!show_status) {
      const auto state = text(result, "status");
      ui::success(state == "not_running" ? "Service is already stopped." :
               state == "stopped" ? "Service stopped." :
               state == "already_running" ? "Service is already running." : "Service started.");
      if (result.contains("pid")) ui::field("Process", text(result, "pid"));
      if (command == "start") ui::line("Run rearguard status to check monitoring readiness.");
      return 0;
    }
    const bool running = result.value("running", false);
    ui::field("Service", running ? "running" : "stopped");
    ui::field(running ? "Observer state" : "Last saved state", label(text(result, "state")));
    ui::field("Updated", timestamp(nanoseconds(result.value("updated_wall_ns", Json()))));
    const auto config = object(result, "config");
    ui::field("Robot", text(config, "robot_id", "not assigned"));
    ui::field("Profile", text(config, "profile_id", "not assigned"));
    ui::field("ROS domain", text(result, "domain_id", text(config, "domain_id", "not selected")));
    ui::field("Critic", label(text(result, "critic_runtime_status", "unavailable")));
    ui::field("Recovery installation", text(object(result, "recovery_installation"), "status", "unavailable"));
    ui::field("Recovery runtime (last reported)", text(object(result, "recovery_runtime"), "status", "unavailable"));
    if (result.contains("error")) ui::field("Error", text(result, "error"));
    if (result.contains("message")) ui::line(text(result, "message"));
    ui::field("State", text(result, "state_dir"));
    if (!running) ui::line("Run rearguard start to resume the service.");
    else if (text(result, "state") == "waiting_for_pairing") ui::line("Run rearguard connect to pair this device.");
    return 0;
  } catch (const std::exception &error) {
    if (json) std::cout << Json{{"ok", false}, {"error", error.what()}}.dump() << '\n';
    else ui::error(command, error.what());
    return 1;
  }
}

int operator_main(const std::string &command, int argc, char **argv) {
  bool json = false;
  try {
    std::string store, id; Ns hours = 24, limit = 50;
    bool seen_store = false, seen_hours = false, seen_limit = false;
    for (int i = 0; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--json") { require(!json, "--json given more than once"); json = true; }
      else if (arg == "--store" || (command == "history" && (arg == "--hours" || arg == "--limit"))) {
        require(i + 1 < argc && !std::string(argv[i + 1]).starts_with("--"), arg + " requires a value");
        const std::string value = argv[++i];
        if (arg == "--store") { require(!seen_store, "--store given more than once"); seen_store = true; store = value; }
        else {
          auto &seen = arg == "--hours" ? seen_hours : seen_limit;
          require(!seen, arg + " given more than once"); seen = true;
          std::size_t used = 0; const auto number = std::stoll(value, &used);
          require(used == value.size() && number >= 0 && number <= (arg == "--hours" ? 87600 : 10000) &&
                  (arg != "--limit" || number > 0), "invalid value for " + arg);
          if (arg == "--hours") hours = number; else limit = number;
        }
      } else if (command == "investigate" && !arg.starts_with('-') && id.empty()) id = arg;
      else throw std::runtime_error("unexpected argument '" + arg + "'; use rearguard " + command + " --help");
    }
    require(command != "investigate" || !id.empty(), "an incident ID is required; run rearguard history");
    const Context context(store);
    const auto rows = context.profile.empty() ? Json::array() : incidents(context, command != "profile");
    if (command == "profile") {
      const auto view = profile_view(context, rows);
      if (json) std::cout << view.dump(2) << '\n'; else print_profile(context, view);
    } else if (command == "history") {
      Json selected = Json::array(); const auto now = wall_ns();
      for (const auto &row : rows) {
        const auto t = row.at("wall_ns").get<Ns>();
        if (hours == 0 || t == 0 || (t <= now && t >= now - hours * 3600000000000LL)) selected.push_back(row);
      }
      if (json) {
        auto page = Json::array();
        for (std::size_t i = 0; i < std::min(selected.size(), static_cast<std::size_t>(limit)); ++i) page.push_back(selected[i]);
        std::cout << Json{{"profile_id", context.profile.value("profile_id", Json(nullptr))},
          {"hours", hours}, {"total", selected.size()}, {"incidents", page}}.dump(2) << '\n';
      } else if (context.profile.empty()) { ui::heading("Incident history"); ui::line("No profile is assigned to this device."); }
      else print_history(selected, limit, hours);
    } else {
      const auto result = investigation(context, rows, id);
      if (json) std::cout << result.dump(2) << '\n'; else print_investigation(result);
    }
    return 0;
  } catch (const std::exception &error) {
    if (json) std::cout << Json{{"ok", false}, {"error", error.what()}}.dump() << '\n';
    else ui::error(command, error.what());
    return 1;
  }
}
} // namespace harness::cli
