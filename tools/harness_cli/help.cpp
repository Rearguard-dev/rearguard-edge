#include "help.hpp"
#include "terminal.hpp"
#include <map>
#include <sstream>
#include <string>

namespace harness::cli {
namespace ui = harness::terminal;
namespace {
void command_line(const std::string &name, const std::string &description) {
  if (ui::width() < 68) {
    ui::line(name); ui::line(description, 4);
  } else ui::line(name + std::string(20 - name.size(), ' ') + description);
}
}
void print_help() {
  ui::heading("Edge CLI");
  ui::line("Usage: rearguard <command> [options]");
  ui::section("Device");
  command_line("connect", "Pair this device and discover ROS");
  command_line("start", "Start the background service");
  command_line("status", "Show service and monitoring state");
  command_line("stop", "Stop the background service");
  command_line("restart", "Restart the background service and show its status");
  command_line("events [--follow]", "Read device events");
  ui::section("Profile and incidents");
  command_line("profile", "Show the selected profile and failure propositions");
  command_line("history", "Browse the incident timeline");
  command_line("investigate <id>", "Inspect an incident and its recorded evidence");
  ui::section("Additional tools");
  command_line("scan", "ROS discovery and recording");
  command_line("workflow", "Profile workflow tools");
  ui::section("Maintenance");
  command_line("update [--check]", "Update the installed edge client");
  command_line("purge [--dry-run]", "Remove local recordings and state");
  command_line("uninstall", "Remove this installation");
  command_line("help", "Show commands");
  command_line("--version", "Show the installed version");
  std::cout << '\n';
  ui::line("rearguard <command> --help for options and examples.");
  ui::line("--json for machine-readable results where supported.");
}
bool print_command_help(const std::string &command) {
  const std::map<std::string, std::string> help{
    {"connect", "rearguard connect [--name DEVICE] [--scan-settle-ms 5000] [--scan-parallelism 16] [--json]\nPair this device in the web app, discover ROS, then start the service.\nExample: rearguard connect --name warehouse-arm"},
    {"start", "rearguard start [--config FILE] [--robot-id UUID] [--domain-id N] [--storage mcap|sqlite3] [--credentials FILE] [--backend-url URL] [--json]\nStart the background supervisor. Check monitoring readiness with rearguard status.\nExample: rearguard start"},
    {"stop", "rearguard stop [--json]\nStop the background supervisor and its managed processes.\nExample: rearguard stop"},
    {"restart", "rearguard restart [--json]\nStop and start the background service using its saved configuration, then show its current status.\nExample: rearguard restart"},
    {"status", "rearguard status [--json]\nShow service state, robot assignment, critic and recovery readiness.\nExample: rearguard status"},
    {"profile", "rearguard profile [--store DIR] [--json]\nShow the device's selected profile, embodiment, failure propositions, configured online/shadow modes, linked recoveries and incident counts for the last hour.\n--store inspects another local profile without selecting or activating it.\nExample: rearguard profile"},
    {"history", "rearguard history [--hours N] [--limit N] [--store DIR] [--json]\nList incidents newest first. Defaults: last 24 hours, at most 50 entries.\n--hours 0 includes all locally recorded incidents. Unknown wall times are shown separately and excluded from hourly counts. Test injections remain labeled.\nExample: rearguard history --hours 1"},
    {"investigate", "rearguard investigate INCIDENT_ID [--store DIR] [--json]\nInspect a local incident's capture, detection mode, evidence coverage, review and recovery guidance. Accepts an incident, candidate, window or linked failure ID from history.\nThis command reads local evidence; use the web app for incident review and approvals.\nExample: rearguard investigate c-0123456789abcdef"},
    {"events", "rearguard events [--after N] [--follow] [--json]\nRead the device event journal. --after skips the first N records; --follow streams new events until Ctrl-C.\nExample: rearguard events --follow"},
    {"update", "rearguard update [--version VERSION] [--check]\nUse the bundled release installer to check or update this installation.\nExample: rearguard update --check"},
    {"purge", "rearguard purge [--dry-run] [--yes] [--json]\nStop the service and permanently remove local recordings, profiles and state. Pairing credentials are preserved.\nExample: rearguard purge --dry-run"},
    {"uninstall", "rearguard uninstall [--prefix DIR] [--dry-run] [--yes] [--json]\nRemove the installation and its PATH entries.\nExample: rearguard uninstall --dry-run"},
    {"service", "Internal supervisor interface. Use rearguard start, rearguard status or rearguard stop."}};
  const auto found = help.find(command);
  if (found == help.end()) return false;
  ui::heading(command);
  std::istringstream lines(found->second);
  std::string line;
  while (std::getline(lines, line)) ui::line(line);
  return true;
}
} // namespace harness::cli
