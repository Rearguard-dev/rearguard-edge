#include "control_topology.hpp"
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <atomic>
#include <algorithm>
#include <set>
#include <thread>

namespace harness::observation {
struct ControlTopologyMonitor::Impl {
  using List = controller_manager_msgs::srv::ListControllers;
  struct Manager {
    rclcpp::Client<List>::SharedPtr client;
    Ns requested = -1, received = -1;
    std::int64_t request_id = -1;
    Json controllers = Json::array();
  };
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::map<std::string,Manager> managers;
  std::atomic<bool> stopping{false};
  fs::path output;
  Ns domain;
  std::thread worker;

  static rclcpp::ExecutorOptions options(const rclcpp::Context::SharedPtr &context) {
    rclcpp::ExecutorOptions result; result.context = context; return result;
  }
  Impl(const rclcpp::Context::SharedPtr &context, const fs::path &path, Ns id)
      : node(std::make_shared<rclcpp::Node>("rearguard_control_topology_"+unique_id().substr(0,8),
             rclcpp::NodeOptions().context(context))), executor(options(context)), output(path), domain(id) {
    executor.add_node(node);
    worker = std::thread([this] {
      Ns next = 0;
      while (!stopping && rclcpp::ok(node->get_node_base_interface()->get_context())) {
        try {
          executor.spin_once(std::chrono::milliseconds(50));
          if (monotonic_ns() >= next) { refresh(); next = monotonic_ns()+2000000000LL; }
        } catch (const std::exception &error) {
          try { atomic_json(output,{{"schema_version",1},{"observed_wall_ns",wall_ns()},
              {"domain_id",domain},{"status","unavailable"},{"error",error.what()}}); } catch (...) {}
          next = monotonic_ns()+2000000000LL;
        }
      }
    });
  }
  ~Impl() { stopping = true; if (worker.joinable()) worker.join(); }
  void refresh() {
    const auto now = monotonic_ns();
    Json services = Json::array(), actions = Json::array(), states = Json::array();
    std::set<std::string> present;
    std::set<std::string> servers;
    // The global graph includes client endpoints too. Our own query client
    // must not keep a vanished controller-manager service looking alive.
    for (const auto &[name,space] : node->get_node_graph_interface()->get_node_names_and_namespaces()) {
      if (name == node->get_name() && space == node->get_namespace()) continue;
      try {
        for (const auto &[service,types] : node->get_service_names_and_types_by_node(name,space)) {
          (void)types; servers.insert(service);
        }
      } catch (...) {} // A node may disappear during this graph snapshot.
    }
    for (const auto &[name,types] : node->get_service_names_and_types()) {
      if (!servers.contains(name)) continue;
      services.push_back({{"name",name},{"types",types}});
      constexpr std::string_view suffix = "/_action/send_goal";
      if (name.ends_with(suffix)) {
        Json action_types = Json::array();
        for (const auto &type : types) {
          constexpr std::string_view type_suffix = "_SendGoal";
          if (type.ends_with(type_suffix)) action_types.push_back(type.substr(0,type.size()-type_suffix.size()));
        }
        actions.push_back({{"name",name.substr(0,name.size()-suffix.size())},{"types",action_types}});
      }
      if (!name.ends_with("/list_controllers") ||
          std::find(types.begin(),types.end(),"controller_manager_msgs/srv/ListControllers")==types.end()) continue;
      // Bound the number of queried endpoints, even on an untrusted graph.
      if (present.size() >= 32) continue;
      present.insert(name);
      auto &manager = managers[name];
      if (!manager.client) manager.client = node->create_client<List>(name);
      if (manager.request_id >= 0 && now-manager.requested > 2000000000LL) {
        manager.client->remove_pending_request(manager.request_id); manager.request_id = -1;
      }
      if (manager.request_id < 0 && manager.client->service_is_ready()) {
        manager.requested = now;
        const auto result = manager.client->async_send_request(std::make_shared<List::Request>(),
          [this,name](rclcpp::Client<List>::SharedFuture response) {
            const auto found = managers.find(name); if (found == managers.end()) return;
            auto &entry = found->second; entry.request_id = -1;
            entry.controllers = Json::array();
            for (const auto &controller : response.get()->controller)
              entry.controllers.push_back({{"name",controller.name},{"state",controller.state},
                  {"claimed_interfaces",controller.claimed_interfaces}});
            entry.received = monotonic_ns();
          });
        manager.request_id = result.request_id;
      }
      const bool fresh = manager.received >= 0 && now-manager.received <= 4000000000LL;
      states.push_back({{"service",name},{"status",fresh?"fresh":"awaiting_response"},
                        {"controllers",fresh?manager.controllers:Json::array()}});
    }
    for (auto it=managers.begin();it!=managers.end();) {
      if (!present.contains(it->first)) {
        if (it->second.request_id>=0) it->second.client->remove_pending_request(it->second.request_id);
        it=managers.erase(it);
      } else ++it;
    }
    Json topology={{"schema_version",1},{"domain_id",domain},{"services",services},
                   {"actions",actions},{"controller_managers",states}};
    const auto hash=digest(topology);
    topology.update({{"observed_wall_ns",wall_ns()},{"topology_hash",hash},
      {"status","monitoring"},{"enforcement_authorized",false}});
    atomic_json(output,topology);
  }
};
ControlTopologyMonitor::ControlTopologyMonitor(const rclcpp::Context::SharedPtr &context,const fs::path &path,Ns domain)
    : impl_(std::make_unique<Impl>(context,path,domain)) {}
ControlTopologyMonitor::~ControlTopologyMonitor() = default;
}
