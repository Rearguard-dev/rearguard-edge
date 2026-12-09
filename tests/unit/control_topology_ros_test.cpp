#include "control_topology.hpp"
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <iostream>
#include <thread>
using namespace harness::observation;
int main() {
  auto context=std::make_shared<rclcpp::Context>();context->init(0,nullptr);
  const auto output=fs::temp_directory_path()/("topology-"+unique_id()+".json");
  {
    ControlTopologyMonitor monitor(context,output,0);
    auto node=std::make_shared<rclcpp::Node>("topology_mock",rclcpp::NodeOptions().context(context));
    using List=controller_manager_msgs::srv::ListControllers;
    std::string state="active";
    auto service=node->create_service<List>("/rearguard_topology_test/list_controllers",
      [&](List::Request::SharedPtr,List::Response::SharedPtr response) {
        controller_manager_msgs::msg::ControllerState controller;
        controller.name="rearguard_test_arm";controller.state=state;
        controller.claimed_interfaces={"j1/position"};response->controller.push_back(controller);
      });
    rclcpp::ExecutorOptions options;options.context=context;
    rclcpp::executors::SingleThreadedExecutor executor(options);executor.add_node(node);
    auto wait=[&](const std::string &wanted) {
      const auto deadline=monotonic_ns()+15000000000LL;
      while (monotonic_ns()<deadline) {
        executor.spin_some();
        try {
          const auto topology=read_json(output);
          bool found=false;
          for (const auto &manager:topology.at("controller_managers")) {
            if (manager.at("service")!="/rearguard_topology_test/list_controllers") continue;
            found=true;
            // DDS implementations may retain a vanished server's graph name
            // until discovery converges. Its expired replies must never
            // continue advertising controller state or claims as fresh.
            if (wanted.empty() && manager.at("status")!="fresh" && manager.at("controllers").empty()) return;
            if (!wanted.empty() && manager.at("status")=="fresh" &&
                manager.at("controllers").at(0).at("state")==wanted) return;
          }
          if (wanted.empty() && !found) return;
        } catch (...) {}
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      throw std::runtime_error("continuous topology refresh timed out: "+wanted);
    };
    wait("active");state="inactive";wait("inactive");
    executor.remove_node(node);service.reset();node.reset();wait("");
  }
  context->shutdown("test complete");fs::remove(output);
  std::cout<<"controller arrival, state change and freshness expiry after server loss detected\n";
}
