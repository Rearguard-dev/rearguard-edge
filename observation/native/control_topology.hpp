#pragma once
#include "common.hpp"
#include <rclcpp/rclcpp.hpp>

namespace harness::observation {
// Passive, continuously refreshed graph and controller-state inventory.
// Discovery never grants authority or rewrites an approved execution binding.
class ControlTopologyMonitor {
  struct Impl;
  std::unique_ptr<Impl> impl_;
public:
  ControlTopologyMonitor(const rclcpp::Context::SharedPtr &, const fs::path &, Ns);
  ~ControlTopologyMonitor();
};
}
