#pragma once
#include <cstdlib>

namespace harness::observation {
inline void bootstrap_ros_environment() {
#ifdef HARNESS_ROS_PREFIX
  // The distro's ament resource index is required by plugin/type-support
  // lookup even when the ELF loader can already resolve the shared libraries.
  const auto *prefix = std::getenv("AMENT_PREFIX_PATH");
  if (!prefix || !*prefix) ::setenv("AMENT_PREFIX_PATH", HARNESS_ROS_PREFIX, 1);
  const auto *distro = std::getenv("ROS_DISTRO");
  if (!distro || !*distro) ::setenv("ROS_DISTRO", "jazzy", 1);
#endif
}
}
