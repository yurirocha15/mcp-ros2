#pragma once

// Installed packages, as the ament index lists them: their interface types.

#include <map>
#include <string>
#include <vector>

namespace mcp_ros2 {

/// The interface types of each package, as `msg/Name`, `srv/Name` and `action/Name`, sorted.
std::map<std::string, std::vector<std::string>> installed_interfaces();

}  // namespace mcp_ros2
