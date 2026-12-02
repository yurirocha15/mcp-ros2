#include "packages.hpp"

#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>

#include <filesystem>
#include <set>
#include <sstream>

namespace mcp_ros2 {

namespace fs = std::filesystem;

std::map<std::string, std::vector<std::string>> installed_interfaces() {
    std::map<std::string, std::vector<std::string>> out;
    for (const auto& [package, prefix] : ament_index_cpp::get_resources_by_name("rosidl_interfaces")) {
        const auto resource = ament_index_cpp::get_resource("rosidl_interfaces", package);
        if (!resource.resourcePath) {
            continue;
        }
        // One file per line, such as msg/String.idl and msg/String.msg.
        std::set<std::string> names;
        std::istringstream lines(resource.contents);
        for (std::string line; std::getline(lines, line);) {
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) {
                line.pop_back();
            }
            const fs::path path(line);
            const std::string kind = path.parent_path().generic_string();
            if (kind == "msg" || kind == "srv" || kind == "action") {
                names.insert(kind + "/" + path.stem().string());
            }
        }
        if (!names.empty()) {
            out[package] = {names.begin(), names.end()};
        }
    }
    return out;
}

}  // namespace mcp_ros2
