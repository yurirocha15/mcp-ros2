#include "packages.hpp"

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <set>
#include <sstream>
#include <system_error>

namespace mcp_ros2 {

namespace fs = std::filesystem;

namespace {

/// Whether @p name is a launch file name, as `ros2 launch` recognizes them.
bool is_launch_file_name(const std::string& name) {
    for (const char* suffix : {".launch.py", ".launch.xml", ".launch.yaml", ".launch.yml", "_launch.py",
                               "_launch.xml", "_launch.yaml", "_launch.yml"}) {
        if (name.ends_with(suffix)) {
            return true;
        }
    }
    return false;
}

/// The name `ros2 run` takes for the file at @p path, or empty when it is not executable.
std::string executable_name(const fs::directory_entry& entry) {
    std::error_code error;
    if (!entry.is_regular_file(error)) {
        return {};
    }
    const fs::path& path = entry.path();
#ifdef _WIN32
    const std::string extension = path.extension().string();
    if (extension == ".exe") {
        return path.stem().string();
    }
    if (extension == ".bat" || extension == ".cmd" || extension == ".py") {
        return path.filename().string();
    }
    return {};
#else
    const auto permissions = entry.status(error).permissions();
    const auto executable = fs::perms::owner_exec | fs::perms::group_exec | fs::perms::others_exec;
    return (permissions & executable) != fs::perms::none ? path.filename().string() : std::string();
#endif
}

fs::path prefix_of(const std::string& package) {
    if (!is_package_name(package)) {
        throw PackageError("'" + package + "' is not a package name");
    }
    fs::path prefix;
    try {
        ament_index_cpp::get_package_prefix(package, prefix);
    } catch (const ament_index_cpp::PackageNotFoundError&) {
        throw PackageError("The package " + package +
                           " is not installed, or its workspace is not sourced; list_launchables "
                           "shows the packages that can start something");
    }
    return prefix;
}

std::vector<std::string> executables_in(const fs::path& directory) {
    std::set<std::string> names;
    std::error_code error;
    if (!fs::is_directory(directory, error)) {
        return {};
    }
    for (fs::recursive_directory_iterator
             it(directory, fs::directory_options::skip_permission_denied, error),
         end;
         !error && it != end; it.increment(error)) {
        if (std::string name = executable_name(*it); !name.empty()) {
            names.insert(std::move(name));
        }
    }
    return {names.begin(), names.end()};
}

/// Paths, relative to @p share, of the files under it named @p name, or of every launch file when
/// @p name is empty.
std::vector<std::string> files_in(const fs::path& share, const std::string& name) {
    std::vector<std::string> found;
    std::error_code error;
    if (!fs::is_directory(share, error)) {
        return found;
    }
    for (fs::recursive_directory_iterator
             it(share, fs::directory_options::skip_permission_denied, error),
         end;
         !error && it != end; it.increment(error)) {
        std::error_code status_error;
        if (!it->is_regular_file(status_error)) {
            continue;
        }
        const std::string file = it->path().filename().string();
        if (name.empty() ? is_launch_file_name(file) : file == name) {
            found.push_back(it->path().lexically_relative(share).generic_string());
        }
    }
    std::sort(found.begin(), found.end());
    return found;
}

/// The names of the launch files under @p share, which `ros2 launch` takes.
std::vector<std::string> launch_file_names(const fs::path& share) {
    std::set<std::string> names;
    for (const auto& path : files_in(share, std::string())) {
        names.insert(fs::path(path).filename().string());
    }
    return {names.begin(), names.end()};
}

}  // namespace

bool is_package_name(const std::string& name) {
    if (name.empty() || std::isalpha(static_cast<unsigned char>(name.front())) == 0) {
        return false;
    }
    return std::all_of(name.begin(), name.end(), [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_';
    });
}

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

Launchables launchables_of(const std::string& package) {
    const fs::path prefix = prefix_of(package);
    return Launchables{executables_in(prefix / "lib" / package),
                       launch_file_names(prefix / "share" / package)};
}

std::map<std::string, Launchables> installed_launchables() {
    std::map<std::string, Launchables> out;
    for (const auto& [package, prefix] : ament_index_cpp::get_resources_by_name("packages")) {
        if (!is_package_name(package)) {
            continue;
        }
        Launchables found{executables_in(prefix / "lib" / package),
                          launch_file_names(prefix / "share" / package)};
        if (!found.executables.empty() || !found.launch_files.empty()) {
            out[package] = std::move(found);
        }
    }
    return out;
}

fs::path find_executable(const std::string& package, const std::string& name) {
    const fs::path directory = prefix_of(package) / "lib" / package;
    std::error_code error;
    if (fs::is_directory(directory, error)) {
        for (fs::recursive_directory_iterator
                 it(directory, fs::directory_options::skip_permission_denied, error),
             end;
             !error && it != end; it.increment(error)) {
            if (executable_name(*it) == name) {
                return it->path();
            }
        }
    }
    std::string list;
    for (const auto& known : executables_in(directory)) {
        list += (list.empty() ? "" : ", ") + known;
    }
    throw PackageError("The package " + package + " has no executable " + name +
                       (list.empty() ? std::string("; it has none") : "; it has " + list));
}

void check_launch_file(const std::string& package, const std::string& file) {
    if (file.empty() || file.find('/') != std::string::npos || file.find('\\') != std::string::npos) {
        throw PackageError("Give the launch file by name, such as bringup.launch.py");
    }
    const fs::path prefix = prefix_of(package);
    const auto found = files_in(prefix / "share" / package, file);
    if (found.empty()) {
        throw PackageError("The package " + package + " has no file named " + file +
                           "; list_launchables shows its launch files");
    }
    if (found.size() > 1) {
        std::string list;
        for (const auto& path : found) {
            list += (list.empty() ? "" : ", ") + path;
        }
        throw PackageError("The package " + package + " has more than one file named " + file + " (" +
                           list + "), so ros2 launch cannot tell which to start");
    }
}

}  // namespace mcp_ros2
