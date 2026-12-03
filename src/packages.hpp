#pragma once

// Installed packages, as the ament index lists them: their interface types, and the executables
// and launch files that `ros2 run` and `ros2 launch` can start.

#include <filesystem>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace mcp_ros2 {

/// Thrown for a package, executable or launch file that is not installed.
class PackageError : public std::invalid_argument {
   public:
    using std::invalid_argument::invalid_argument;
};

/// The interface types of each package, as `msg/Name`, `srv/Name` and `action/Name`, sorted.
std::map<std::string, std::vector<std::string>> installed_interfaces();

/// What a package can start.
struct Launchables {
    std::vector<std::string> executables;   ///< Names for `ros2 run`.
    std::vector<std::string> launch_files;  ///< File names for `ros2 launch`.
};

/// The executables and launch files of every installed package that has any, by package.
std::map<std::string, Launchables> installed_launchables();

/// The executables and launch files of @p package. Throws PackageError when it is not installed.
Launchables launchables_of(const std::string& package);

/// The path of @p package's executable @p name, found where `ros2 run` looks for it; throws
/// PackageError when the package has none of that name.
std::filesystem::path find_executable(const std::string& package, const std::string& name);

/// Throws PackageError unless @p package has exactly one file named @p file under its share
/// directory, which is how `ros2 launch` finds a launch file given by name.
void check_launch_file(const std::string& package, const std::string& file);

/// Whether @p name can be a package name: letters, digits and underscores, starting with a letter.
bool is_package_name(const std::string& name);

}  // namespace mcp_ros2
