#include "packages.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

/// Sets @p name to @p value, or removes it when there is no value.
void set_variable(const char* name, const std::optional<std::string>& value) {
#ifdef _WIN32
    // An empty value removes the variable.
    _putenv_s(name, value.value_or("").c_str());
#else
    if (value) {
        ::setenv(name, value->c_str(), 1);
    } else {
        ::unsetenv(name);
    }
#endif
}

void write(const fs::path& path, const std::string& content = {}) {
    fs::create_directories(path.parent_path());
    std::ofstream(path) << content;
}

/// An install prefix with one package, fake_pkg, as the only one AMENT_PREFIX_PATH names.
class PackagesTest : public ::testing::Test {
   protected:
    void SetUp() override {
        prefix_ =
            fs::temp_directory_path() / ("mcp_ros2_packages_" + std::to_string(std::random_device{}()));
        fs::remove_all(prefix_);
        const fs::path index = prefix_ / "share" / "ament_index" / "resource_index";
        write(index / "packages" / "fake_pkg");
        write(index / "rosidl_interfaces" / "fake_pkg", "msg/Thing.idl\nmsg/Thing.msg\nsrv/Do.idl\n");

        const fs::path lib = prefix_ / "lib" / "fake_pkg";
#ifdef _WIN32
        write(lib / "tool.exe");
#else
        write(lib / "tool");
        fs::permissions(lib / "tool", fs::perms::owner_all);
#endif
        write(lib / "data.txt");

        const fs::path share = prefix_ / "share" / "fake_pkg";
        write(share / "launch" / "demo.launch.py");
        write(share / "launch" / "other.launch.xml");
        write(share / "a" / "dup.launch.py");
        write(share / "b" / "dup.launch.py");
        write(share / "config" / "params.yaml");

        if (const char* old = std::getenv("AMENT_PREFIX_PATH"); old != nullptr) {
            saved_ = old;
        }
        set_variable("AMENT_PREFIX_PATH", prefix_.string());
    }

    void TearDown() override {
        set_variable("AMENT_PREFIX_PATH", saved_);
        std::error_code error;
        fs::remove_all(prefix_, error);
    }

    fs::path prefix_;
    std::optional<std::string> saved_;
};

TEST_F(PackagesTest, ListsExecutablesAndLaunchFiles) {
    const auto found = mcp_ros2::launchables_of("fake_pkg");
    EXPECT_EQ(found.executables, (std::vector<std::string>{"tool"}));
    EXPECT_EQ(found.launch_files,
              (std::vector<std::string>{"demo.launch.py", "dup.launch.py", "other.launch.xml"}));

    const auto all = mcp_ros2::installed_launchables();
    ASSERT_EQ(all.size(), 1U);
    EXPECT_EQ(all.begin()->first, "fake_pkg");

    EXPECT_THROW(mcp_ros2::launchables_of("no_such_pkg"), mcp_ros2::PackageError);
    EXPECT_THROW(mcp_ros2::launchables_of("../etc"), mcp_ros2::PackageError);
}

TEST_F(PackagesTest, ChecksWhatWillBeStarted) {
    const auto tool = mcp_ros2::find_executable("fake_pkg", "tool");
    EXPECT_EQ(tool.stem(), "tool");
    EXPECT_EQ(tool.parent_path().filename(), "fake_pkg");
    try {
        (void)mcp_ros2::find_executable("fake_pkg", "nope");
        ADD_FAILURE() << "nope is no executable";
    } catch (const mcp_ros2::PackageError& error) {
        EXPECT_NE(std::string(error.what()).find("has no executable nope; it has tool"),
                  std::string::npos)
            << error.what();
    }
    EXPECT_THROW((void)mcp_ros2::find_executable("fake_pkg", "data.txt"), mcp_ros2::PackageError);

    EXPECT_NO_THROW(mcp_ros2::check_launch_file("fake_pkg", "demo.launch.py"));
    EXPECT_THROW(mcp_ros2::check_launch_file("fake_pkg", "missing.launch.py"), mcp_ros2::PackageError);
    EXPECT_THROW(mcp_ros2::check_launch_file("fake_pkg", "launch/demo.launch.py"),
                 mcp_ros2::PackageError);
    try {
        mcp_ros2::check_launch_file("fake_pkg", "dup.launch.py");
        ADD_FAILURE() << "dup.launch.py is ambiguous";
    } catch (const mcp_ros2::PackageError& error) {
        EXPECT_NE(std::string(error.what()).find("more than one"), std::string::npos) << error.what();
    }
}

TEST_F(PackagesTest, ListsInterfaceTypes) {
    const auto interfaces = mcp_ros2::installed_interfaces();
    ASSERT_EQ(interfaces.size(), 1U);
    EXPECT_EQ(interfaces.at("fake_pkg"), (std::vector<std::string>{"msg/Thing", "srv/Do"}));
}

TEST(PackageNameTest, AcceptsOnlyPackageNames) {
    EXPECT_TRUE(mcp_ros2::is_package_name("nav2_bringup"));
    EXPECT_FALSE(mcp_ros2::is_package_name(""));
    EXPECT_FALSE(mcp_ros2::is_package_name("_hidden"));
    EXPECT_FALSE(mcp_ros2::is_package_name("a/b"));
    EXPECT_FALSE(mcp_ros2::is_package_name(".."));
}

}  // namespace
