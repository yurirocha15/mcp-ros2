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

TEST_F(PackagesTest, ListsInterfaceTypes) {
    const auto interfaces = mcp_ros2::installed_interfaces();
    ASSERT_EQ(interfaces.size(), 1U);
    EXPECT_EQ(interfaces.at("fake_pkg"), (std::vector<std::string>{"msg/Thing", "srv/Do"}));
}

}  // namespace
