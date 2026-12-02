#include "processes.hpp"

#include <gtest/gtest.h>

#ifndef _WIN32
#include <fcntl.h>
#include <unistd.h>

#include <csignal>
#endif

#include <algorithm>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;

template <typename Ready>
bool wait_for(Ready ready, std::chrono::milliseconds timeout = 10s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!ready()) {
        if (std::chrono::steady_clock::now() > deadline) {
            return false;
        }
        std::this_thread::sleep_for(20ms);
    }
    return true;
}

bool has_line(const std::vector<std::string>& lines, const std::string& line) {
    return std::find(lines.begin(), lines.end(), line) != lines.end();
}

TEST(PrintableTest, KeepsTextAndDropsTheRest) {
    EXPECT_EQ(mcp_ros2::printable("\x1b[31mred\x1b[0m text"), "red text");
    EXPECT_EQ(mcp_ros2::printable("a\tb\x01"
                                  "c"),
              "a\tbc");
    EXPECT_EQ(mcp_ros2::printable("caf\xc3\xa9"), "caf\xc3\xa9");
    EXPECT_EQ(mcp_ros2::printable("bad \xff byte"), "bad ? byte");
    EXPECT_EQ(mcp_ros2::printable("cut \xe2\x82"), "cut ??");
}

TEST(ProcessTest, KeepsOutputAndExitCode) {
    mcp_ros2::Process process({MCP_ROS2_TEST_PROGRAM, "hello", "world"});
    ASSERT_TRUE(wait_for([&process] { return !process.alive() && process.output_ended(); }));
    EXPECT_EQ(process.output_count(), 2U);
    EXPECT_EQ(process.output(10), (std::vector<std::string>{"hello", "world"}));
    EXPECT_EQ(process.output(1), (std::vector<std::string>{"world"}));
    EXPECT_EQ(process.exit_code(), 0);

    mcp_ros2::Process failing({MCP_ROS2_TEST_PROGRAM, "exit", "3"});
    ASSERT_TRUE(wait_for([&failing] { return !failing.running(); }));
    EXPECT_EQ(failing.exit_code(), 3);
}

TEST(ProcessTest, SetsUpTheEnvironment) {
    mcp_ros2::Process process({MCP_ROS2_TEST_PROGRAM, "env", "PYTHONUNBUFFERED"});
    ASSERT_TRUE(wait_for([&process] { return process.output_ended(); }));
    EXPECT_TRUE(has_line(process.output(10), "PYTHONUNBUFFERED=1"));
}

TEST(ProcessTest, ReportsAProgramThatCannotStart) {
    EXPECT_THROW(mcp_ros2::Process({"mcp_ros2_no_such_program"}), mcp_ros2::ProcessError);
}

TEST(ProcessTest, StopsARunningProgram) {
    mcp_ros2::Process process({MCP_ROS2_TEST_PROGRAM, "wait"});
    ASSERT_TRUE(wait_for([&process] { return has_line(process.output(10), "ready"); }));
    EXPECT_TRUE(process.running());
#ifdef _WIN32
    // Ctrl-Break needs a console shared with the program; without one, end it.
    if (!process.interrupt() || !wait_for([&process] { return !process.alive(); }, 5s)) {
        process.kill();
    }
    ASSERT_TRUE(wait_for([&process] { return !process.alive(); }));
#else
    EXPECT_TRUE(process.interrupt());
    ASSERT_TRUE(wait_for([&process] { return !process.alive(); }));
    EXPECT_EQ(process.exit_code(), -SIGINT);
#endif
    EXPECT_FALSE(process.interrupt() && process.alive());
}

#ifndef _WIN32
TEST(ProcessTest, StopsTheProcessesAProgramStarted) {
    // The shell starts the test program in the background and waits for it. A non-interactive
    // shell's background jobs ignore SIGINT, so this uses terminate().
    mcp_ros2::Process process({"/bin/sh", "-c", std::string(MCP_ROS2_TEST_PROGRAM) + " wait & wait"});
    ASSERT_TRUE(wait_for([&process] { return has_line(process.output(10), "ready"); }));
    process.terminate();
    ASSERT_TRUE(wait_for([&process] { return !process.alive(); })) << "a process of the group is left";
}

TEST(ProcessTest, PassesOnlyTheStandardStreams) {
    const int inheritable = ::open("/dev/null", O_RDONLY);
    ASSERT_GE(inheritable, 0);
    mcp_ros2::Process process({MCP_ROS2_TEST_PROGRAM, "fds"});
    ASSERT_TRUE(wait_for([&process] { return process.output_ended(); }));
    ::close(inheritable);
    EXPECT_EQ(process.output(10), (std::vector<std::string>{"open descriptors: 0"}));
}

TEST(ProcessTest, KillsWhatIsLeftWhenDestroyed) {
    long pid = 0;
    {
        mcp_ros2::Process process({MCP_ROS2_TEST_PROGRAM, "wait"});
        ASSERT_TRUE(wait_for([&process] { return has_line(process.output(10), "ready"); }));
        pid = process.pid();
    }
    EXPECT_NE(::kill(static_cast<pid_t>(pid), 0), 0);
}
#endif

}  // namespace
