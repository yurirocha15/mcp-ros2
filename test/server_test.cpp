// End-to-end tests of the server binary over stdio, against a test node (Robot) with published
// topics (camera images, a map and a point cloud among them), subscribed topics, a service, an
// action, parameters, a static transform and log messages, and a lifecycle node.

#include "image.hpp"

#include <mcp/mcp.hpp>
#include <mcp/transport/http_client.hpp>
#include <mcp/transport/tls.hpp>

#include <example_interfaces/action/fibonacci.hpp>
#include <example_interfaces/srv/add_two_ints.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include <gtest/gtest.h>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/wait.h>
#include <unistd.h>
#include <csignal>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using nlohmann::json;
using namespace std::chrono_literals;
using Fibonacci = example_interfaces::action::Fibonacci;
using FibonacciHandle = rclcpp_action::ServerGoalHandle<Fibonacci>;

/// Test node with publishers, subscriptions, a service, an action server, parameters and a static
/// transform, and a lifecycle node beside it.
class Robot {
   public:
    Robot()
        : node_(std::make_shared<rclcpp::Node>("test_robot")),
          lifecycle_(std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_lifecycle")) {
        rcl_interfaces::msg::ParameterDescriptor speed;
        speed.description = "Top speed in m/s";
        rcl_interfaces::msg::FloatingPointRange speed_range;
        speed_range.from_value = 0.0;
        speed_range.to_value = 10.0;
        speed.floating_point_range.push_back(speed_range);
        node_->declare_parameter("speed", 1.0, speed);
        node_->declare_parameter("name", "robot");
        node_->declare_parameter("count", 3);
        node_->declare_parameter("flags", std::vector<bool>{true, false});

        chatter_ = node_->create_publisher<std_msgs::msg::String>("chatter", 10);
        camera_ = node_->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);
        compressed_ = node_->create_publisher<sensor_msgs::msg::CompressedImage>(
            "camera/image_raw/compressed", 10);
        cloud_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("points", 10);
        timer_ = node_->create_wall_timer(50ms, [this] {
            std_msgs::msg::String message;
            message.data = "hello " + std::to_string(sent_++);
            chatter_->publish(message);
            camera_->publish(camera_image());
            compressed_->publish(compressed_image());
            cloud_->publish(point_cloud());
        });
        // Published once, as map servers do: late subscribers get it through transient local.
        map_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>("map",
                                                                     rclcpp::QoS(1).transient_local());
        map_->publish(occupancy_grid());
        commands_ = node_->create_subscription<geometry_msgs::msg::Twist>(
            "commands", 10, [this](const geometry_msgs::msg::Twist& message) {
                const std::lock_guard lock(mutex_);
                last_command_ = message;
            });
        stamped_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
            "stamped", 10, [this](const geometry_msgs::msg::TwistStamped& message) {
                const std::lock_guard lock(mutex_);
                last_stamped_ = message;
            });
        adder_ = node_->create_service<example_interfaces::srv::AddTwoInts>(
            "add_two_ints",
            [](const std::shared_ptr<example_interfaces::srv::AddTwoInts::Request> request,
               std::shared_ptr<example_interfaces::srv::AddTwoInts::Response> response) {
                response->sum = request->a + request->b;
            });
        fibonacci_ = rclcpp_action::create_server<Fibonacci>(
            node_, "fibonacci",
            [](const rclcpp_action::GoalUUID&, const std::shared_ptr<const Fibonacci::Goal>& goal) {
                return goal->order >= 0 ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                                        : rclcpp_action::GoalResponse::REJECT;
            },
            [](const std::shared_ptr<FibonacciHandle>&) {
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](const std::shared_ptr<FibonacciHandle>& handle) {
                const std::lock_guard lock(mutex_);
                workers_.emplace_back([this, handle] { run_fibonacci(handle); });
            });

        broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_);
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = node_->now();
        transform.header.frame_id = "map";
        transform.child_frame_id = "base_link";
        transform.transform.translation.x = 1.0;
        transform.transform.translation.y = 2.0;
        transform.transform.rotation.z = std::sin(std::numbers::pi / 4);
        transform.transform.rotation.w = std::cos(std::numbers::pi / 4);
        broadcaster_->sendTransform(transform);

        executor_.add_node(node_);
        executor_.add_node(lifecycle_->get_node_base_interface());
        spinner_ = std::thread([this] { executor_.spin(); });
    }

    ~Robot() {
        stopping_ = true;
        {
            const std::lock_guard lock(mutex_);
            for (auto& worker : workers_) {
                worker.join();
            }
        }
        executor_.cancel();
        spinner_.join();
    }

    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;

    rclcpp::Node& node() { return *node_; }

    std::optional<geometry_msgs::msg::Twist> last_command() {
        const std::lock_guard lock(mutex_);
        return last_command_;
    }

    std::optional<geometry_msgs::msg::TwistStamped> last_stamped() {
        const std::lock_guard lock(mutex_);
        return last_stamped_;
    }

    void warn(const std::string& text) { RCLCPP_WARN(node_->get_logger(), "%s", text.c_str()); }

   private:
    /// A 32x16 red rgb8 image.
    static sensor_msgs::msg::Image camera_image() {
        sensor_msgs::msg::Image image;
        image.header.frame_id = "camera";
        image.width = 32;
        image.height = 16;
        image.encoding = "rgb8";
        image.step = 96;
        image.data.assign(1536, 0);
        for (std::size_t i = 0; i < image.data.size(); i += 3) {
            image.data[i] = 255;
        }
        return image;
    }

    /// A 2x2 gray PNG.
    static sensor_msgs::msg::CompressedImage compressed_image() {
        sensor_msgs::msg::CompressedImage image;
        image.header.frame_id = "camera";
        image.format = "rgb8; png compressed bgr8";
        image.data =
            mcp_ros2::encode_png(mcp_ros2::Picture{2, 2, 3, std::vector<std::uint8_t>(12, 200)});
        return image;
    }

    /// Two points in view and one without coordinates.
    static sensor_msgs::msg::PointCloud2 point_cloud() {
        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.frame_id = "lidar";
        const std::array<float, 9> points{
            1.0F, 0.0F, 0.5F, 0.0F, 2.0F, 1.0F, std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F};
        for (const auto& [name, offset] : {std::pair<const char*, std::uint32_t>{"x", 0},
                                           std::pair<const char*, std::uint32_t>{"y", 4},
                                           std::pair<const char*, std::uint32_t>{"z", 8}}) {
            sensor_msgs::msg::PointField field;
            field.name = name;
            field.offset = offset;
            field.datatype = sensor_msgs::msg::PointField::FLOAT32;
            field.count = 1;
            cloud.fields.push_back(field);
        }
        cloud.height = 1;
        cloud.width = 3;
        cloud.point_step = 12;
        cloud.row_step = 36;
        cloud.is_dense = false;
        cloud.data.resize(sizeof points);
        std::memcpy(cloud.data.data(), points.data(), sizeof points);
        return cloud;
    }

    /// A 4x3 map with free, occupied, half-occupied and unknown cells.
    static nav_msgs::msg::OccupancyGrid occupancy_grid() {
        nav_msgs::msg::OccupancyGrid map;
        map.header.frame_id = "map";
        map.info.resolution = 0.5F;
        map.info.width = 4;
        map.info.height = 3;
        map.info.origin.position.x = -1.0;
        map.info.origin.position.y = -2.0;
        map.info.origin.orientation.w = 1.0;
        map.data = {0, 0, 100, -1, 0, 50, 100, -1, 0, 0, 0, -1};
        return map;
    }

    void run_fibonacci(const std::shared_ptr<FibonacciHandle>& handle) {
        auto feedback = std::make_shared<Fibonacci::Feedback>();
        auto result = std::make_shared<Fibonacci::Result>();
        feedback->sequence = {0};
        for (int i = 1; i <= handle->get_goal()->order; ++i) {
            if (stopping_) {
                result->sequence = feedback->sequence;
                handle->abort(result);
                return;
            }
            if (handle->is_canceling()) {
                result->sequence = feedback->sequence;
                handle->canceled(result);
                return;
            }
            const auto size = feedback->sequence.size();
            feedback->sequence.push_back(
                size < 2 ? 1 : feedback->sequence[size - 1] + feedback->sequence[size - 2]);
            handle->publish_feedback(feedback);
            std::this_thread::sleep_for(20ms);
        }
        result->sequence = feedback->sequence;
        handle->succeed(result);
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp_lifecycle::LifecycleNode::SharedPtr lifecycle_;
    rclcpp::executors::MultiThreadedExecutor executor_;
    std::thread spinner_;
    std::atomic<bool> stopping_{false};
    std::atomic<int> sent_{0};
    std::mutex mutex_;
    std::optional<geometry_msgs::msg::Twist> last_command_;
    std::optional<geometry_msgs::msg::TwistStamped> last_stamped_;
    std::vector<std::thread> workers_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr chatter_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr camera_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr commands_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_;
    rclcpp::Service<example_interfaces::srv::AddTwoInts>::SharedPtr adder_;
    rclcpp_action::Server<Fibonacci>::SharedPtr fibonacci_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

Robot* g_robot = nullptr;

class RosEnvironment : public ::testing::Environment {
   public:
    void SetUp() override {
        rclcpp::init(0, nullptr);
        robot_ = std::make_unique<Robot>();
        g_robot = robot_.get();
    }
    void TearDown() override {
        g_robot = nullptr;
        robot_.reset();
        rclcpp::shutdown();
    }

   private:
    std::unique_ptr<Robot> robot_;
};

const auto* const g_ENVIRONMENT = ::testing::AddGlobalTestEnvironment(new RosEnvironment);

bool contains_name(const json& list, const std::string& name) {
    for (const json& item : list) {
        if ((item.is_string() && item == name) ||
            (item.is_object() && item.value("name", "") == name)) {
            return true;
        }
    }
    return false;
}

template <typename Ready>
bool wait_for(Ready ready, std::chrono::seconds timeout = 10s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!ready()) {
        if (std::chrono::steady_clock::now() > deadline) {
            return false;
        }
        std::this_thread::sleep_for(100ms);
    }
    return true;
}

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

/// A package for the launch and run tools, installed under a temporary prefix that
/// AMENT_PREFIX_PATH names while it exists: the test program as an executable, and a launch file
/// that starts the program and leaves it waiting.
class FakePackage {
   public:
    static constexpr const char* g_NAME = "mcp_ros2_test_pkg";

    FakePackage()
        : prefix_(std::filesystem::temp_directory_path() /
                  ("mcp_ros2_test_pkg_" + std::to_string(std::random_device{}()))) {
        namespace fs = std::filesystem;
        fs::remove_all(prefix_);
        const fs::path marker =
            prefix_ / "share" / "ament_index" / "resource_index" / "packages" / g_NAME;
        fs::create_directories(marker.parent_path());
        std::ofstream(marker).close();

        const fs::path program(MCP_ROS2_TEST_PROGRAM);
        const fs::path lib = prefix_ / "lib" / g_NAME;
        fs::create_directories(lib);
        const fs::path installed = lib / program.filename();
        fs::copy_file(program, installed, fs::copy_options::overwrite_existing);
#ifndef _WIN32
        fs::permissions(installed, fs::perms::owner_all);
#endif
        const fs::path launch = prefix_ / "share" / g_NAME / "launch";
        fs::create_directories(launch);
        std::ofstream(launch / "wait.launch.py")
            << "from launch import LaunchDescription\n"
               "from launch.actions import ExecuteProcess\n\n\n"
               "def generate_launch_description():\n"
               "    return LaunchDescription(\n"
               "        [ExecuteProcess(cmd=[r'"
            << installed.generic_string() << "', 'wait'], output='screen')]\n    )\n";

        if (const char* old = std::getenv("AMENT_PREFIX_PATH"); old != nullptr && *old != '\0') {
            saved_ = old;
        }
#ifdef _WIN32
        const char separator = ';';
#else
        const char separator = ':';
#endif
        set_variable("AMENT_PREFIX_PATH",
                     prefix_.string() + (saved_ ? separator + *saved_ : std::string()));
    }

    ~FakePackage() {
        set_variable("AMENT_PREFIX_PATH", saved_);
        std::error_code error;
        std::filesystem::remove_all(prefix_, error);
    }

    FakePackage(const FakePackage&) = delete;
    FakePackage& operator=(const FakePackage&) = delete;

    /// The name ros2 run takes for the test program.
    static std::string executable() {
        return std::filesystem::path(MCP_ROS2_TEST_PROGRAM).stem().string();
    }

   private:
    std::filesystem::path prefix_;
    std::optional<std::string> saved_;
};

/// Whether a line of @p output contains @p text.
bool has_output(const json& output, const std::string& text) {
    return std::any_of(output.begin(), output.end(), [&text](const json& line) {
        return line.is_string() && line.get<std::string>().find(text) != std::string::npos;
    });
}

/// A child process, stopped on destruction.
class Child {
   public:
    explicit Child(const std::vector<std::string>& command) {
#ifdef _WIN32
        std::string line;
        for (const std::string& arg : command) {
            line += (line.empty() ? "\"" : " \"") + arg + "\"";
        }
        STARTUPINFOA startup{};
        startup.cb = sizeof startup;
        if (CreateProcessA(nullptr, line.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &startup,
                           &process_) == 0) {
            throw std::runtime_error("cannot start " + command.front());
        }
#else
        std::vector<char*> argv;
        for (const std::string& arg : command) {
            argv.push_back(const_cast<char*>(arg.c_str()));
        }
        argv.push_back(nullptr);
        pid_ = ::fork();
        if (pid_ == 0) {
            ::execv(argv[0], argv.data());
            ::_exit(127);
        }
        if (pid_ < 0) {
            throw std::runtime_error("cannot start " + command.front());
        }
#endif
    }

    ~Child() {
#ifdef _WIN32
        TerminateProcess(process_.hProcess, 1);
        WaitForSingleObject(process_.hProcess, INFINITE);
        CloseHandle(process_.hThread);
        CloseHandle(process_.hProcess);
#else
        if (killed_) {
            return;
        }
        ::kill(pid_, SIGINT);
        int status = 0;
        for (int i = 0; i < 100; ++i) {
            if (::waitpid(pid_, &status, WNOHANG) == pid_) {
                return;
            }
            std::this_thread::sleep_for(100ms);
        }
        ::kill(pid_, SIGKILL);
        ::waitpid(pid_, &status, 0);
#endif
    }

    Child(const Child&) = delete;
    Child& operator=(const Child&) = delete;

    /// Ends the process at once, as a crash does, and waits until it has ended.
    void kill() {
#ifdef _WIN32
        TerminateProcess(process_.hProcess, 1);
        WaitForSingleObject(process_.hProcess, INFINITE);
#else
        ::kill(pid_, SIGKILL);
        int status = 0;
        ::waitpid(pid_, &status, 0);
        killed_ = true;
#endif
    }

   private:
#ifdef _WIN32
    PROCESS_INFORMATION process_{};
#else
    pid_t pid_ = -1;
    bool killed_ = false;
#endif
};

std::uint16_t free_port() {
    boost::asio::io_context io;
    const boost::asio::ip::tcp::acceptor acceptor(
        io, boost::asio::ip::tcp::endpoint(boost::asio::ip::make_address("127.0.0.1"), 0));
    return acceptor.local_endpoint().port();
}

class ServerTest : public ::testing::Test {
   protected:
    /// Starts the server and waits until its graph queries list the test node's topics, service
    /// and action.
    void connect(const std::vector<std::string>& extra_args = {},
                 mcp::ClientProtocol protocol = mcp::ClientProtocol::automatic()) {
        std::vector<std::string> command{MCP_ROS2_BINARY};
        command.insert(command.end(), extra_args.begin(), extra_args.end());
        mcp::ClientOptions options;
        options.request_timeout = std::chrono::minutes(2);
        options.protocol = std::move(protocol);
        client_ = std::make_unique<mcp::Client>(mcp::Endpoint::stdio(command), options);
        client_->sync().connect("mcp-ros2-test", "1.0.0");
        ASSERT_TRUE(wait_for([this] {
            return contains_name(call("list_nodes")["nodes"], "/test_robot") &&
                   contains_name(call("list_topics")["topics"], "/chatter") &&
                   contains_name(call("list_topics")["topics"], "/commands") &&
                   contains_name(call("list_services")["services"], "/add_two_ints") &&
                   contains_name(call("list_actions")["actions"], "/fibonacci");
        })) << "the server did not discover the robot";
    }

    void TearDown() override { client_.reset(); }

    json call(const std::string& name, const json& args = json::object()) {
        const mcp::CallToolResult result = client_->sync().call_tool(name, args);
        EXPECT_FALSE(result.isError.value_or(false)) << name << ": " << mcp::result_text(result);
        return result.structuredContent.value_or(json::object());
    }

    /// The whole result, for tools that return images.
    mcp::CallToolResult call_result(const std::string& name, const json& args = json::object()) {
        mcp::CallToolResult result = client_->sync().call_tool(name, args);
        EXPECT_FALSE(result.isError.value_or(false)) << name << ": " << mcp::result_text(result);
        return result;
    }

    std::string call_error(const std::string& name, const json& args = json::object()) {
        const mcp::CallToolResult result = client_->sync().call_tool(name, args);
        EXPECT_TRUE(result.isError.value_or(false))
            << name << " succeeded: " << mcp::result_text(result);
        return mcp::result_text(result);
    }

    std::vector<std::string> tool_names() {
        std::vector<std::string> names;
        for (const auto& tool : client_->sync().list_tools().tools) {
            names.push_back(tool.name);
        }
        return names;
    }

    bool has_tool(const std::string& name) {
        const auto names = tool_names();
        return std::find(names.begin(), names.end(), name) != names.end();
    }

    std::unique_ptr<mcp::Client> client_;
};

TEST_F(ServerTest, ListsTheGraph) {
    connect();
    EXPECT_TRUE(contains_name(call("list_nodes")["nodes"], "/test_robot"));
    const json topics = call("list_topics")["topics"];
    for (const json& topic : topics) {
        if (topic["name"] == "/chatter") {
            EXPECT_EQ(topic["types"], json({"std_msgs/msg/String"}));
            EXPECT_GE(topic["publishers"], 1);
        }
    }
    // Hidden topics and the standard per-node services are excluded by default.
    EXPECT_FALSE(contains_name(topics, "/fibonacci/_action/feedback"));
    EXPECT_TRUE(contains_name(call("list_topics", {{"hidden", true}})["topics"],
                              "/fibonacci/_action/feedback"));
    EXPECT_FALSE(contains_name(call("list_services")["services"], "/test_robot/get_parameters"));
    EXPECT_TRUE(contains_name(call("list_services", {{"all", true}})["services"],
                              "/test_robot/get_parameters"));
    const json actions = call("list_actions")["actions"];
    ASSERT_TRUE(contains_name(actions, "/fibonacci"));
}

TEST_F(ServerTest, DescribesNodesAndTopics) {
    connect();
    const json node = call("node_info", {{"node", "test_robot"}});
    EXPECT_EQ(node["node"], "/test_robot");
    EXPECT_TRUE(contains_name(node["publishers"], "/chatter"));
    EXPECT_TRUE(contains_name(node["subscribers"], "/commands"));
    EXPECT_TRUE(contains_name(node["services"], "/add_two_ints"));
    EXPECT_TRUE(contains_name(node["action_servers"], "/fibonacci"));
    EXPECT_NE(call_error("node_info", {{"node", "/nobody"}}).find("There is no node /nobody"),
              std::string::npos);

    const json topic = call("topic_info", {{"topic", "/chatter"}});
    ASSERT_FALSE(topic["publishers"].empty());
    const json& publisher = topic["publishers"][0];
    EXPECT_EQ(publisher["node"], "/test_robot");
    EXPECT_EQ(publisher["type"], "std_msgs/msg/String");
    EXPECT_EQ(publisher["qos"]["reliability"], "reliable");
    EXPECT_EQ(publisher["qos"]["durability"], "volatile");
}

TEST_F(ServerTest, DescribesInterfaces) {
    connect();
    const json twist = call("describe_interface", {{"type", "geometry_msgs/msg/Twist"}});
    EXPECT_EQ(twist["kind"], "message");
    EXPECT_EQ(twist["fields"]["linear"]["fields"]["x"], "float64");

    const json adder = call("describe_interface", {{"type", "example_interfaces/AddTwoInts"}});
    EXPECT_EQ(adder["kind"], "service");
    EXPECT_EQ(adder["type"], "example_interfaces/srv/AddTwoInts");
    EXPECT_EQ(adder["request"]["a"], "int64");
    EXPECT_EQ(adder["response"]["sum"], "int64");

    const json fibonacci =
        call("describe_interface", {{"type", "example_interfaces/action/Fibonacci"}});
    EXPECT_EQ(fibonacci["goal"]["order"], "int32");
    EXPECT_EQ(fibonacci["result"]["sequence"], "int32[]");

    EXPECT_NE(call_error("describe_interface", {{"type", "no_such_pkg/Thing"}}).find("no installed"),
              std::string::npos);
}

TEST_F(ServerTest, EchoesMessages) {
    connect();
    const json echoed = call("echo", {{"topic", "/chatter"}, {"count", 3}});
    EXPECT_EQ(echoed["type"], "std_msgs/msg/String");
    ASSERT_EQ(echoed["messages"].size(), 3U);
    EXPECT_EQ(echoed["messages"][0]["data"].get<std::string>().rfind("hello ", 0), 0U);

    const json field = call("echo", {{"topic", "chatter"}, {"field", "data"}});
    ASSERT_EQ(field["messages"].size(), 1U);
    EXPECT_TRUE(field["messages"][0].is_string());

    const json silent =
        call("echo", {{"topic", "/silent"}, {"type", "std_msgs/msg/String"}, {"timeout", 0.3}});
    EXPECT_TRUE(silent["messages"].empty());
    EXPECT_NE(silent["note"].get<std::string>().find("Timed out"), std::string::npos);

    EXPECT_NE(call_error("echo", {{"topic", "/nothing"}}).find("give the type"), std::string::npos);
}

TEST_F(ServerTest, MeasuresARate) {
    connect();
    const json stats = call("topic_hz", {{"topic", "/chatter"}, {"seconds", 2}});
    EXPECT_GT(stats["rate_hz"].get<double>(), 10.0) << stats.dump();
    EXPECT_LT(stats["rate_hz"].get<double>(), 40.0) << stats.dump();
    EXPECT_GT(stats["bytes_per_second"].get<double>(), 0.0);
}

TEST_F(ServerTest, PublishesMessages) {
    connect();
    const json published =
        call("publish", {{"topic", "/commands"}, {"message", {{"linear", {{"x", 0.5}}}}}});
    EXPECT_EQ(published["published"], 1);
    EXPECT_EQ(published["type"], "geometry_msgs/msg/Twist");
    ASSERT_TRUE(wait_for([] {
        const auto command = g_robot->last_command();
        return command && command->linear.x == 0.5;
    }));

    call("publish", {{"topic", "/stamped"},
                     {"message", {{"header", {{"stamp", "now"}, {"frame_id", "base_link"}}}}},
                     {"times", 3},
                     {"rate", 20}});
    ASSERT_TRUE(wait_for([] { return g_robot->last_stamped().has_value(); }));
    EXPECT_GT(g_robot->last_stamped()->header.stamp.sec, 0);
    EXPECT_EQ(g_robot->last_stamped()->header.frame_id, "base_link");

    EXPECT_NE(call_error("publish", {{"topic", "/commands"}, {"message", {{"linear", {{"q", 1}}}}}})
                  .find("linear.q: geometry_msgs/msg/Vector3 has no such field"),
              std::string::npos);
}

TEST_F(ServerTest, CallsServices) {
    connect();
    const json called =
        call("call_service", {{"service", "/add_two_ints"}, {"request", {{"a", 2}, {"b", 40}}}});
    EXPECT_EQ(called["response"]["sum"], 42);
    EXPECT_NE(call_error("call_service", {{"service", "/nobody_home"},
                                          {"type", "example_interfaces/srv/AddTwoInts"},
                                          {"timeout", 0.5}})
                  .find("is not available"),
              std::string::npos);
}

TEST_F(ServerTest, RunsActionGoals) {
    connect();
    const json done = call("send_action_goal", {{"action", "/fibonacci"}, {"goal", {{"order", 5}}}});
    EXPECT_EQ(done["accepted"], true);
    EXPECT_EQ(done["status"], "succeeded");
    EXPECT_EQ(done["result"]["sequence"], json({0, 1, 1, 2, 3, 5}));
    EXPECT_GE(done["feedback_count"], 1);

    // A goal still running at the timeout is cancelled.
    const json cut = call("send_action_goal",
                          {{"action", "/fibonacci"}, {"goal", {{"order", 1000}}}, {"timeout", 1}});
    EXPECT_EQ(cut["status"], "canceled") << cut.dump();
    EXPECT_NE(cut["note"].get<std::string>().find("cancel"), std::string::npos);

    const json rejected =
        call("send_action_goal", {{"action", "/fibonacci"}, {"goal", {{"order", -1}}}});
    EXPECT_EQ(rejected["accepted"], false);
}

TEST_F(ServerTest, ReadsAndSetsParameters) {
    connect();
    const json all = call("get_parameters", {{"node", "/test_robot"}})["parameters"];
    EXPECT_EQ(all["speed"], 1.0);
    EXPECT_EQ(all["name"], "robot");
    EXPECT_EQ(all["count"], 3);
    EXPECT_EQ(all["flags"], json({true, false}));
    const json described =
        call("get_parameters", {{"node", "/test_robot"}, {"names", {"speed", "name"}}});
    EXPECT_EQ(described["descriptions"]["speed"],
              json({{"description", "Top speed in m/s"}, {"range", {{"from", 0.0}, {"to", 10.0}}}}))
        << described.dump();
    EXPECT_FALSE(described["descriptions"].contains("name")) << described.dump();

    // An integer for a double parameter becomes a double.
    const json set = call("set_parameters", {{"node", "/test_robot"}, {"parameters", {{"speed", 2}}}});
    EXPECT_EQ(set["results"]["speed"]["successful"], true);
    EXPECT_DOUBLE_EQ(g_robot->node().get_parameter("speed").as_double(), 2.0);
    const json named =
        call("get_parameters", {{"node", "/test_robot"}, {"names", {"speed"}}})["parameters"];
    EXPECT_EQ(named, json({{"speed", 2.0}}));
    call("set_parameters", {{"node", "/test_robot"}, {"parameters", {{"speed", 1.0}}}});

    EXPECT_NE(call_error("set_parameters", {{"node", "/test_robot"}, {"parameters", {{"name", 5}}}})
                  .find("name: expected a string"),
              std::string::npos);
    EXPECT_NE(
        call_error("get_parameters", {{"node", "/nobody"}, {"timeout", 0.5}}).find("does not answer"),
        std::string::npos);
}

TEST_F(ServerTest, LooksUpTransforms) {
    connect();
    const json transform = call(
        "lookup_transform", {{"target_frame", "map"}, {"source_frame", "base_link"}, {"timeout", 5}});
    EXPECT_DOUBLE_EQ(transform["translation"]["x"].get<double>(), 1.0);
    EXPECT_DOUBLE_EQ(transform["translation"]["y"].get<double>(), 2.0);
    EXPECT_NEAR(transform["rpy_degrees"]["yaw"].get<double>(), 90.0, 0.01);
    const json frames = call("list_frames")["frames"];
    EXPECT_TRUE(contains_name(frames, "map"));
    EXPECT_TRUE(contains_name(frames, "base_link"));
    EXPECT_NE(call_error("lookup_transform",
                         {{"target_frame", "map"}, {"source_frame", "moon"}, {"timeout", 0.3}})
                  .find("No transform from moon to map"),
              std::string::npos);
}

TEST_F(ServerTest, ReadOnlyLeavesOutWhatActs) {
    connect({"--read-only"});
    const auto names = tool_names();
    for (const char* acting :
         {"publish", "call_service", "send_action_goal", "set_parameters", "lifecycle_transition"}) {
        EXPECT_EQ(std::find(names.begin(), names.end(), acting), names.end()) << acting;
    }
    for (const char* reading : {"echo", "get_parameters", "lookup_transform", "view_image", "get_logs",
                                "lifecycle_state", "list_interfaces"}) {
        EXPECT_NE(std::find(names.begin(), names.end(), reading), names.end()) << reading;
    }
}

TEST_F(ServerTest, ServesTopicsAsResources) {
    connect();
    const auto read = client_->sync().read_resource("ros://topic/chatter");
    ASSERT_EQ(read.contents.size(), 1U);
    const auto* text = std::get_if<mcp::TextResourceContents>(&read.contents[0]);
    ASSERT_NE(text, nullptr);
    const json body = json::parse(text->text);
    EXPECT_EQ(body["type"], "std_msgs/msg/String");
    EXPECT_EQ(body["message"]["data"].get<std::string>().rfind("hello ", 0), 0U);

    const auto graph = client_->sync().read_resource("ros://graph");
    const auto* graph_text = std::get_if<mcp::TextResourceContents>(&graph.contents[0]);
    ASSERT_NE(graph_text, nullptr);
    EXPECT_TRUE(contains_name(json::parse(graph_text->text)["nodes"], "/test_robot"));
}

TEST_F(ServerTest, NotifiesSubscribersOfNewMessages) {
    connect({}, mcp::ClientProtocol::legacy());
    std::atomic<int> updates{0};
    client_->on_notification("notifications/resources/updated", [&updates](const json& params) {
        if (params.value("uri", "") == "ros://topic/chatter") {
            ++updates;
        }
    });
    client_->sync().send_request("resources/subscribe", json{{"uri", "ros://topic/chatter"}});
    // At most one notification per second, the default notify interval.
    EXPECT_TRUE(wait_for([&updates] { return updates >= 2; }, 5s)) << updates;
    client_->sync().send_request("resources/unsubscribe", json{{"uri", "ros://topic/chatter"}});
}

TEST_F(ServerTest, AllowAndDenyLimitWhatActs) {
    connect({"--allow=/commands", "--allow=/add_*", "--deny=/add_two_ints"});
    call("publish", {{"topic", "/commands"}, {"message", {{"linear", {{"x", 0.25}}}}}});
    EXPECT_NE(call_error("publish", {{"topic", "/stamped"}, {"message", json::object()}})
                  .find("This server may not publish on /stamped"),
              std::string::npos);
    // A deny pattern wins over an allow pattern.
    EXPECT_NE(
        call_error("call_service", {{"service", "/add_two_ints"}, {"request", {{"a", 1}, {"b", 2}}}})
            .find("may not call /add_two_ints"),
        std::string::npos);
    EXPECT_NE(call_error("send_action_goal", {{"action", "/fibonacci"}, {"goal", {{"order", 2}}}})
                  .find("may not send goals to /fibonacci"),
              std::string::npos);
    EXPECT_NE(call_error("set_parameters", {{"node", "/test_robot"}, {"parameters", {{"speed", 3.0}}}})
                  .find("may not set parameters of /test_robot"),
              std::string::npos);
    EXPECT_DOUBLE_EQ(g_robot->node().get_parameter("speed").as_double(), 1.0);
    // Access rules do not apply to the read tools.
    EXPECT_EQ(
        call("get_parameters", {{"node", "/test_robot"}, {"names", {"speed"}}})["parameters"]["speed"],
        1.0);
}

TEST_F(ServerTest, FollowsAndCancelsLongGoals) {
    connect();
    const json sent = call("send_action_goal",
                           {{"action", "/fibonacci"}, {"goal", {{"order", 10}}}, {"wait", false}});
    ASSERT_EQ(sent["accepted"], true);
    const std::string id = sent["goal_id"];
    EXPECT_EQ(id.size(), 36U);
    const json done = call("action_goal_status", {{"goal_id", id}, {"wait", 10}});
    EXPECT_EQ(done["status"], "succeeded") << done.dump();
    EXPECT_EQ(done["result"]["sequence"].size(), 11U);
    EXPECT_GE(done["feedback_count"], 1);

    const json long_goal = call(
        "send_action_goal", {{"action", "/fibonacci"}, {"goal", {{"order", 1000}}}, {"wait", false}});
    const std::string long_id = long_goal["goal_id"];
    const std::string running = call("action_goal_status", {{"goal_id", long_id}})["status"];
    EXPECT_TRUE(running == "accepted" || running == "executing") << running;
    const json cancelled = call("cancel_action_goal", {{"goal_id", long_id}});
    EXPECT_EQ(cancelled["status"], "canceled") << cancelled.dump();

    const json listed = call("action_goal_status");
    ASSERT_EQ(listed["goals"].size(), 2U);
    EXPECT_EQ(listed["goals"][0]["goal_id"], id);
    EXPECT_NE(call_error("action_goal_status", {{"goal_id", "nope"}}).find("There is no goal nope"),
              std::string::npos);
}

TEST_F(ServerTest, EchoesSeveralTopicsAndTimeWindows) {
    connect();
    const json several =
        call("echo", {{"topics", {"/chatter", "camera/image_raw", "/nothing"}}, {"max_array", 4}});
    ASSERT_EQ(several["topics"].size(), 3U) << several.dump();
    EXPECT_EQ(several["topics"][0]["topic"], "/chatter");
    EXPECT_EQ(several["topics"][0]["messages"].size(), 1U);
    EXPECT_EQ(several["topics"][1]["type"], "sensor_msgs/msg/Image");
    EXPECT_EQ(several["topics"][1]["messages"][0]["data"]["length"], 1536);
    EXPECT_NE(several["topics"][2]["error"].get<std::string>().find("give the type"),
              std::string::npos);

    // 20 messages a second.
    const json window = call("echo", {{"topic", "/chatter"}, {"duration", 1}});
    EXPECT_GE(window["messages"].size(), 10U) << window.dump();
    EXPECT_LE(window["messages"].size(), 30U) << window.dump();
    EXPECT_EQ(call("echo", {{"topic", "/chatter"}, {"duration", 1}, {"count", 2}})["messages"].size(),
              2U);

    EXPECT_NE(call_error("echo", {{"topic", "/chatter"}, {"topics", {"/chatter"}}}).find("not both"),
              std::string::npos);
    EXPECT_NE(call_error("echo").find("topic or topics is required"), std::string::npos);
}

TEST_F(ServerTest, ShowsImagesMapsAndPointClouds) {
    connect();
    const auto image_of = [](const mcp::CallToolResult& result) -> const mcp::ImageContent* {
        return result.content.empty() ? nullptr : std::get_if<mcp::ImageContent>(&result.content[0]);
    };

    const auto camera = call_result("view_image", {{"topic", "/camera/image_raw"}, {"max_size", 16}});
    const auto* camera_image = image_of(camera);
    ASSERT_NE(camera_image, nullptr) << mcp::result_text(camera);
    EXPECT_EQ(camera_image->mimeType, "image/png");
    // The PNG signature, base64-encoded.
    EXPECT_EQ(camera_image->data.rfind("iVBORw0KGgo", 0), 0U);
    const json camera_details = camera.structuredContent.value_or(json::object());
    EXPECT_EQ(camera_details["encoding"], "rgb8");
    EXPECT_EQ(camera_details["width"], 32);
    EXPECT_EQ(camera_details["frame_id"], "camera");
    EXPECT_EQ(camera_details["shown"], json({{"width", 16}, {"height", 8}}));

    const auto compressed = call_result("view_image", {{"topic", "/camera/image_raw/compressed"}});
    const auto* compressed_image = image_of(compressed);
    ASSERT_NE(compressed_image, nullptr) << mcp::result_text(compressed);
    EXPECT_EQ(compressed_image->mimeType, "image/png");
    EXPECT_EQ(compressed.structuredContent.value_or(json::object())["width"], 2);

    const auto map = call_result("view_map");
    ASSERT_NE(image_of(map), nullptr) << mcp::result_text(map);
    const json map_details = map.structuredContent.value_or(json::object());
    EXPECT_EQ(map_details["cells"]["width"], 4);
    EXPECT_EQ(map_details["cells"]["height"], 3);
    EXPECT_DOUBLE_EQ(map_details["origin"]["y"].get<double>(), -2.0);
    EXPECT_DOUBLE_EQ(map_details["meters_per_pixel"].get<double>(), 0.5);

    const auto cloud =
        call_result("view_point_cloud", {{"topic", "/points"}, {"range", 5}, {"size", 64}});
    ASSERT_NE(image_of(cloud), nullptr) << mcp::result_text(cloud);
    const json cloud_details = cloud.structuredContent.value_or(json::object());
    EXPECT_EQ(cloud_details["frame_id"], "lidar");
    EXPECT_EQ(cloud_details["points"], 3);
    EXPECT_EQ(cloud_details["points_in_view"], 2);
    EXPECT_EQ(cloud_details["invalid"], 1);
    EXPECT_DOUBLE_EQ(cloud_details["heights"]["highest"].get<double>(), 1.0);

    EXPECT_NE(
        call_error("view_image", {{"topic", "/chatter"}}).find("/chatter carries std_msgs/msg/String"),
        std::string::npos);
    EXPECT_NE(call_error("view_point_cloud", {{"topic", "/points"}, {"z_min", 2}, {"z_max", 1}})
                  .find("z_min must be below z_max"),
              std::string::npos);
}

TEST_F(ServerTest, ReadsLogs) {
    connect();
    const json filter{{"level", "warn"}, {"node", "/test_robot"}, {"contains", "MOTOR 2"}};
    // The server hears messages sent once its /rosout subscription is matched.
    ASSERT_TRUE(wait_for([this, &filter] {
        g_robot->warn("motor 2 is hot");
        return !call("get_logs", filter)["logs"].empty();
    })) << "no log message arrived";
    const json logs = call("get_logs", filter);
    const json& last = logs["logs"].back();
    EXPECT_EQ(last["level"], "warn");
    EXPECT_EQ(last["logger"], "test_robot");
    EXPECT_EQ(last["message"], "motor 2 is hot");
    EXPECT_TRUE(last.contains("location")) << last.dump();
    EXPECT_GE(logs["received"].get<std::size_t>(), logs["matched"].get<std::size_t>());

    EXPECT_TRUE(call("get_logs", {{"level", "error"}, {"contains", "motor 2"}})["logs"].empty());
    EXPECT_EQ(call("get_logs", {{"contains", "motor 2"}, {"limit", 1}})["logs"].size(), 1U);
    EXPECT_NE(call_error("get_logs", {{"level", "loud"}}).find("level"), std::string::npos);

    connect({"--log-buffer=0"});
    EXPECT_FALSE(has_tool("get_logs"));
}

TEST_F(ServerTest, ReadsAndChangesLifecycleStates) {
    connect();
    const json state = call("lifecycle_state", {{"node", "/test_lifecycle"}});
    EXPECT_EQ(state["state"], "unconfigured") << state.dump();
    EXPECT_TRUE(std::any_of(state["transitions"].begin(), state["transitions"].end(),
                            [](const json& available) {
                                return available ==
                                       json({{"transition", "configure"}, {"to", "inactive"}});
                            }))
        << state.dump();
    const json all = call("lifecycle_state")["nodes"];
    EXPECT_TRUE(std::any_of(all.begin(), all.end(), [](const json& node) {
        return node == json({{"node", "/test_lifecycle"}, {"state", "unconfigured"}});
    })) << all.dump();

    const json refused =
        call("lifecycle_transition", {{"node", "/test_lifecycle"}, {"transition", "activate"}});
    EXPECT_EQ(refused["success"], false);
    EXPECT_EQ(refused["state"], "unconfigured");
    EXPECT_NE(refused["note"].get<std::string>().find("configure"), std::string::npos)
        << refused.dump();

    for (const auto& [transition, reached] :
         {std::pair{"configure", "inactive"}, std::pair{"activate", "active"},
          std::pair{"deactivate", "inactive"}, std::pair{"cleanup", "unconfigured"}}) {
        const json changed =
            call("lifecycle_transition", {{"node", "/test_lifecycle"}, {"transition", transition}});
        EXPECT_EQ(changed["success"], true) << changed.dump();
        EXPECT_EQ(changed["state"], reached) << changed.dump();
    }

    EXPECT_NE(call_error("lifecycle_state", {{"node", "/test_robot"}, {"timeout", 0.5}})
                  .find("is not available"),
              std::string::npos);
    connect({"--allow=/commands"});
    EXPECT_NE(
        call_error("lifecycle_transition", {{"node", "/test_lifecycle"}, {"transition", "configure"}})
            .find("may not change the lifecycle state of /test_lifecycle"),
        std::string::npos);
}

TEST_F(ServerTest, ListsInterfaceTypes) {
    connect();
    const json counts = call("list_interfaces")["packages"];
    EXPECT_GE(counts["std_msgs"]["msg"].get<int>(), 10) << counts["std_msgs"].dump();
    EXPECT_EQ(counts["example_interfaces"]["action"], 1);

    const json services =
        call("list_interfaces", {{"package", "example_interfaces"}, {"kind", "srv"}})["types"];
    EXPECT_TRUE(contains_name(services, "example_interfaces/srv/AddTwoInts")) << services.dump();
    EXPECT_FALSE(contains_name(services, "example_interfaces/msg/String"));
    EXPECT_TRUE(contains_name(call("list_interfaces", {{"contains", "twiststamped"}})["types"],
                              "geometry_msgs/msg/TwistStamped"));
    EXPECT_NE(call_error("list_interfaces", {{"package", "no_such_pkg"}}).find("has no interfaces"),
              std::string::npos);
}

TEST_F(ServerTest, StartsProgramsOnlyWhenAllowed) {
    const std::vector<std::string> starting{"list_launchables", "launch", "run", "list_processes",
                                            "stop_process"};
    connect();
    for (const auto& name : starting) {
        EXPECT_FALSE(has_tool(name)) << name;
    }
    connect({"--allow-launch", "--read-only"});
    for (const auto& name : starting) {
        EXPECT_FALSE(has_tool(name)) << name;
    }
    connect({"--allow-launch"});
    for (const auto& name : starting) {
        EXPECT_TRUE(has_tool(name)) << name;
    }
}

TEST_F(ServerTest, RunsLaunchesAndStopsPrograms) {
    const FakePackage package;
    connect({"--allow-launch"});
    const std::string name = FakePackage::g_NAME;
    const json listed = call("list_launchables", {{"package", name}});
    EXPECT_EQ(listed["executables"], json({FakePackage::executable()}));
    EXPECT_EQ(listed["launch_files"], json({"wait.launch.py"}));
    EXPECT_TRUE(call("list_launchables", {{"contains", "mcp_ros2_test"}})["packages"].contains(name));

    const json ran = call("run", {{"package", name},
                                  {"executable", FakePackage::executable()},
                                  {"arguments", {"hello", "world"}},
                                  {"watch", 30}});
    EXPECT_EQ(ran["status"], "exited") << ran.dump();
    EXPECT_EQ(ran["exit_code"], 0) << ran.dump();
    EXPECT_TRUE(has_output(ran["output"], "hello")) << ran.dump();
    EXPECT_TRUE(has_output(ran["output"], "world")) << ran.dump();

    const json launched = call("launch", {{"package", name}, {"file", "wait.launch.py"}, {"watch", 0}});
    const std::string id = launched["id"];
    ASSERT_TRUE(wait_for(
        [this, &id] { return has_output(call("list_processes", {{"id", id}})["output"], "ready"); },
        60s))
        << call("list_processes", {{"id", id}}).dump();
    EXPECT_EQ(call("list_processes", {{"id", id}})["status"], "running");
    const json all = call("list_processes")["processes"];
    ASSERT_EQ(all.size(), 2U);
    EXPECT_EQ(all[0]["id"], ran["id"]);
    EXPECT_EQ(all[1]["file"], "wait.launch.py");

    const json stopped = call("stop_process", {{"id", id}});
    EXPECT_EQ(stopped["status"], "exited") << stopped.dump();
#ifndef _WIN32
    EXPECT_EQ(stopped["stopped_by"], "interrupt") << stopped.dump();
#endif
    EXPECT_FALSE(stopped.contains("note")) << stopped.dump();
    EXPECT_EQ(call("stop_process", {{"id", id}})["note"], "It had already exited.");

    EXPECT_NE(call_error("launch", {{"package", name},
                                    {"file", "wait.launch.py"},
                                    {"arguments", {{"--launch-prefix", "gdb"}}}})
                  .find("is not a launch argument name"),
              std::string::npos);
    EXPECT_NE(call_error("launch", {{"package", name}, {"file", "missing.launch.py"}})
                  .find("has no file named missing.launch.py"),
              std::string::npos);
    EXPECT_NE(
        call_error("run", {{"package", name}, {"executable", "nope"}}).find("has no executable nope"),
        std::string::npos);
    EXPECT_NE(
        call_error("run", {{"package", "no_such_pkg"}, {"executable", "x"}}).find("is not installed"),
        std::string::npos);
    EXPECT_NE(call_error("stop_process", {{"id", "p99"}}).find("There is no started program p99"),
              std::string::npos);
}

TEST_F(ServerTest, AllowLimitsWhatStarts) {
    const FakePackage package;
    connect({"--allow-launch", "--allow=/commands"});
    const std::string name = FakePackage::g_NAME;
    EXPECT_NE(call_error("launch", {{"package", name}, {"file", "wait.launch.py"}})
                  .find("may not launch /mcp_ros2_test_pkg"),
              std::string::npos);
    EXPECT_NE(call_error("run", {{"package", name}, {"executable", FakePackage::executable()}})
                  .find("may not run /mcp_ros2_test_pkg"),
              std::string::npos);
    // Listing is not limited.
    EXPECT_EQ(call("list_launchables", {{"package", name}})["launch_files"], json({"wait.launch.py"}));
}

TEST(HttpsServerTest, ServesHttpsToClientsWithTheToken) {
    const std::uint16_t port = free_port();
    const auto dir = std::filesystem::temp_directory_path() / ("mcp_ros2_tls_" + std::to_string(port));
    std::filesystem::create_directories(dir);
    const std::string cert = (dir / "cert.pem").string();
    const std::string key = (dir / "key.pem").string();
    const std::string make_cert =
        "openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes -days 1 -subj "
        "/CN=localhost "
        "-addext subjectAltName=IP:127.0.0.1,DNS:localhost -keyout \"" +
        key + "\" -out \"" + cert + "\"";
    ASSERT_EQ(std::system(make_cert.c_str()), 0) << make_cert;

    const Child server({MCP_ROS2_BINARY, "--transport=http", "--port=" + std::to_string(port),
                        "--token=s3cret", "--tls-cert=" + cert, "--tls-key=" + key});
    const auto client_with = [&](const std::string& token) {
        mcp::HttpEndpointOptions http;
        http.configure = [cert, token](mcp::HttpClientTransport& transport) {
            mcp::TlsClientOptions tls;
            tls.use_system_roots = false;
            tls.ca_files = {cert};
            transport.set_tls(tls);
            transport.set_bearer_token_provider([token] { return token; });
        };
        return std::make_unique<mcp::Client>(
            mcp::Endpoint::http("https://127.0.0.1:" + std::to_string(port) + "/mcp", std::move(http)));
    };

    std::unique_ptr<mcp::Client> client;
    ASSERT_TRUE(wait_for([&] {
        try {
            auto attempt = client_with("s3cret");
            attempt->sync().connect("mcp-ros2-test", "1.0.0");
            client = std::move(attempt);
            return true;
        } catch (const std::exception&) {
            return false;
        }
    })) << "the HTTPS server did not come up";
    const mcp::CallToolResult result = client->sync().call_tool("list_nodes", json::object());
    EXPECT_FALSE(result.isError.value_or(false)) << mcp::result_text(result);
    client.reset();

    EXPECT_ANY_THROW(client_with("wrong")->sync().connect("mcp-ros2-test", "1.0.0"));
    std::filesystem::remove_all(dir);
}

#if defined(__linux__) || defined(_WIN32)
/// Whether the process @p pid runs; one that ended but was not reaped yet does not.
bool running(long pid) {
#ifdef _WIN32
    HANDLE process = OpenProcess(SYNCHRONIZE, FALSE, static_cast<DWORD>(pid));
    if (process == nullptr) {
        return false;
    }
    const bool alive = WaitForSingleObject(process, 0) == WAIT_TIMEOUT;
    CloseHandle(process);
    return alive;
#else
    std::ifstream stat("/proc/" + std::to_string(pid) + "/stat");
    std::string line;
    if (!std::getline(stat, line)) {
        return false;
    }
    const std::size_t name_end = line.rfind(')');
    return name_end != std::string::npos && name_end + 2 < line.size() && line[name_end + 2] != 'Z';
#endif
}

TEST(ServerExitTest, StopsWhatRunStartedWhenKilled) {
    const FakePackage package;
    const std::uint16_t port = free_port();
    Child server(
        {MCP_ROS2_BINARY, "--transport=http", "--port=" + std::to_string(port), "--allow-launch"});
    std::unique_ptr<mcp::Client> client;
    ASSERT_TRUE(wait_for([&] {
        try {
            auto attempt = std::make_unique<mcp::Client>(
                mcp::Endpoint::http("http://127.0.0.1:" + std::to_string(port) + "/mcp"));
            attempt->sync().connect("mcp-ros2-test", "1.0.0");
            client = std::move(attempt);
            return true;
        } catch (const std::exception&) {
            return false;
        }
    })) << "the server did not come up";
    const mcp::CallToolResult result =
        client->sync().call_tool("run", {{"package", FakePackage::g_NAME},
                                         {"executable", FakePackage::executable()},
                                         {"arguments", {"wait"}},
                                         {"watch", 0}});
    ASSERT_FALSE(result.isError.value_or(false)) << mcp::result_text(result);
    const json started = result.structuredContent.value_or(json::object());
    const long pid = started.value("pid", 0L);
    ASSERT_GT(pid, 0) << started.dump();
    // The server is killed only once the program runs and has printed ready.
    const auto output = [&client, &started] {
        return client->sync()
            .call_tool("list_processes", {{"id", started.at("id")}})
            .structuredContent.value_or(json::object())
            .value("output", json::array());
    };
    ASSERT_TRUE(wait_for([&] { return has_output(output(), "ready"); })) << output().dump();
    ASSERT_TRUE(running(pid));
    client.reset();

    server.kill();
    EXPECT_TRUE(wait_for([pid] { return !running(pid); })) << "the program outlived the server";
}
#endif

}  // namespace
