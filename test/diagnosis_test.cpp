#include "diagnosis.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <string>
#include <vector>

namespace {

using mcp_ros2::Endpoint;
using mcp_ros2::Graph;
using mcp_ros2::Problem;
using nlohmann::json;

rclcpp::QoS reliable() { return rclcpp::QoS(10).reliable(); }
rclcpp::QoS best_effort() { return rclcpp::QoS(10).best_effort(); }

/// The messages of the problems that @p check found, with their severities.
std::vector<std::string> found(const std::vector<Problem>& problems, const std::string& check) {
    std::vector<std::string> out;
    for (const auto& problem : problems) {
        if (problem.check == check) {
            out.push_back(problem.severity + ": " + problem.message);
        }
    }
    return out;
}

bool mentions(const std::vector<std::string>& messages, const std::string& text) {
    return std::any_of(messages.begin(), messages.end(), [&text](const std::string& message) {
        return message.find(text) != std::string::npos;
    });
}

/// A camera whose best-effort images a reliable planner cannot hear, a planner waiting for
/// odometry, a service and an action, and a driver in /robot that publishes a topic with two types.
Graph sample_graph() {
    Graph graph;
    graph.node_names = {"/camera", "/planner", "/planner", "/robot/driver"};
    graph.nodes["/camera"].publishers["/image"] = {"sensor_msgs/msg/Image"};
    graph.nodes["/camera"].publishers["/rosout"] = {"rcl_interfaces/msg/Log"};
    graph.nodes["/planner"].subscriptions["/image"] = {"sensor_msgs/msg/Image"};
    graph.nodes["/planner"].subscriptions["/odom"] = {"nav_msgs/msg/Odometry"};
    graph.nodes["/planner"].clients["/plan"] = {"nav_msgs/srv/GetPlan"};
    graph.nodes["/planner"].clients["/gone/get_parameters"] = {"rcl_interfaces/srv/GetParameters"};
    graph.nodes["/planner"].clients["/robot/reset"] = {"std_srvs/srv/Trigger"};
    graph.nodes["/planner"].action_clients["/navigate"] = {"nav2_msgs/action/NavigateToPose"};
    graph.nodes["/planner"].action_clients["/robot/move"] = {"example_interfaces/action/Fibonacci"};
    graph.nodes["/robot/driver"].publishers["/robot/status"] = {"std_msgs/msg/String"};
    graph.nodes["/robot/driver"].services["/robot/reset"] = {"std_srvs/srv/Trigger"};
    graph.nodes["/robot/driver"].action_servers["/robot/move"] = {
        "example_interfaces/action/Fibonacci"};
    graph.topics.emplace("/image", mcp_ros2::TopicUse{{"sensor_msgs/msg/Image"},
                                                      {Endpoint{"/camera", best_effort()}},
                                                      {Endpoint{"/planner", reliable()}}});
    graph.topics.emplace(
        "/odom", mcp_ros2::TopicUse{{"nav_msgs/msg/Odometry"}, {}, {Endpoint{"/planner", reliable()}}});
    graph.topics.emplace("/robot/status",
                         mcp_ros2::TopicUse{{"std_msgs/msg/String", "std_msgs/msg/Int32"},
                                            {Endpoint{"/robot/driver", reliable()}},
                                            {}});
    graph.topics.emplace(
        "/rosout",
        mcp_ros2::TopicUse{{"rcl_interfaces/msg/Log"}, {Endpoint{"/camera", reliable()}}, {}});
    return graph;
}

TEST(GraphProblemsTest, FindsWhatKeepsNodesApart) {
    const auto problems = mcp_ros2::graph_problems(sample_graph());
    EXPECT_TRUE(mentions(found(problems, "node_names"), "error: 2 nodes are named /planner"));
    EXPECT_EQ(found(problems, "qos").size(), 1U);
    EXPECT_TRUE(mentions(found(problems, "qos"), "error: On /image, /planner does not hear /camera"));
    EXPECT_TRUE(
        mentions(found(problems, "topic_types"), "error: /robot/status is used with several types"));
    // An input that nothing drives is normal, so it is only information.
    EXPECT_EQ(found(problems, "unpublished"),
              std::vector<std::string>{"info: /planner subscribes to /odom, which no node publishes."});
    // /robot/reset is offered by /robot/driver.
    EXPECT_EQ(
        found(problems, "services"),
        std::vector<std::string>{"warning: /planner uses the service /plan, which no node offers."});
    EXPECT_EQ(mcp_ros2::offered_services(sample_graph()), std::set<std::string>{"/robot/reset"});
    EXPECT_EQ(found(problems, "actions"),
              std::vector<std::string>{
                  "warning: /planner sends goals to the action /navigate, which no node serves."});

    Graph healthy;
    healthy.node_names = {"/talker", "/listener"};
    healthy.topics.emplace("/chatter", mcp_ros2::TopicUse{{"std_msgs/msg/String"},
                                                          {Endpoint{"/talker", reliable()}},
                                                          {Endpoint{"/listener", best_effort()}}});
    EXPECT_TRUE(mcp_ros2::graph_problems(healthy).empty());
}

TEST(GraphMermaidTest, DrawsNodesTopicsAndServices) {
    const auto has = [](const std::string& chart, const std::string& text) {
        return chart.find(text) != std::string::npos;
    };
    const std::string chart = mcp_ros2::graph_mermaid(sample_graph(), {});
    EXPECT_EQ(chart.rfind("flowchart LR\n", 0), 0U) << chart;
    // Nodes, sorted, are n0 /camera, n1 /planner and n2 /robot/driver; topics t0 /image, t1 /odom
    // and t2 /robot/status. Every edge names both ends.
    EXPECT_TRUE(has(chart, "  n0([\"/camera\"]) --> t0[\"/image\"]\n")) << chart;
    EXPECT_TRUE(has(chart, "  t0[\"/image\"] --> n1([\"/planner\"])\n")) << chart;
    EXPECT_TRUE(has(chart, "  n2([\"/robot/driver\"]) --> t2[\"/robot/status\"]\n")) << chart;
    EXPECT_FALSE(has(chart, "/rosout")) << chart;
    EXPECT_FALSE(has(chart, "-.->")) << chart;

    mcp_ros2::GraphView view;
    view.space = "/robot";
    const std::string robot = mcp_ros2::graph_mermaid(sample_graph(), view);
    EXPECT_TRUE(has(robot, "/robot/status")) << robot;
    EXPECT_FALSE(has(robot, "/camera")) << robot;

    view = {};
    view.node = "/planner";
    view.services = true;
    const std::string planner = mcp_ros2::graph_mermaid(sample_graph(), view);
    // The camera sends it images and the driver serves its calls; the parameter client stays out.
    EXPECT_TRUE(has(planner, "/camera")) << planner;
    EXPECT_TRUE(has(planner, "{{\"/robot/reset\"}} -.-> n2([\"/robot/driver\"])\n")) << planner;
    EXPECT_TRUE(has(planner, "n1([\"/planner\"]) -.-> s")) << planner;
    EXPECT_FALSE(has(planner, "/robot/status")) << planner;
    EXPECT_FALSE(has(planner, "get_parameters")) << planner;

    view = {};
    view.hidden = true;
    EXPECT_TRUE(has(mcp_ros2::graph_mermaid(sample_graph(), view), "/rosout"));

    // What has no edge is listed on its own.
    Graph alone;
    alone.node_names = {"/alone"};
    alone.nodes["/alone"];
    EXPECT_EQ(mcp_ros2::graph_mermaid(alone, {}), "flowchart LR\n  n0([\"/alone\"])\n");

    view = {};
    view.node = "/nobody";
    EXPECT_THROW(mcp_ros2::graph_mermaid(sample_graph(), view), std::invalid_argument);
}

TEST(TfTreeTest, ReadsTf2FramesAndFindsProblems) {
    // As tf2's allFramesAsYAML() writes them: a static frame, a moving one, and a moving one in a
    // tree of its own whose newest transform is 10 s old.
    const std::string yaml =
        "base_link: \n  parent: 'map'\n  broadcaster: 'Authority undetectable'\n  rate: 10000.000\n"
        "  most_recent_transform: 0.000000\n  oldest_transform: 0.000000\n"
        "  transform_delay: 1000.000000\n  buffer_length: 0.000\n"
        "arm: \n  parent: 'base_link'\n  broadcaster: 'Authority undetectable'\n  rate: 20.000\n"
        "  most_recent_transform: 1000.000000\n  oldest_transform: 995.000000\n"
        "  transform_delay: 0.050000\n  buffer_length: 5.000\n"
        "drift: \n  parent: 'odom'\n  broadcaster: 'Authority undetectable'\n  rate: 20.000\n"
        "  most_recent_transform: 990.000000\n  oldest_transform: 985.000000\n"
        "  transform_delay: 10.050000\n  buffer_length: 5.000\n";
    const auto frames = mcp_ros2::parse_frames(yaml);
    ASSERT_EQ(frames.size(), 3U);
    EXPECT_EQ(frames.at("arm").parent, "base_link");
    EXPECT_DOUBLE_EQ(frames.at("arm").rate, 20.0);
    EXPECT_DOUBLE_EQ(frames.at("base_link").newest, 0.0);
    ASSERT_TRUE(frames.at("drift").delay.has_value());
    EXPECT_DOUBLE_EQ(*frames.at("drift").delay, 10.05);

    std::vector<Problem> problems;
    const json tree = mcp_ros2::tf_tree_json(frames, problems);
    EXPECT_EQ(tree["roots"], json({"map", "odom"}));
    EXPECT_EQ(tree["tree"],
              "map\n  base_link (static)\n    arm (20.0 Hz)\nodom\n  drift (20.0 Hz) stale\n");
    EXPECT_EQ(tree["frames"][1], json({{"frame", "base_link"}, {"parent", "map"}, {"static", true}}));
    EXPECT_EQ(tree["frames"][0]["rate_hz"], 20.0);
    EXPECT_EQ(tree["frames"][0]["age_seconds"], 0.05);
    const auto messages = found(problems, "tf");
    ASSERT_EQ(messages.size(), 2U);
    EXPECT_TRUE(mentions(messages, "from odom to drift is 10.")) << messages[0];
    EXPECT_TRUE(mentions(messages, "2 separate trees, under map and odom")) << messages[1];

    // Stamps from another clock, such as simulation time, are compared with each other instead.
    std::map<std::string, mcp_ros2::Frame> simulated{{"a", {"world", 50, 200, 1e9}},
                                                     {"b", {"world", 50, 100, 1e9}}};
    std::vector<Problem> lagging;
    const json simulated_tree = mcp_ros2::tf_tree_json(simulated, lagging);
    EXPECT_FALSE(simulated_tree["frames"][0].contains("age_seconds"));
    ASSERT_EQ(lagging.size(), 1U);
    EXPECT_NE(lagging[0].message.find("from world to b is 100.0 s older than the newest"),
              std::string::npos)
        << lagging[0].message;

    EXPECT_TRUE(mcp_ros2::parse_frames("[]").empty());
}

TEST(DiagnosticsTest, NamesLevels) {
    EXPECT_EQ(mcp_ros2::diagnostic_level_name(0), "ok");
    EXPECT_EQ(mcp_ros2::diagnostic_level_name(1), "warn");
    EXPECT_EQ(mcp_ros2::diagnostic_level_name(2), "error");
    EXPECT_EQ(mcp_ros2::diagnostic_level_name(3), "stale");
}

}  // namespace
