#pragma once

// Checks of a ROS graph and its transforms, as the doctor tool runs them, and the graph as a
// Mermaid flowchart.

#include <nlohmann/json.hpp>
#include <rclcpp/qos.hpp>

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mcp_ros2 {

/// A publisher or subscription of a topic.
struct Endpoint {
    std::string node;  ///< Fully qualified; empty while discovery has not named it yet.
    rclcpp::QoS qos;
};

/// The types, publishers and subscriptions of a topic.
struct TopicUse {
    std::vector<std::string> types;
    std::vector<Endpoint> publishers;
    std::vector<Endpoint> subscriptions;
};

/// What a node publishes, subscribes to, offers and uses, by name, with the types.
struct NodeUse {
    std::map<std::string, std::vector<std::string>> publishers;
    std::map<std::string, std::vector<std::string>> subscriptions;
    std::map<std::string, std::vector<std::string>> services;
    std::map<std::string, std::vector<std::string>> clients;
    std::map<std::string, std::vector<std::string>> action_servers;
    std::map<std::string, std::vector<std::string>> action_clients;
};

/// The ROS graph at one moment, without the server's own node.
struct Graph {
    /// Fully qualified node names as discovery reports them, sorted; a name that appears twice
    /// belongs to two nodes.
    std::vector<std::string> node_names;
    std::map<std::string, NodeUse> nodes;
    std::map<std::string, TopicUse> topics;
};

/// The services that some node of @p graph offers. The graph's own service list is no guide: DDS
/// also lists services that only have clients.
std::set<std::string> offered_services(const Graph& graph);

/// Whether a segment of @p name starts with an underscore. Such names are hidden by convention;
/// the topics and services that implement actions use them.
bool is_hidden(const std::string& name);

/// Whether @p types are those of the standard per-node parameter and type description services.
bool is_node_service(const std::vector<std::string>& types);

/// Something a check found.
struct Problem {
    std::string severity;  ///< "error", "warning" or "info".
    std::string check;     ///< What found it, such as "qos" or "tf".
    std::string message;
};

nlohmann::json problem_json(const Problem& problem);

/// Problems in @p graph: nodes that share a name, topics used with several types, publishers and
/// subscriptions whose QoS keeps them apart, and service and action clients without a server; and,
/// as information, subscriptions to topics nobody publishes, which inputs such as /cmd_vel are
/// while nothing drives the robot.
std::vector<Problem> graph_problems(const Graph& graph);

/// What graph_mermaid draws.
struct GraphView {
    std::string space;      ///< Only the nodes in this namespace, such as /robot1, when set.
    std::string node;       ///< Only this node and the nodes it talks to, when set.
    bool hidden = false;    ///< Also hidden topics, /rosout and /parameter_events.
    bool services = false;  ///< Also services, from their clients to their servers.
};

/// @p graph as a Mermaid flowchart: nodes, the topics from their publishers to their
/// subscribers, and with GraphView::services the services from their clients to their servers.
/// Throws std::invalid_argument for an unknown GraphView::node, and when there is too much to
/// draw.
std::string graph_mermaid(const Graph& graph, const GraphView& view);

/// A frame of the TF tree, as tf2 describes it.
struct Frame {
    std::string parent;
    double rate = 0;              ///< Transforms per second in tf2's buffer.
    double newest = 0;            ///< The stamp of the newest transform in seconds; 0 when static.
    std::optional<double> delay;  ///< Seconds from the newest transform to the time asked about.
};

/// The frames that tf2's allFramesAsYAML() text describes, by name. Frames without a parent of
/// their own, the roots, appear only as parents.
std::map<std::string, Frame> parse_frames(const std::string& yaml);

/// The TF tree of @p frames: each frame with its parent and, unless it is static, its rate and
/// age; the roots; and the tree as indented text. Adds to @p problems the separate trees and the
/// transforms that stopped coming.
nlohmann::json tf_tree_json(const std::map<std::string, Frame>& frames, std::vector<Problem>& problems);

/// The name of a diagnostic_msgs/msg/DiagnosticStatus level: ok, warn, error or stale.
std::string diagnostic_level_name(std::uint8_t level);

}  // namespace mcp_ros2
