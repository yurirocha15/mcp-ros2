#include "diagnosis.hpp"

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <functional>
#include <set>
#include <sstream>
#include <tuple>

namespace mcp_ros2 {

using nlohmann::json;

namespace {

/// Above this many nodes, topics and services together, graph_mermaid asks for a filter.
constexpr std::size_t g_MAX_DRAWN = 300;
/// A transform counts as old after this many of its periods, and at least this many seconds.
constexpr double g_STALE_PERIODS = 5;
constexpr double g_STALE_SECONDS = 1;
/// A delay beyond this means the stamps come from another clock, such as simulation time.
constexpr double g_SAME_CLOCK_SECONDS = 3600;

/// Topics every node uses for its logs and parameter events.
bool is_infrastructure(const std::string& topic) {
    return topic == "/rosout" || topic == "/parameter_events";
}

/// @p items as "a, b and c", at most @p shown of them, with how many more there are.
std::string listed(const std::vector<std::string>& items, std::size_t shown = 10) {
    const std::size_t count = std::min(items.size(), shown);
    std::string out;
    for (std::size_t i = 0; i < count; ++i) {
        if (i > 0) {
            out += i + 1 == items.size() ? " and " : ", ";
        }
        out += items[i];
    }
    if (items.size() > shown) {
        out += " and " + std::to_string(items.size() - shown) + " more";
    }
    return out;
}

std::string endpoint_name(const Endpoint& endpoint) {
    return endpoint.node.empty() ? std::string("a node not discovered yet") : endpoint.node;
}

/// @p value with @p digits digits after the point.
std::string fixed_text(double value, int digits) {
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(digits);
    out << value;
    return out.str();
}

double parse_number(std::string_view text) {
    double value = 0;
    const auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
    return ec == std::errc() ? value : 0;
}

/// Whether two nodes talk: one publishes what the other subscribes to, or, with @p services, one
/// calls a service the other offers. @p shown says which topics count.
bool talk(const NodeUse& a, const NodeUse& b, bool services,
          const std::function<bool(const std::string&)>& shown) {
    const auto meet = [&shown](const auto& from, const auto& to) {
        return std::any_of(from.begin(), from.end(), [&](const auto& entry) {
            return shown(entry.first) && to.contains(entry.first);
        });
    };
    return meet(a.publishers, b.subscriptions) || meet(a.subscriptions, b.publishers) ||
           (services && (meet(a.clients, b.services) || meet(a.services, b.clients)));
}

}  // namespace

bool is_hidden(const std::string& name) {
    return name.starts_with("_") || name.find("/_") != std::string::npos;
}

bool is_node_service(const std::vector<std::string>& types) {
    return !types.empty() && std::all_of(types.begin(), types.end(), [](const std::string& type) {
        return type.starts_with("rcl_interfaces/srv/") ||
               type.starts_with("type_description_interfaces/srv/");
    });
}

std::set<std::string> offered_services(const Graph& graph) {
    std::set<std::string> out;
    for (const auto& [node, use] : graph.nodes) {
        for (const auto& [service, types] : use.services) {
            out.insert(service);
        }
    }
    return out;
}

json problem_json(const Problem& problem) {
    return json{{"severity", problem.severity}, {"check", problem.check}, {"message", problem.message}};
}

std::vector<Problem> graph_problems(const Graph& graph) {
    std::vector<Problem> out;

    std::map<std::string, std::size_t> named;
    for (const auto& name : graph.node_names) {
        ++named[name];
    }
    for (const auto& [name, count] : named) {
        if (count > 1) {
            out.push_back({"error", "node_names",
                           std::to_string(count) + " nodes are named " + name +
                               ". ROS 2 cannot tell them apart: their parameters, services and logs "
                               "mix. Give each a name of its own."});
        }
    }

    for (const auto& [topic, use] : graph.topics) {
        if (is_hidden(topic) || is_infrastructure(topic)) {
            continue;
        }
        if (use.types.size() > 1) {
            out.push_back({"error", "topic_types",
                           topic + " is used with several types (" + listed(use.types) +
                               "); nodes that use different types do not hear each other."});
        }
        std::set<std::tuple<std::string, std::string, std::string>> reported;
        for (const auto& publisher : use.publishers) {
            for (const auto& subscription : use.subscriptions) {
                // The middleware in use answers: Zenoh, unlike DDS, delivers best-effort messages
                // to reliable subscriptions. A warning only means that a policy is unknown or left
                // to the system default.
                const auto result = rclcpp::qos_check_compatible(publisher.qos, subscription.qos);
                if (result.compatibility != rclcpp::QoSCompatibility::Error ||
                    !reported.emplace(publisher.node, subscription.node, result.reason).second) {
                    continue;
                }
                out.push_back({"error", "qos",
                               "On " + topic + ", " + endpoint_name(subscription) + " does not hear " +
                                   endpoint_name(publisher) + ": " + result.reason});
            }
        }
        if (use.publishers.empty() && !use.subscriptions.empty()) {
            std::set<std::string> nodes;
            for (const auto& subscription : use.subscriptions) {
                nodes.insert(endpoint_name(subscription));
            }
            out.push_back({"info", "unpublished",
                           listed({nodes.begin(), nodes.end()}) +
                               (nodes.size() == 1 ? " subscribes" : " subscribe") + " to " + topic +
                               ", which no node publishes."});
        }
    }

    const std::set<std::string> services = offered_services(graph);
    std::set<std::string> action_servers;
    for (const auto& [node, use] : graph.nodes) {
        for (const auto& [action, types] : use.action_servers) {
            action_servers.insert(action);
        }
    }
    for (const auto& [node, use] : graph.nodes) {
        for (const auto& [service, types] : use.clients) {
            if (!is_hidden(service) && !is_node_service(types) && !services.contains(service)) {
                out.push_back({"warning", "services",
                               node + " uses the service " + service + ", which no node offers."});
            }
        }
        for (const auto& [action, types] : use.action_clients) {
            if (!action_servers.contains(action)) {
                out.push_back(
                    {"warning", "actions",
                     node + " sends goals to the action " + action + ", which no node serves."});
            }
        }
    }
    return out;
}

std::string graph_mermaid(const Graph& graph, const GraphView& view) {
    const auto shown_topic = [&view](const std::string& topic) {
        return view.hidden || (!is_hidden(topic) && !is_infrastructure(topic));
    };

    std::set<std::string> nodes;
    const NodeUse* center = nullptr;
    if (!view.node.empty()) {
        const auto found = graph.nodes.find(view.node);
        if (found == graph.nodes.end()) {
            throw std::invalid_argument("There is no node " + view.node +
                                        " in the graph; list_nodes shows the running nodes");
        }
        center = &found->second;
        for (const auto& [name, use] : graph.nodes) {
            if (name == view.node || talk(*center, use, view.services, shown_topic)) {
                nodes.insert(name);
            }
        }
    } else {
        const std::string prefix = view.space == "/" ? "/" : view.space + "/";
        for (const auto& [name, use] : graph.nodes) {
            if (view.space.empty() || name.starts_with(prefix)) {
                nodes.insert(name);
            }
        }
    }

    // The topics and services of the chosen nodes; for one node, only the ones it uses itself.
    std::set<std::string> topics;
    std::set<std::string> services;
    const auto collect = [&](const NodeUse& use) {
        for (const auto* names : {&use.publishers, &use.subscriptions}) {
            for (const auto& [topic, types] : *names) {
                if (shown_topic(topic)) {
                    topics.insert(topic);
                }
            }
        }
        if (view.services) {
            for (const auto* names : {&use.services, &use.clients}) {
                for (const auto& [service, types] : *names) {
                    if (view.hidden || (!is_hidden(service) && !is_node_service(types))) {
                        services.insert(service);
                    }
                }
            }
        }
    };
    if (center != nullptr) {
        collect(*center);
    } else {
        for (const auto& name : nodes) {
            collect(graph.nodes.at(name));
        }
    }
    const std::size_t drawn = nodes.size() + topics.size() + services.size();
    if (drawn > g_MAX_DRAWN) {
        throw std::invalid_argument("That is " + std::to_string(nodes.size()) + " nodes, " +
                                    std::to_string(topics.size()) + " topics and " +
                                    std::to_string(services.size()) +
                                    " services, too many to draw; give a " + "namespace or a node");
    }

    // Each edge names both ends, so that it reads without looking up ids; what has no edge is
    // listed after the edges.
    std::map<std::string, std::string> shapes;
    std::size_t count = 0;
    for (const auto& name : nodes) {
        shapes["node " + name] = "n" + std::to_string(count++) + "([\"" + name + "\"])";
    }
    count = 0;
    for (const auto& topic : topics) {
        shapes["topic " + topic] = "t" + std::to_string(count++) + "[\"" + topic + "\"]";
    }
    count = 0;
    for (const auto& service : services) {
        shapes["service " + service] = "s" + std::to_string(count++) + "{{\"" + service + "\"}}";
    }
    std::ostringstream out;
    out << "flowchart LR\n";
    std::set<std::string> joined_up;
    const auto edge = [&](const std::string& from, const char* arrow, const std::string& to) {
        out << "  " << shapes.at(from) << arrow << shapes.at(to) << "\n";
        joined_up.insert(from);
        joined_up.insert(to);
    };
    for (const auto& name : nodes) {
        const NodeUse& use = graph.nodes.at(name);
        const std::string node = "node " + name;
        for (const auto& [topic, types] : use.publishers) {
            if (topics.contains(topic)) {
                edge(node, " --> ", "topic " + topic);
            }
        }
        for (const auto& [topic, types] : use.subscriptions) {
            if (topics.contains(topic)) {
                edge("topic " + topic, " --> ", node);
            }
        }
        for (const auto& [service, types] : use.clients) {
            if (services.contains(service)) {
                edge(node, " -.-> ", "service " + service);
            }
        }
        for (const auto& [service, types] : use.services) {
            if (services.contains(service)) {
                edge("service " + service, " -.-> ", node);
            }
        }
    }
    for (const auto& [key, shape] : shapes) {
        if (!joined_up.contains(key)) {
            out << "  " << shape << "\n";
        }
    }
    return out.str();
}

std::map<std::string, Frame> parse_frames(const std::string& yaml) {
    std::map<std::string, Frame> out;
    std::istringstream lines(yaml);
    Frame* current = nullptr;
    for (std::string line; std::getline(lines, line);) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) {
            line.pop_back();
        }
        if (line.empty() || line == "[]") {
            continue;
        }
        if (line.front() != ' ') {
            // "frame:", which starts the keys of a frame.
            current = line.back() == ':' ? &out[line.substr(0, line.size() - 1)] : nullptr;
            continue;
        }
        const std::size_t start = line.find_first_not_of(' ');
        const std::size_t colon = line.find(':', start);
        if (current == nullptr || colon == std::string::npos) {
            continue;
        }
        const std::string key = line.substr(start, colon - start);
        std::string value = line.substr(colon + 1);
        value.erase(0, value.find_first_not_of(' '));
        if (value.size() >= 2 && value.front() == '\'' && value.back() == '\'') {
            value = value.substr(1, value.size() - 2);
        }
        if (key == "parent") {
            current->parent = value;
        } else if (key == "rate") {
            current->rate = parse_number(value);
        } else if (key == "most_recent_transform") {
            current->newest = parse_number(value);
        } else if (key == "transform_delay") {
            current->delay = parse_number(value);
        }
    }
    return out;
}

json tf_tree_json(const std::map<std::string, Frame>& frames, std::vector<Problem>& problems) {
    std::map<std::string, std::vector<std::string>> children;
    std::set<std::string> roots;
    double newest = 0;
    for (const auto& [name, frame] : frames) {
        children[frame.parent].push_back(name);
        if (!frames.contains(frame.parent)) {
            roots.insert(frame.parent);
        }
        newest = std::max(newest, frame.newest);
    }

    json list = json::array();
    std::map<std::string, std::string> labels;
    for (const auto& [name, frame] : frames) {
        json entry{{"frame", name}, {"parent", frame.parent}};
        const bool is_static = frame.newest == 0;
        entry["static"] = is_static;
        std::string label = name;
        if (is_static) {
            label += " (static)";
        } else {
            entry["rate_hz"] = std::round(frame.rate * 10) / 10;
            // The age, when the stamps and this server share a clock; else how far the frame lags
            // the newest transform.
            const bool same_clock =
                frame.delay && *frame.delay > -g_STALE_SECONDS && *frame.delay < g_SAME_CLOCK_SECONDS;
            const double age = same_clock ? std::max(0.0, *frame.delay) : newest - frame.newest;
            if (same_clock) {
                entry["age_seconds"] = std::round(age * 1000) / 1000;
            }
            label += " (" + fixed_text(frame.rate, 1) + " Hz)";
            const double limit =
                std::max(g_STALE_SECONDS, frame.rate > 0 ? g_STALE_PERIODS / frame.rate : 0.0);
            if (age > limit) {
                problems.push_back(
                    {"warning", "tf",
                     "The newest transform from " + frame.parent + " to " + name + " is " +
                         fixed_text(age, 1) +
                         (same_clock ? " s old" : " s older than the newest of the others") +
                         "; whatever publishes it may have stopped."});
                label += " stale";
            }
        }
        labels[name] = label;
        list.push_back(std::move(entry));
    }

    std::string tree;
    std::set<std::string> visited;
    const std::function<void(const std::string&, std::size_t)> walk = [&](const std::string& name,
                                                                          std::size_t depth) {
        if (!visited.insert(name).second) {
            return;
        }
        tree += std::string(depth * 2, ' ') + (labels.contains(name) ? labels[name] : name) + "\n";
        if (const auto found = children.find(name); found != children.end()) {
            auto sorted = found->second;
            std::sort(sorted.begin(), sorted.end());
            for (const auto& child : sorted) {
                walk(child, depth + 1);
            }
        }
    };
    for (const auto& root : roots) {
        walk(root, 0);
    }
    if (roots.size() > 1) {
        problems.push_back({"warning", "tf",
                            "The frames form " + std::to_string(roots.size()) +
                                " separate trees, under " + listed({roots.begin(), roots.end()}) +
                                "; lookup_transform cannot relate frames of different trees."});
    }
    return json{{"frames", std::move(list)}, {"roots", json(roots)}, {"tree", tree}};
}

std::string diagnostic_level_name(std::uint8_t level) {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    if (level == Status::OK) {
        return "ok";
    }
    if (level == Status::WARN) {
        return "warn";
    }
    if (level == Status::STALE) {
        return "stale";
    }
    // Status::ERROR, which this file does not name: windows.h defines ERROR as a macro.
    return "error";
}

}  // namespace mcp_ros2
