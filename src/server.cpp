#include "server.hpp"

#include "access.hpp"
#include "diagnosis.hpp"
#include "image.hpp"
#include "packages.hpp"
#include "processes.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>
#include <lifecycle_msgs/srv/get_available_transitions.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>

#include <boost/asio/steady_timer.hpp>
#include <boost/asio/this_coro.hpp>
#include <boost/asio/use_awaitable.hpp>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <filesystem>
#include <iostream>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

// On Windows, the headers above bring in windows.h, whose ERROR macro hides the /rosout level
// rcl_interfaces::msg::Log::ERROR. This file uses no Windows API.
#ifdef ERROR
#undef ERROR
#endif

namespace mcp_ros2 {

namespace {

using nlohmann::json;
using Clock = std::chrono::steady_clock;

constexpr auto g_POLL_INTERVAL = std::chrono::milliseconds(20);
constexpr auto g_CLOSE_WAIT = std::chrono::seconds(5);
constexpr std::size_t g_MAX_GOALS = 100;
constexpr std::size_t g_HZ_SAMPLES = 200000;
constexpr std::size_t g_PROGRESS_TEXT = 200;
constexpr std::size_t g_MAX_ECHO_TOPICS = 20;
/// At most this many started programs run at once; at most g_KEPT_PROCESSES are listed.
constexpr std::size_t g_MAX_RUNNING = 16;
constexpr std::size_t g_KEPT_PROCESSES = 32;
/// Above this many names, list_launchables without a filter returns counts per package.
constexpr std::size_t g_LAUNCHABLES_SHOWN = 300;
constexpr std::size_t g_INTERFACES_SHOWN = 500;
/// doctor reports the errors logged in this many last seconds.
constexpr double g_LOG_CHECK_SECONDS = 300;
/// The longest description of an action that --confirm shows the user.
constexpr std::size_t g_CONFIRM_TEXT = 2000;
/// The most completion values MCP lets a server return at once.
constexpr std::size_t g_MAX_COMPLETIONS = 100;
/// The type of a bag recorder's stop service.
constexpr const char* g_RECORDER_STOP_TYPE = "rosbag2_interfaces/srv/Stop";
/// How long shutdown waits for recorders to finish their bags. MCP clients end a server that does
/// not exit soon after its input closes; the C++ SDK's client waits 2 s.
constexpr auto g_RECORDER_STOP_WAIT = std::chrono::seconds(2);

const std::string g_GRAPH_URI = "ros://graph";
const std::string g_TOPIC_URI = "ros://topic";

// Schemas.

/// A number or integer property between @p minimum and @p maximum.
json bounded_property(const char* type, const json& minimum, const json& maximum,
                      const char* description) {
    return json{
        {"type", type}, {"minimum", minimum}, {"maximum", maximum}, {"description", description}};
}

json property(const char* type, const char* description) {
    return json{{"type", type}, {"description", description}};
}

json string_list_property(const char* description) {
    return json{{"type", "array"}, {"items", {{"type", "string"}}}, {"description", description}};
}

json qos_property() {
    return json{
        {"type", "object"},
        {"description",
         "QoS to use instead of the one chosen to match the other side: reliability (reliable or "
         "best_effort), durability (volatile or transient_local) and depth"},
        {"properties",
         {{"reliability", {{"type", "string"}, {"enum", {"reliable", "best_effort"}}}},
          {"durability", {{"type", "string"}, {"enum", {"volatile", "transient_local"}}}},
          {"depth", {{"type", "integer"}, {"minimum", 1}, {"maximum", 1000}}}}},
        {"additionalProperties", false}};
}

json object_schema(json properties, std::initializer_list<const char*> required = {}) {
    json schema{{"type", "object"}, {"properties", std::move(properties)}};
    if (required.size() > 0) {
        schema["required"] = json::array();
        for (const char* name : required) {
            schema["required"].push_back(name);
        }
    }
    return schema;
}

struct Hints {
    bool read_only;
    bool destructive;
};

/// Annotations of the tools that only read.
constexpr Hints g_READS{true, false};
/// Annotations of the tools that change the system, which may move a robot.
constexpr Hints g_ACTS{false, true};
/// Annotations of the tools that only write files.
constexpr Hints g_WRITES{false, false};

mcp::Tool tool(const char* name, const char* title, const std::string& description, json schema,
               Hints hints) {
    mcp::Tool out;
    out.name = name;
    out.title = title;
    out.description = description;
    out.inputSchema = std::move(schema);
    mcp::ToolAnnotations annotations;
    annotations.title = title;
    annotations.readOnlyHint = hints.read_only;
    if (!hints.read_only) {
        annotations.destructiveHint = hints.destructive;
    }
    annotations.openWorldHint = !hints.read_only;
    out.annotations = std::move(annotations);
    return out;
}

// Argument accessors. The SDK validates argument types against the input schema before a handler
// runs.

std::optional<std::string> string_arg(const json& args, const char* name) {
    if (const auto it = args.find(name); it != args.end() && it->is_string()) {
        return it->get<std::string>();
    }
    return std::nullopt;
}

std::string required_string(const json& args, const char* name) {
    auto value = string_arg(args, name);
    if (!value || value->empty()) {
        throw std::invalid_argument(std::string(name) + " is required");
    }
    return *value;
}

std::optional<double> number_arg(const json& args, const char* name, double low, double high) {
    if (const auto it = args.find(name); it != args.end() && it->is_number()) {
        const double value = it->get<double>();
        if (!(value >= low && value <= high)) {
            throw std::invalid_argument(std::string(name) + " must be between " + json(low).dump() +
                                        " and " + json(high).dump());
        }
        return value;
    }
    return std::nullopt;
}

std::optional<std::size_t> count_arg(const json& args, const char* name, std::size_t low,
                                     std::size_t high) {
    if (const auto it = args.find(name); it != args.end() && it->is_number_integer()) {
        const auto value = it->get<std::int64_t>();
        if (value < static_cast<std::int64_t>(low) || value > static_cast<std::int64_t>(high)) {
            throw std::invalid_argument(std::string(name) + " must be between " + std::to_string(low) +
                                        " and " + std::to_string(high));
        }
        return static_cast<std::size_t>(value);
    }
    return std::nullopt;
}

bool bool_arg(const json& args, const char* name) {
    const auto it = args.find(name);
    return it != args.end() && it->is_boolean() && it->get<bool>();
}

json object_arg(const json& args, const char* name) {
    const auto it = args.find(name);
    if (it == args.end() || it->is_null()) {
        return json::object();
    }
    if (!it->is_object()) {
        throw std::invalid_argument(std::string(name) + " must be an object of fields");
    }
    return *it;
}

QosRequest qos_arg(const json& args) {
    QosRequest out;
    const auto it = args.find("qos");
    if (it == args.end() || !it->is_object()) {
        return out;
    }
    out.reliability = string_arg(*it, "reliability");
    out.durability = string_arg(*it, "durability");
    out.depth = count_arg(*it, "depth", 1, 1000);
    return out;
}

JsonLimits limits_arg(const json& args, JsonLimits limits) {
    if (const auto max_array = count_arg(args, "max_array", 1, 100000)) {
        limits.max_array = *max_array;
    }
    return limits;
}

Clock::duration seconds(double value) {
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(value));
}

double rounded(double value, int digits) {
    const double scale = std::pow(10.0, digits);
    return std::round(value * scale) / scale;
}

std::string number_text(double value) { return json(rounded(value, 3)).dump(); }

std::string shortened(std::string text) {
    if (text.size() > g_PROGRESS_TEXT) {
        text.resize(g_PROGRESS_TEXT);
        text += "...";
    }
    return text;
}

// Waiting.

struct Progress {
    double value = 0;
    std::optional<double> total;
    std::string message;
};

using ProgressFn = std::function<std::optional<Progress>()>;

/// Waits, without blocking the handler thread, until @p ready returns true, @p deadline passes or
/// the client cancels the call. Reports @p progress to the client as it grows. Returns whether
/// @p ready returned true.
template <typename Ready>
mcp::Task<bool> wait_until(mcp::Context& ctx, Clock::time_point deadline, Ready ready,
                           ProgressFn progress = {}) {
    auto executor = co_await boost::asio::this_coro::executor;
    boost::asio::steady_timer timer(executor);
    double reported = -1;
    while (true) {
        if (ready()) {
            co_return true;
        }
        if (ctx.is_cancelled() || Clock::now() >= deadline) {
            co_return false;
        }
        if (progress) {
            if (const auto current = progress(); current && current->value > reported) {
                reported = current->value;
                co_await ctx.report_progress(current->value, current->total, current->message);
            }
        }
        timer.expires_after(std::min<Clock::duration>(g_POLL_INTERVAL, deadline - Clock::now()));
        co_await timer.async_wait(boost::asio::use_awaitable);
    }
}

template <typename T>
bool is_ready(const std::shared_future<T>& future) {
    return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

/// The reason a wait ended early, for error messages.
std::string stopped(const mcp::Context& ctx, double timeout) {
    return ctx.is_cancelled() ? "the call was cancelled"
                              : "nothing came within " + number_text(timeout) + " s";
}

// Messages.

/// The part of @p message at the dotted @p path, such as pose.position or ranges.0.
json select_field(const json& message, const std::string& path) {
    const json* at = &message;
    std::string walked;
    std::size_t start = 0;
    while (start <= path.size()) {
        const std::size_t end = std::min(path.find('.', start), path.size());
        const std::string part = path.substr(start, end - start);
        start = end + 1;
        if (part.empty()) {
            throw std::invalid_argument("field '" + path + "' has an empty part");
        }
        // A truncated array has its first values under "head".
        if (at->is_object() && at->contains("head") && at->contains("length") && at->size() == 2) {
            at = &(*at)["head"];
        }
        if (at->is_array()) {
            std::size_t index = 0;
            const auto [ptr, ec] = std::from_chars(part.data(), part.data() + part.size(), index);
            if (ec != std::errc() || ptr != part.data() + part.size() || index >= at->size()) {
                throw std::invalid_argument(walked + part + " is not one of the " +
                                            std::to_string(at->size()) + " values shown of " +
                                            (walked.empty() ? "the message" : walked));
            }
            at = &(*at)[index];
        } else if (at->is_object()) {
            const auto found = at->find(part);
            if (found == at->end()) {
                std::string names;
                for (const auto& [key, value] : at->items()) {
                    names += (names.empty() ? "" : ", ") + key;
                }
                throw std::invalid_argument((walked.empty() ? std::string("the message") : walked) +
                                            " has no field " + part + "; its fields are " + names);
            }
            at = &*found;
        } else {
            throw std::invalid_argument(walked + " has no fields");
        }
        walked += part + ".";
        if (end == path.size()) {
            break;
        }
    }
    return *at;
}

template <typename T>
T deserialize(const TopicTap::Sample& sample) {
    T message;
    rclcpp::Serialization<T>().deserialize_message(sample.message.get(), &message);
    return message;
}

std::string lower(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

std::string joined(const std::vector<std::string>& items, const char* separator = ", ") {
    std::string out;
    for (const auto& item : items) {
        out += (out.empty() ? "" : separator) + item;
    }
    return out;
}

json stamp_json(const builtin_interfaces::msg::Time& stamp) {
    return json{{"sec", stamp.sec}, {"nanosec", stamp.nanosec}};
}

/// A tool result with an image and, as text and structured content, what it shows.
json image_result(const EncodedImage& image, const json& details) {
    return json{
        {"content",
         json::array(
             {json{{"type", "image"}, {"data", base64(image.bytes)}, {"mimeType", image.mime_type}},
              json{{"type", "text"}, {"text", details.dump()}}})},
        {"structuredContent", details}};
}

/// Asks a recorder that bag_record started to stop recording, which finishes the bag. An interrupt
/// finishes it too, but on Windows it reaches the recorder only through a console that the server
/// shares with it.
class RecorderStop {
   public:
    /// For the recorder node @p node, such as mcp_ros2_recorder_1. The client is made at once, so
    /// that it has found the recorder's service when the recording is to stop.
    RecorderStop(Ros& ros, const std::string& node) : ros_(ros) {
        try {
            const std::string service = "/" + node + "/stop";
            type_ = ros.service_type(service, std::string(g_RECORDER_STOP_TYPE));
            client_ = ros.new_service_client(service, *type_);
        } catch (const std::exception&) {
            // Without the service type, stopping the process is all that is left.
        }
    }

    /// Sends the request once the recorder offers its service. True once the recorder has
    /// answered, or when it cannot be asked.
    bool done() {
        const std::lock_guard lock(mutex_);
        try {
            if (client_ && !call_) {
                if (!client_->service_is_ready()) {
                    return false;
                }
                call_ = ros_.call(client_, type_, json::object());
            }
        } catch (const std::exception&) {
            // Stopping the process is all that is left.
            client_.reset();
        }
        return !client_ || (call_ && is_ready(call_->response));
    }

   private:
    Ros& ros_;
    std::mutex mutex_;
    std::shared_ptr<const ServiceType> type_;
    rclcpp::GenericClient::SharedPtr client_;
    std::optional<ServiceCall> call_;
};

}  // namespace

/// State shared by the tool handlers: the ROS bridge, the access rules, the goals sent with
/// wait=false and the programs started.
struct RosTools::Shared {
    struct Goal {
        std::string action;
        std::string type;
        std::shared_ptr<ActionGoal> goal;
        Clock::time_point sent;
    };

    /// A program started with launch, run or bag_record.
    struct Started {
        std::string id;
        std::string kind;  ///< "launch", "run" or "bag".
        std::string package;
        std::string target;  ///< The launch file, executable or bag.
        std::vector<std::string> command;
        Clock::time_point started;
        std::shared_ptr<Process> process;
        std::shared_ptr<RecorderStop> recorder;  ///< For a recording.
    };

    Shared(Ros& ros_ref, const Options& options)
        : ros(ros_ref),
          access(options.allow, options.deny),
          discovery_wait(options.discovery_wait),
          confirm(options.confirm),
          bag_dir(options.bag_dir),
          node_name(options.node_name) {}

    /// A node name for the recorder of a new recording, such as mcp_ros2_recorder_1.
    std::string recorder_name() {
        const std::lock_guard lock(mutex_);
        return node_name + "_recorder_" + std::to_string(++recorder_count_);
    }

    /// Throws when g_MAX_RUNNING started programs are still running.
    void check_room() {
        const std::lock_guard lock(mutex_);
        const auto running = std::count_if(processes_.begin(), processes_.end(),
                                           [](const Started& kept) { return kept.process->alive(); });
        if (static_cast<std::size_t>(running) >= g_MAX_RUNNING) {
            throw std::invalid_argument("Already " + std::to_string(g_MAX_RUNNING) +
                                        " started programs are running; stop_process stops one");
        }
    }

    /// Keeps @p started under a new ID, which it returns. Past g_KEPT_PROCESSES, the oldest
    /// program that has ended is dropped.
    std::string add_process(Started started) {
        const std::lock_guard lock(mutex_);
        started.id = "p" + std::to_string(++process_count_);
        if (processes_.size() >= g_KEPT_PROCESSES) {
            const auto ended = std::find_if(processes_.begin(), processes_.end(),
                                            [](const Started& kept) { return !kept.process->alive(); });
            if (ended != processes_.end()) {
                processes_.erase(ended);
            }
        }
        processes_.push_back(started);
        return started.id;
    }

    std::optional<Started> process(const std::string& id) {
        const std::lock_guard lock(mutex_);
        for (const Started& kept : processes_) {
            if (kept.id == id) {
                return kept;
            }
        }
        return std::nullopt;
    }

    std::vector<Started> processes() {
        const std::lock_guard lock(mutex_);
        return {processes_.begin(), processes_.end()};
    }

    /// Stops every started program, as stop_process does, and waits for them; at shutdown.
    void stop_processes() {
        std::deque<Started> all;
        {
            const std::lock_guard lock(mutex_);
            all.swap(processes_);
        }
        const auto wait = [&all](std::chrono::milliseconds limit) {
            const auto deadline = Clock::now() + limit;
            while (Clock::now() < deadline &&
                   std::any_of(all.begin(), all.end(),
                               [](const Started& kept) { return kept.process->alive(); })) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        };
        // Recordings first, through their recorders, so that their bags are finished.
        const auto recorders_done = [&all] {
            bool done = true;
            for (const Started& kept : all) {
                if (kept.recorder && kept.process->running()) {
                    done = kept.recorder->done() && done;
                }
            }
            return done;
        };
        const auto recorders_deadline = Clock::now() + g_RECORDER_STOP_WAIT;
        while (!recorders_done() && Clock::now() < recorders_deadline) {
            std::this_thread::sleep_for(g_POLL_INTERVAL);
        }
        for (Started& kept : all) {
            if (kept.process->alive()) {
                kept.process->interrupt();
            }
        }
        wait(std::chrono::seconds(5));
        for (Started& kept : all) {
            if (kept.process->alive()) {
                kept.process->terminate();
            }
        }
        wait(std::chrono::seconds(2));
        // Destroying each Process kills what is left.
    }

    /// Stores @p goal for lookup by ID. At g_MAX_GOALS, the oldest finished goal is dropped, or the
    /// oldest goal if none has finished; a dropped goal keeps running.
    void add_goal(Goal goal) {
        const std::lock_guard lock(mutex_);
        if (goals_.size() >= g_MAX_GOALS) {
            const auto finished = std::find_if(goals_.begin(), goals_.end(),
                                               [](const Goal& kept) { return kept.goal->finished(); });
            goals_.erase(finished != goals_.end() ? finished : goals_.begin());
        }
        goals_.push_back(std::move(goal));
    }

    std::optional<Goal> goal(const std::string& id) {
        const std::lock_guard lock(mutex_);
        for (const Goal& kept : goals_) {
            if (kept.goal->id() == id) {
                return kept;
            }
        }
        return std::nullopt;
    }

    std::vector<Goal> goals() {
        const std::lock_guard lock(mutex_);
        return {goals_.begin(), goals_.end()};
    }

    Ros& ros;
    const AccessRules access;
    const double discovery_wait;
    /// Whether the user confirms each call that acts.
    const bool confirm;
    /// Where bag_record writes bags.
    const std::filesystem::path bag_dir;
    /// The server's node name, which recorder names start with.
    const std::string node_name;

   private:
    std::mutex mutex_;
    std::deque<Goal> goals_;
    std::deque<Started> processes_;
    std::size_t process_count_ = 0;
    std::size_t recorder_count_ = 0;
};

namespace {

using Tools = std::shared_ptr<RosTools::Shared>;

/// Waits until discovery_wait seconds after node start, so that graph queries made right after
/// start include the entities discovery has found by then.
mcp::Task<void> settle(mcp::Context& ctx, const RosTools::Shared& tools) {
    co_await wait_until(ctx, tools.ros.started() + seconds(tools.discovery_wait), [] { return false; });
}

/// With --confirm, asks the user, through the client, whether @p action may go ahead, and throws
/// unless they accept.
mcp::Task<void> confirm(mcp::Context& ctx, const RosTools::Shared& tools, std::string action) {
    if (!tools.confirm) {
        co_return;
    }
    if (action.size() > g_CONFIRM_TEXT) {
        action.resize(g_CONFIRM_TEXT);
        action += "...";
    }
    mcp::ElicitRequestFormParams form;
    form.message = action + "\n\nAllow this?";
    form.requestedSchema = json{{"type", "object"}, {"properties", json::object()}};
    const mcp::ElicitRequestParams question = form;
    mcp::ElicitResult answer{};
    try {
        answer = co_await ctx.elicit(question);
    } catch (const std::exception& error) {
        throw std::runtime_error(
            std::string("This server asks the user before each call that starts or changes "
                        "something (--confirm), and could not ask: ") +
            error.what());
    }
    if (answer.action != mcp::ElicitAction::eAccept) {
        throw std::invalid_argument(
            std::string(answer.action == mcp::ElicitAction::eDecline
                            ? "The user declined"
                            : "The user closed the question without an answer") +
            ", so nothing was done. Ask them how to go on before trying again.");
    }
}

using GraphQuery = std::function<json(const json&)>;

mcp::Task<json> query_graph(mcp::Context& ctx, Tools tools, GraphQuery query, json args) {
    co_await settle(ctx, *tools);
    co_return query(args);
}

// Tool handlers. Each runs as a coroutine on the handler thread and polls for results that the
// node's thread delivers. Each holds a reference to the shared state, which keeps it alive for
// calls still running at shutdown.

/// A topic echo listens to, or why it cannot.
struct Echoed {
    std::string topic;
    std::shared_ptr<const MessageType> type;
    std::shared_ptr<TopicTap> tap;
    std::string error;
};

mcp::Task<json> echo(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const auto single = string_arg(args, "topic");
    std::vector<std::string> names;
    if (const auto it = args.find("topics"); it != args.end() && it->is_array()) {
        for (const json& name : *it) {
            if (name.is_string() && !name.get<std::string>().empty()) {
                const std::string qualified = qualified_name(name.get<std::string>());
                if (std::find(names.begin(), names.end(), qualified) == names.end()) {
                    names.push_back(qualified);
                }
            }
        }
    }
    if (single && !names.empty()) {
        throw std::invalid_argument("Give topic or topics, not both");
    }
    if (single) {
        names.push_back(qualified_name(required_string(args, "topic")));
    }
    if (names.empty()) {
        throw std::invalid_argument("topic or topics is required");
    }
    if (names.size() > g_MAX_ECHO_TOPICS) {
        throw std::invalid_argument("topics takes at most " + std::to_string(g_MAX_ECHO_TOPICS) +
                                    " topics");
    }
    const auto given_type = string_arg(args, "type");
    if (given_type && names.size() > 1) {
        throw std::invalid_argument("type applies to a single topic");
    }
    co_await settle(ctx, *tools);
    const auto duration = number_arg(args, "duration", 0.1, 300);
    const std::size_t count = count_arg(args, "count", 1, 100).value_or(duration ? 100 : 1);
    const double timeout = number_arg(args, "timeout", 0.1, 300).value_or(5);
    const auto field = string_arg(args, "field");
    const JsonLimits limits = limits_arg(args, ros.limits());
    const QosRequest qos = qos_arg(args);

    std::vector<Echoed> echoed;
    for (const std::string& name : names) {
        Echoed entry{name, nullptr, nullptr, {}};
        try {
            entry.type = ros.topic_type(name, given_type);
            entry.tap = ros.tap(name, entry.type, count, true, qos);
        } catch (const std::exception& error) {
            if (single) {
                throw;
            }
            entry.error = error.what();
        }
        echoed.push_back(std::move(entry));
    }
    const auto received = [&echoed, count] {
        std::size_t total = 0;
        for (const Echoed& entry : echoed) {
            total += entry.tap ? std::min(entry.tap->count(), count) : 0;
        }
        return total;
    };
    std::size_t expected = 0;
    for (const Echoed& entry : echoed) {
        expected += entry.tap ? count : 0;
    }

    const auto start = Clock::now();
    if (duration) {
        co_await wait_until(
            ctx, start + seconds(*duration), [] { return false; },
            [&]() -> std::optional<Progress> {
                const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
                return Progress{rounded(elapsed, 1), duration,
                                std::to_string(received()) + " messages"};
            });
    } else {
        co_await wait_until(
            ctx, start + seconds(timeout), [&] { return received() >= expected; },
            [&]() -> std::optional<Progress> {
                return Progress{
                    static_cast<double>(received()), static_cast<double>(expected),
                    "Received " + std::to_string(received()) + " of " + std::to_string(expected)};
            });
    }
    const double waited = duration ? *duration : timeout;

    json results = json::array();
    for (const Echoed& entry : echoed) {
        if (!entry.tap) {
            results.push_back(json{{"topic", entry.topic}, {"error", entry.error}});
            continue;
        }
        json messages = json::array();
        for (const auto& sample : entry.tap->samples()) {
            json message = ros.message_json(*entry.tap, sample, limits);
            messages.push_back(field ? select_field(message, *field) : std::move(message));
        }
        json out{{"topic", entry.topic}, {"type", entry.type->name}, {"messages", std::move(messages)}};
        const std::size_t got = out["messages"].size();
        if (ctx.is_cancelled()) {
            out["note"] = "The call was cancelled.";
        } else if (duration && got == 0) {
            out["note"] = "No messages in " + number_text(waited) +
                          " s. topic_info shows who publishes, and with which QoS.";
        } else if (!duration && got < count) {
            out["note"] = "Timed out after " + number_text(waited) + " s with " + std::to_string(got) +
                          " of " + std::to_string(count) +
                          " messages. topic_info shows who publishes, and with which QoS.";
        }
        results.push_back(std::move(out));
    }
    if (single) {
        co_return results.front();
    }
    co_return json{{"topics", std::move(results)}};
}

mcp::Task<json> topic_hz(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string topic = qualified_name(required_string(args, "topic"));
    co_await settle(ctx, *tools);
    const auto type = ros.topic_type(topic, string_arg(args, "type"));
    const double window = number_arg(args, "seconds", 0.5, 60).value_or(5);

    const auto tap = ros.tap(topic, type, g_HZ_SAMPLES, false, qos_arg(args));
    const auto start = Clock::now();
    co_await wait_until(
        ctx, start + seconds(window), [] { return false; },
        [&]() -> std::optional<Progress> {
            const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
            return Progress{rounded(elapsed, 1), window, std::to_string(tap->count()) + " messages"};
        });
    const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();

    const auto samples = tap->samples();
    json out{{"topic", topic},
             {"type", type->name},
             {"seconds", rounded(elapsed, 3)},
             {"messages", samples.size()}};
    std::size_t bytes = 0;
    for (const auto& sample : samples) {
        bytes += sample.bytes;
    }
    if (!samples.empty()) {
        out["bytes_per_second"] = rounded(static_cast<double>(bytes) / elapsed, 1);
        out["mean_bytes"] =
            rounded(static_cast<double>(bytes) / static_cast<double>(samples.size()), 1);
    }
    if (samples.size() >= 2) {
        std::vector<double> periods;
        for (std::size_t i = 1; i < samples.size(); ++i) {
            periods.push_back(
                std::chrono::duration<double>(samples[i].received - samples[i - 1].received).count());
        }
        double sum = 0;
        for (const double period : periods) {
            sum += period;
        }
        const double mean = sum / static_cast<double>(periods.size());
        double variance = 0;
        for (const double period : periods) {
            variance += (period - mean) * (period - mean);
        }
        variance /= static_cast<double>(periods.size());
        out["rate_hz"] = rounded(1.0 / mean, 3);
        out["period_seconds"] = {{"mean", rounded(mean, 6)},
                                 {"min", rounded(*std::min_element(periods.begin(), periods.end()), 6)},
                                 {"max", rounded(*std::max_element(periods.begin(), periods.end()), 6)},
                                 {"stddev", rounded(std::sqrt(variance), 6)}};
    } else {
        out["note"] = ctx.is_cancelled() ? std::string("The call was cancelled.")
                                         : "Too few messages in " + number_text(elapsed) +
                                               " s to measure a rate. topic_info shows who publishes.";
    }
    co_return out;
}

mcp::Task<json> publish(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string topic = qualified_name(required_string(args, "topic"));
    tools->access.check("publish on", topic);
    co_await settle(ctx, *tools);
    const auto type = ros.topic_type(topic, string_arg(args, "type"));
    const json message = object_arg(args, "message");
    const std::size_t times = count_arg(args, "times", 1, 1000).value_or(1);
    const double rate = number_arg(args, "rate", 0.1, 1000).value_or(10);
    const double wait = number_arg(args, "wait_for_subscribers", 0, 30).value_or(1);

    // Serialize before publishing anything, to validate the message.
    const rclcpp::SerializedMessage first = ros.serialize(*type, message);
    co_await confirm(
        ctx, *tools,
        "Publish on " + topic + " (" + type->name + ")" +
            (times > 1 ? ", " + std::to_string(times) + " times at " + number_text(rate) + " Hz"
                       : std::string()) +
            ":\n" + message.dump(2));
    const auto publisher = ros.publisher(topic, type, qos_arg(args));
    co_await wait_until(ctx, Clock::now() + seconds(wait),
                        [&publisher] { return publisher->get_subscription_count() > 0; });

    std::size_t published = 0;
    auto next = Clock::now();
    while (published < times && !ctx.is_cancelled()) {
        // Serialize each message again so that "now" fields get the current time.
        publisher->publish(published == 0 ? first : ros.serialize(*type, message));
        ++published;
        if (times > 1) {
            co_await ctx.report_progress(
                static_cast<double>(published), static_cast<double>(times),
                "Published " + std::to_string(published) + " of " + std::to_string(times));
        }
        if (published < times) {
            next += seconds(1.0 / rate);
            co_await wait_until(ctx, next, [] { return false; });
        }
    }
    const std::size_t subscribers = publisher->get_subscription_count();
    json out{
        {"topic", topic}, {"type", type->name}, {"published", published}, {"subscribers", subscribers}};
    if (subscribers == 0) {
        out["note"] = "No node subscribes to " + topic + ", so nobody received it.";
    }
    co_return out;
}

mcp::Task<json> call_service(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string service = qualified_name(required_string(args, "service"));
    tools->access.check("call", service);
    co_await settle(ctx, *tools);
    const auto type = ros.service_type(service, string_arg(args, "type"));
    const json request = object_arg(args, "request");
    const double timeout = number_arg(args, "timeout", 0.1, 300).value_or(10);
    co_await confirm(ctx, *tools,
                     "Call the service " + service + " (" + type->name + ") with:\n" + request.dump(2));
    const auto deadline = Clock::now() + seconds(timeout);

    const auto client = ros.service_client(service, *type);
    if (!co_await wait_until(ctx, deadline, [&client] { return client->service_is_ready(); })) {
        throw RosError("The service " + service + " is not available: " + stopped(ctx, timeout));
    }
    const ServiceCall call = ros.call(client, type, request);
    if (!co_await wait_until(ctx, deadline, [&call] { return is_ready(call.response); })) {
        client->remove_pending_request(call.request_id);
        throw RosError("No response from " + service + ": " + stopped(ctx, timeout));
    }
    co_return json{{"service", service}, {"type", type->name}, {"response", ros.response_json(call)}};
}

mcp::Task<json> send_action_goal(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string action = qualified_name(required_string(args, "action"));
    tools->access.check("send goals to", action);
    co_await settle(ctx, *tools);
    const auto type = ros.action_type(action, string_arg(args, "type"));
    const json goal_fields = object_arg(args, "goal");
    const double timeout = number_arg(args, "timeout", 1, 3600).value_or(120);
    co_await confirm(
        ctx, *tools,
        "Send a goal to the action " + action + " (" + type->name + "):\n" + goal_fields.dump(2));
    const auto deadline = Clock::now() + seconds(timeout);

    const auto client = ros.action_client(action, *type);
    if (!co_await wait_until(ctx, deadline, [&client] { return client->action_server_is_ready(); })) {
        throw RosError("The action server of " + action +
                       " is not available: " + stopped(ctx, timeout));
    }
    const auto goal = ros.send_goal(client, type, goal_fields);
    if (!co_await wait_until(ctx, deadline, [&goal] { return goal->answered(); })) {
        throw RosError("The action server of " + action +
                       " did not answer the goal: " + stopped(ctx, timeout));
    }
    json out{{"action", action}, {"type", type->name}, {"accepted", goal->accepted()}};
    if (!goal->accepted()) {
        out["note"] = "The action server rejected the goal.";
        co_return out;
    }
    if (!args.value("wait", true)) {
        tools->add_goal({action, type->name, goal, Clock::now()});
        out["goal_id"] = goal->id();
        out["status"] = goal->current_status();
        out["note"] =
            "The goal runs on: action_goal_status follows it, and cancel_action_goal stops it.";
        co_return out;
    }

    const bool finished = co_await wait_until(
        ctx, deadline, [&goal] { return goal->finished(); },
        [&goal]() -> std::optional<Progress> {
            const std::size_t count = goal->feedback_count();
            if (count == 0) {
                return std::nullopt;
            }
            return Progress{static_cast<double>(count), std::nullopt,
                            shortened(goal->last_feedback().dump())};
        });
    if (!finished) {
        // Cancel the goal when the call times out or is cancelled, instead of leaving it running.
        out["note"] = std::string(ctx.is_cancelled() ? "The call was cancelled"
                                                     : "The goal did not finish within " +
                                                           number_text(timeout) + " s") +
                      ", so the server was asked to cancel it.";
        goal->cancel();
        co_await wait_until(ctx, Clock::now() + std::chrono::seconds(5),
                            [&goal] { return goal->finished(); });
    }
    out["status"] = goal->finished() ? goal->status() : std::string("cancelling");
    out["result"] = goal->result();
    out["feedback_count"] = goal->feedback_count();
    if (goal->feedback_count() > 0) {
        out["last_feedback"] = goal->last_feedback();
    }
    co_return out;
}

/// A parameter client for @p node, once its parameter services are available.
mcp::Task<std::shared_ptr<rclcpp::AsyncParametersClient>> ready_parameter_client(
    mcp::Context& ctx, Ros& ros, const std::string& node, Clock::time_point deadline, double timeout) {
    auto client = ros.parameter_client(node);
    if (!co_await wait_until(ctx, deadline, [&client] { return client->service_is_ready(); })) {
        throw RosError("The node " + node + " does not answer parameter requests (" +
                       stopped(ctx, timeout) + "); list_nodes shows the running nodes");
    }
    co_return client;
}

/// What a parameter descriptor tells beyond the value: its description, constraints, range and
/// whether it is read-only. Empty when it tells nothing more.
json descriptor_json(const rcl_interfaces::msg::ParameterDescriptor& descriptor) {
    json out = json::object();
    if (!descriptor.description.empty()) {
        out["description"] = descriptor.description;
    }
    if (!descriptor.additional_constraints.empty()) {
        out["constraints"] = descriptor.additional_constraints;
    }
    if (descriptor.read_only) {
        out["read_only"] = true;
    }
    if (descriptor.dynamic_typing) {
        out["dynamic_typing"] = true;
    }
    const auto range = [&out](auto from, auto to, auto step) {
        out["range"] = {{"from", from}, {"to", to}};
        if (step != 0) {
            out["range"]["step"] = step;
        }
    };
    for (const auto& bounds : descriptor.floating_point_range) {
        range(bounds.from_value, bounds.to_value, bounds.step);
    }
    for (const auto& bounds : descriptor.integer_range) {
        range(bounds.from_value, bounds.to_value, bounds.step);
    }
    return out;
}

template <typename T>
mcp::Task<T> parameter_result(mcp::Context& ctx, ParameterCall<T> call, const std::string& node,
                              Clock::time_point deadline, double timeout) {
    if (!co_await wait_until(ctx, deadline, [&call] { return is_ready(call.future); })) {
        throw RosError("No parameter response from " + node + ": " + stopped(ctx, timeout));
    }
    co_return call.future.get();
}

mcp::Task<json> get_parameters(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string node = qualified_name(required_string(args, "node"));
    std::vector<std::string> names;
    if (const auto it = args.find("names"); it != args.end() && it->is_array()) {
        for (const json& name : *it) {
            if (name.is_string()) {
                names.push_back(name.get<std::string>());
            }
        }
    }
    const double timeout = number_arg(args, "timeout", 0.1, 60).value_or(5);
    const auto deadline = Clock::now() + seconds(timeout);

    const auto client = co_await ready_parameter_client(ctx, ros, node, deadline, timeout);
    if (names.empty()) {
        const auto listed =
            co_await parameter_result(ctx, ros.list_parameters(client), node, deadline, timeout);
        names = listed.names;
        std::sort(names.begin(), names.end());
    }
    json values = json::object();
    json descriptions = json::object();
    std::optional<std::string> note;
    if (!names.empty()) {
        const auto parameters =
            co_await parameter_result(ctx, ros.get_parameters(client, names), node, deadline, timeout);
        for (const auto& parameter : parameters) {
            values[parameter.get_name()] = parameter_json(parameter.get_parameter_value());
        }
        try {
            const auto described = co_await parameter_result(
                ctx, ros.describe_parameters(client, names), node, deadline, timeout);
            for (const auto& descriptor : described) {
                if (json entry = descriptor_json(descriptor); !entry.empty()) {
                    descriptions[descriptor.name] = std::move(entry);
                }
            }
        } catch (const RosError& error) {
            note = std::string("The parameters' descriptions are missing: ") + error.what();
        }
    }
    json out{{"node", node}, {"parameters", std::move(values)}};
    if (!descriptions.empty()) {
        out["descriptions"] = std::move(descriptions);
    }
    if (note) {
        out["note"] = *note;
    }
    co_return out;
}

mcp::Task<json> set_parameters(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string node = qualified_name(required_string(args, "node"));
    tools->access.check("set parameters of", node);
    const json wanted = object_arg(args, "parameters");
    if (wanted.empty()) {
        throw std::invalid_argument("parameters must name at least one parameter");
    }
    const double timeout = number_arg(args, "timeout", 0.1, 60).value_or(5);
    co_await confirm(ctx, *tools, "Set parameters of " + node + ":\n" + wanted.dump(2));
    const auto deadline = Clock::now() + seconds(timeout);

    const auto client = co_await ready_parameter_client(ctx, ros, node, deadline, timeout);
    std::vector<std::string> names;
    for (const auto& [name, value] : wanted.items()) {
        names.push_back(name);
    }
    // Values are converted to each parameter's current type, so 1 sets a double parameter to 1.0.
    const auto current =
        co_await parameter_result(ctx, ros.get_parameters(client, names), node, deadline, timeout);
    std::map<std::string, rclcpp::ParameterType> types;
    for (const auto& parameter : current) {
        types[parameter.get_name()] = parameter.get_type();
    }
    std::vector<rclcpp::Parameter> parameters;
    for (const auto& name : names) {
        try {
            parameters.emplace_back(name, parameter_value(wanted[name], types[name]));
        } catch (const std::invalid_argument& error) {
            throw std::invalid_argument(name + ": " + error.what());
        }
    }
    const auto results =
        co_await parameter_result(ctx, ros.set_parameters(client, parameters), node, deadline, timeout);
    json out = json::object();
    for (std::size_t i = 0; i < parameters.size() && i < results.size(); ++i) {
        json entry{{"successful", results[i].successful}};
        if (!results[i].reason.empty()) {
            entry["reason"] = results[i].reason;
        }
        if (results[i].successful) {
            entry["value"] = parameter_json(parameters[i].get_parameter_value());
        }
        out[parameters[i].get_name()] = std::move(entry);
    }
    co_return json{{"node", node}, {"results", std::move(out)}};
}

mcp::Task<json> lookup_transform(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string target = required_string(args, "target_frame");
    const std::string source = required_string(args, "source_frame");
    const double timeout = number_arg(args, "timeout", 0, 60).value_or(2);
    std::optional<json> found;
    co_await wait_until(ctx, Clock::now() + seconds(timeout), [&] {
        found = ros.transform(target, source);
        return found.has_value();
    });
    if (!found) {
        throw RosError("No transform from " + source + " to " + target + ": " + stopped(ctx, timeout) +
                       ". tf_tree shows the frames heard of.");
    }
    co_return *found;
}

json goal_json(const RosTools::Shared::Goal& kept, bool details) {
    const ActionGoal& goal = *kept.goal;
    json out{{"goal_id", goal.id()},
             {"action", kept.action},
             {"type", kept.type},
             {"status", goal.current_status()},
             {"seconds", rounded(std::chrono::duration<double>(Clock::now() - kept.sent).count(), 1)},
             {"feedback_count", goal.feedback_count()}};
    if (details) {
        if (goal.feedback_count() > 0) {
            out["last_feedback"] = goal.last_feedback();
        }
        if (goal.finished()) {
            out["result"] = goal.result();
        }
    }
    return out;
}

RosTools::Shared::Goal kept_goal(RosTools::Shared& tools, const std::string& id) {
    auto kept = tools.goal(id);
    if (!kept) {
        throw std::invalid_argument(
            "There is no goal " + id +
            " sent with wait false; action_goal_status without goal_id lists them");
    }
    return std::move(*kept);
}

mcp::Task<json> action_goal_status(mcp::Context& ctx, Tools tools, json args) {
    const auto id = string_arg(args, "goal_id");
    if (!id) {
        json goals = json::array();
        for (const auto& kept : tools->goals()) {
            goals.push_back(goal_json(kept, false));
        }
        co_return json{{"goals", std::move(goals)}};
    }
    const auto kept = kept_goal(*tools, *id);
    const double wait = number_arg(args, "wait", 0, 3600).value_or(0);
    if (wait > 0) {
        const ActionGoal& goal = *kept.goal;
        co_await wait_until(
            ctx, Clock::now() + seconds(wait), [&goal] { return goal.finished(); },
            [&goal]() -> std::optional<Progress> {
                const std::size_t count = goal.feedback_count();
                if (count == 0) {
                    return std::nullopt;
                }
                return Progress{static_cast<double>(count), std::nullopt,
                                shortened(goal.last_feedback().dump())};
            });
    }
    co_return goal_json(kept, true);
}

mcp::Task<json> cancel_action_goal(mcp::Context& ctx, Tools tools, json args) {
    const auto kept = kept_goal(*tools, required_string(args, "goal_id"));
    tools->access.check("cancel goals of", kept.action);
    const double timeout = number_arg(args, "timeout", 0, 60).value_or(5);
    kept.goal->cancel();
    co_await wait_until(ctx, Clock::now() + seconds(timeout),
                        [&kept] { return kept.goal->finished(); });
    json out = goal_json(kept, true);
    if (!kept.goal->finished()) {
        out["note"] = "The action server has not finished the goal yet; action_goal_status follows it.";
    }
    co_return out;
}

// Pictures.

/// The type of @p topic, which must be one of @p accepted.
std::shared_ptr<const MessageType> picture_type(Ros& ros, const std::string& topic,
                                                const std::vector<std::string>& accepted,
                                                const char* tool_name) {
    const auto type = ros.topic_type(topic, std::nullopt);
    if (std::find(accepted.begin(), accepted.end(), type->name) == accepted.end()) {
        throw std::invalid_argument(topic + " carries " + type->name + "; " + tool_name + " reads " +
                                    joined(accepted, " and ") + " topics, which list_topics shows");
    }
    return type;
}

/// The next message on @p topic; throws RosError when none comes in time.
mcp::Task<TopicTap::Sample> next_message(mcp::Context& ctx, Ros& ros, std::string topic,
                                         std::shared_ptr<const MessageType> type, double timeout,
                                         QosRequest qos) {
    const auto tap = ros.tap(topic, std::move(type), 1, true, qos);
    if (!co_await wait_until(ctx, Clock::now() + seconds(timeout),
                             [&tap] { return tap->count() > 0; })) {
        throw RosError("No message on " + topic + ": " + stopped(ctx, timeout) +
                       ". topic_info shows who publishes, and with which QoS.");
    }
    co_return *tap->latest();
}

mcp::Task<json> view_image(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string topic = qualified_name(required_string(args, "topic"));
    co_await settle(ctx, *tools);
    const auto type = picture_type(
        ros, topic, {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}, "view_image");
    const double timeout = number_arg(args, "timeout", 0.1, 300).value_or(5);
    const auto max_size =
        static_cast<std::uint32_t>(count_arg(args, "max_size", 16, 4096).value_or(1024));
    const auto sample = co_await next_message(ctx, ros, topic, type, timeout, qos_arg(args));

    json details{{"topic", topic}, {"type", type->name}};
    EncodedImage encoded;
    if (type->name == "sensor_msgs/msg/CompressedImage") {
        const auto message = deserialize<sensor_msgs::msg::CompressedImage>(sample);
        encoded = compressed_image(message);
        details["frame_id"] = message.header.frame_id;
        details["stamp"] = stamp_json(message.header.stamp);
        details["format"] = message.format;
        if (encoded.width && encoded.height) {
            details["width"] = *encoded.width;
            details["height"] = *encoded.height;
        }
        details["note"] = "Sent as published, without scaling.";
    } else {
        const auto message = deserialize<sensor_msgs::msg::Image>(sample);
        details["frame_id"] = message.header.frame_id;
        details["stamp"] = stamp_json(message.header.stamp);
        details["encoding"] = message.encoding;
        details["width"] = message.width;
        details["height"] = message.height;
        const Picture picture = shrink(camera_picture(message, details), max_size);
        details["shown"] = {{"width", picture.width}, {"height", picture.height}};
        encoded = EncodedImage{"image/png", encode_png(picture), picture.width, picture.height};
    }
    co_return image_result(encoded, details);
}

mcp::Task<json> view_map(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string topic = qualified_name(string_arg(args, "topic").value_or("/map"));
    co_await settle(ctx, *tools);
    const auto type = picture_type(ros, topic, {"nav_msgs/msg/OccupancyGrid"}, "view_map");
    const double timeout = number_arg(args, "timeout", 0.1, 300).value_or(5);
    const auto max_size =
        static_cast<std::uint32_t>(count_arg(args, "max_size", 16, 4096).value_or(1024));
    const auto sample = co_await next_message(ctx, ros, topic, type, timeout, qos_arg(args));

    const auto map = deserialize<nav_msgs::msg::OccupancyGrid>(sample);
    json details{{"topic", topic}, {"stamp", stamp_json(map.header.stamp)}};
    const Picture picture = map_picture(map, max_size, details);
    details["shown"] = {{"width", picture.width}, {"height", picture.height}};
    co_return image_result(
        EncodedImage{"image/png", encode_png(picture), picture.width, picture.height}, details);
}

mcp::Task<json> view_point_cloud(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::string topic = qualified_name(required_string(args, "topic"));
    co_await settle(ctx, *tools);
    const auto type = picture_type(ros, topic, {"sensor_msgs/msg/PointCloud2"}, "view_point_cloud");
    const double timeout = number_arg(args, "timeout", 0.1, 300).value_or(5);
    CloudView view;
    view.range = number_arg(args, "range", 0.5, 1000).value_or(10);
    view.size = static_cast<std::uint32_t>(count_arg(args, "size", 64, 2048).value_or(512));
    view.z_min = number_arg(args, "z_min", -1000, 1000);
    view.z_max = number_arg(args, "z_max", -1000, 1000);
    if (view.z_min && view.z_max && *view.z_min >= *view.z_max) {
        throw std::invalid_argument("z_min must be below z_max");
    }
    const auto sample = co_await next_message(ctx, ros, topic, type, timeout, qos_arg(args));

    const auto cloud = deserialize<sensor_msgs::msg::PointCloud2>(sample);
    json details{{"topic", topic}, {"stamp", stamp_json(cloud.header.stamp)}};
    const Picture picture = cloud_picture(cloud, view, details);
    co_return image_result(
        EncodedImage{"image/png", encode_png(picture), picture.width, picture.height}, details);
}

// Logs.

/// The /rosout level number of @p name, such as 30 for warn.
std::uint8_t log_level(const std::string& name) {
    using Log = rcl_interfaces::msg::Log;
    const std::string wanted = lower(name);
    if (wanted == "debug") {
        return Log::DEBUG;
    }
    if (wanted == "info") {
        return Log::INFO;
    }
    if (wanted == "warn" || wanted == "warning") {
        return Log::WARN;
    }
    if (wanted == "error") {
        return Log::ERROR;
    }
    if (wanted == "fatal") {
        return Log::FATAL;
    }
    throw std::invalid_argument("level is debug, info, warn, error or fatal, not " + name);
}

std::string log_level_name(std::uint8_t level) {
    using Log = rcl_interfaces::msg::Log;
    if (level >= Log::FATAL) {
        return "fatal";
    }
    if (level >= Log::ERROR) {
        return "error";
    }
    if (level >= Log::WARN) {
        return "warn";
    }
    if (level >= Log::INFO) {
        return "info";
    }
    return "debug";
}

/// Whether the logger @p name belongs to @p node: a node name such as /robot1/controller, whose
/// logger is robot1.controller, or else any part of a logger name.
bool logger_matches(const std::string& name, const std::string& node) {
    if (!node.starts_with("/")) {
        return lower(name).find(lower(node)) != std::string::npos;
    }
    std::string logger = node.substr(1);
    std::replace(logger.begin(), logger.end(), '/', '.');
    return name == logger || name.starts_with(logger + ".");
}

mcp::Task<json> get_logs(mcp::Context& /*ctx*/, Tools tools, json args) {
    Ros& ros = tools->ros;
    const std::uint8_t minimum = log_level(string_arg(args, "level").value_or("info"));
    const auto node = string_arg(args, "node");
    const auto contains = string_arg(args, "contains");
    const auto within = number_arg(args, "seconds", 0.1, 86400);
    const std::size_t limit = count_arg(args, "limit", 1, 1000).value_or(50);

    const auto now = Clock::now();
    const auto entries = ros.logs();
    std::vector<const LogEntry*> matched;
    for (const LogEntry& entry : entries) {
        const auto& log = entry.log;
        if (log.level < minimum || (node && !logger_matches(log.name, *node)) ||
            (contains && lower(log.msg).find(lower(*contains)) == std::string::npos) ||
            (within && now - entry.received > seconds(*within))) {
            continue;
        }
        matched.push_back(&entry);
    }
    const std::size_t first = matched.size() > limit ? matched.size() - limit : 0;
    json logs = json::array();
    for (std::size_t i = first; i < matched.size(); ++i) {
        const auto& log = matched[i]->log;
        json item{{"level", log_level_name(log.level)},
                  {"logger", log.name},
                  {"message", log.msg},
                  {"seconds_ago",
                   rounded(std::chrono::duration<double>(now - matched[i]->received).count(), 1)}};
        if (log.level >= rcl_interfaces::msg::Log::WARN && !log.file.empty()) {
            item["location"] = log.file + ":" + std::to_string(log.line) + " (" + log.function + ")";
        }
        logs.push_back(std::move(item));
    }
    const std::size_t received = ros.log_count();
    json out{{"logs", std::move(logs)}, {"matched", matched.size()}, {"received", received}};
    std::vector<std::string> notes;
    if (first > 0) {
        notes.push_back("Only the newest " + std::to_string(limit) + " of " +
                        std::to_string(matched.size()) +
                        " matching messages are shown; narrow the filters or raise limit.");
    }
    if (received > entries.size()) {
        notes.push_back("The server keeps the newest " + std::to_string(ros.log_capacity()) +
                        " of the " + std::to_string(received) + " messages received since it started.");
    }
    if (!notes.empty()) {
        out["note"] = joined(notes, " ");
    }
    co_return out;
}

// Lifecycle nodes.

/// Calls @p service, of the type @p Service, and returns its response.
template <typename Service>
mcp::Task<std::shared_ptr<typename Service::Response>> call_typed(
    mcp::Context& ctx, Ros& ros, std::string service,
    std::shared_ptr<typename Service::Request> request, Clock::time_point deadline, double timeout) {
    auto client = ros.client<Service>(service);
    if (!co_await wait_until(ctx, deadline, [&client] { return client->service_is_ready(); })) {
        throw RosError("The service " + service + " is not available: " + stopped(ctx, timeout));
    }
    auto sent = client->async_send_request(request);
    const auto id = sent.request_id;
    auto response = sent.future.share();
    if (!co_await wait_until(ctx, deadline, [&response] { return is_ready(response); })) {
        client->remove_pending_request(id);
        throw RosError("No response from " + service + ": " + stopped(ctx, timeout));
    }
    co_return response.get();
}

/// The state a lifecycle transition ends in when it succeeds. Nodes report the transition state
/// it passes through, such as configuring, as its goal.
std::string settled_state(const std::string& goal) {
    static const std::map<std::string, std::string> g_SETTLED{{"configuring", "inactive"},
                                                              {"cleaningup", "unconfigured"},
                                                              {"activating", "active"},
                                                              {"deactivating", "inactive"},
                                                              {"shuttingdown", "finalized"}};
    const auto it = g_SETTLED.find(goal);
    return it != g_SETTLED.end() ? it->second : goal;
}

/// The transitions a lifecycle node can take from its current state, as {transition, to}.
mcp::Task<json> lifecycle_transitions(mcp::Context& ctx, Ros& ros, std::string node,
                                      Clock::time_point deadline, double timeout) {
    using Transitions = lifecycle_msgs::srv::GetAvailableTransitions;
    const auto response =
        co_await call_typed<Transitions>(ctx, ros, node + "/get_available_transitions",
                                         std::make_shared<Transitions::Request>(), deadline, timeout);
    json out = json::array();
    for (const auto& available : response->available_transitions) {
        out.push_back(json{{"transition", available.transition.label},
                           {"to", settled_state(available.goal_state.label)}});
    }
    co_return out;
}

/// The state of every lifecycle node, asked of all at once, as [{node, state}]; the state is null
/// for a node that does not answer by @p deadline.
mcp::Task<json> lifecycle_states(mcp::Context& ctx, Ros& ros, Clock::time_point deadline) {
    using GetState = lifecycle_msgs::srv::GetState;
    struct Asked {
        std::string node;
        rclcpp::Client<GetState>::SharedPtr client;
        std::optional<std::shared_future<GetState::Response::SharedPtr>> response;
        std::int64_t id = 0;
    };
    std::vector<Asked> asked;
    for (const std::string& node : ros.lifecycle_nodes()) {
        asked.push_back(Asked{node, ros.client<GetState>(node + "/get_state"), std::nullopt, 0});
    }
    co_await wait_until(ctx, deadline, [&asked] {
        return std::all_of(asked.begin(), asked.end(),
                           [](const Asked& one) { return one.client->service_is_ready(); });
    });
    for (Asked& one : asked) {
        if (one.client->service_is_ready()) {
            auto sent = one.client->async_send_request(std::make_shared<GetState::Request>());
            one.id = sent.request_id;
            one.response = sent.future.share();
        }
    }
    co_await wait_until(ctx, deadline, [&asked] {
        return std::all_of(asked.begin(), asked.end(),
                           [](const Asked& one) { return !one.response || is_ready(*one.response); });
    });
    json nodes = json::array();
    for (Asked& one : asked) {
        if (one.response && is_ready(*one.response)) {
            nodes.push_back(
                json{{"node", one.node}, {"state", one.response->get()->current_state.label}});
        } else {
            if (one.response) {
                one.client->remove_pending_request(one.id);
            }
            nodes.push_back(
                json{{"node", one.node}, {"state", nullptr}, {"note", "did not answer in time"}});
        }
    }
    co_return nodes;
}

mcp::Task<json> lifecycle_state(mcp::Context& ctx, Tools tools, json args) {
    using GetState = lifecycle_msgs::srv::GetState;
    Ros& ros = tools->ros;
    const double timeout = number_arg(args, "timeout", 0.1, 60).value_or(5);
    co_await settle(ctx, *tools);
    const auto deadline = Clock::now() + seconds(timeout);

    if (const auto node = string_arg(args, "node"); node && !node->empty()) {
        const std::string name = qualified_name(*node);
        const auto state = co_await call_typed<GetState>(
            ctx, ros, name + "/get_state", std::make_shared<GetState::Request>(), deadline, timeout);
        json transitions = co_await lifecycle_transitions(ctx, ros, name, deadline, timeout);
        co_return json{{"node", name},
                       {"state", state->current_state.label},
                       {"transitions", std::move(transitions)}};
    }

    json nodes = co_await lifecycle_states(ctx, ros, deadline);
    json out{{"nodes", nodes}};
    if (nodes.empty()) {
        out["note"] = "No node offers the lifecycle services. Managed nodes, such as Nav2's, do.";
    }
    co_return out;
}

mcp::Task<json> lifecycle_transition(mcp::Context& ctx, Tools tools, json args) {
    using ChangeState = lifecycle_msgs::srv::ChangeState;
    using GetState = lifecycle_msgs::srv::GetState;
    Ros& ros = tools->ros;
    const std::string node = qualified_name(required_string(args, "node"));
    tools->access.check("change the lifecycle state of", node);
    const std::string transition = lower(required_string(args, "transition"));
    const double timeout = number_arg(args, "timeout", 0.1, 300).value_or(30);
    co_await settle(ctx, *tools);
    co_await confirm(ctx, *tools,
                     "Take the transition " + transition + " of the lifecycle node " + node + ".");
    const auto deadline = Clock::now() + seconds(timeout);

    const auto before = co_await call_typed<GetState>(
        ctx, ros, node + "/get_state", std::make_shared<GetState::Request>(), deadline, timeout);
    auto request = std::make_shared<ChangeState::Request>();
    // The node looks the transition up by its label from the current state.
    request->transition.label = transition;
    const auto changed =
        co_await call_typed<ChangeState>(ctx, ros, node + "/change_state", request, deadline, timeout);
    const auto after = co_await call_typed<GetState>(
        ctx, ros, node + "/get_state", std::make_shared<GetState::Request>(), deadline, timeout);
    json out{{"node", node},
             {"transition", transition},
             {"success", changed->success},
             {"from", before->current_state.label},
             {"state", after->current_state.label}};
    if (!changed->success) {
        json transitions = co_await lifecycle_transitions(ctx, ros, node, deadline, timeout);
        std::vector<std::string> labels;
        for (const json& available : transitions) {
            labels.push_back(available.at("transition").get<std::string>());
        }
        out["note"] = "The node did not take the transition. From " + after->current_state.label +
                      " it can take: " + (labels.empty() ? std::string("none") : joined(labels)) + ".";
    }
    co_return out;
}

// Interfaces.

mcp::Task<json> list_interfaces(mcp::Context& /*ctx*/, Tools /*tools*/, json args) {
    const auto package = string_arg(args, "package");
    const auto contains = string_arg(args, "contains");
    const auto kind = string_arg(args, "kind");
    if (kind && *kind != "msg" && *kind != "srv" && *kind != "action") {
        throw std::invalid_argument("kind is msg, srv or action, not " + *kind);
    }
    const auto all = installed_interfaces();
    if (!package && !contains && !kind) {
        json packages = json::object();
        for (const auto& [name, types] : all) {
            json counts = json::object();
            for (const auto& type : types) {
                const std::string type_kind = type.substr(0, type.find('/'));
                counts[type_kind] = counts.value(type_kind, 0) + 1;
            }
            packages[name] = std::move(counts);
        }
        co_return json{{"packages", std::move(packages)},
                       {"note", "Counts per package; package, kind or contains list the type names."}};
    }
    if (package && all.find(*package) == all.end()) {
        throw std::invalid_argument("The package " + *package +
                                    " has no interfaces, or is not installed; list_interfaces without "
                                    "arguments lists the packages that have some");
    }
    json types = json::array();
    std::size_t matched = 0;
    for (const auto& [name, package_types] : all) {
        if (package && name != *package) {
            continue;
        }
        for (const auto& type : package_types) {
            const std::string full = name + "/" + type;
            if ((kind && !type.starts_with(*kind + "/")) ||
                (contains && lower(full).find(lower(*contains)) == std::string::npos)) {
                continue;
            }
            if (++matched <= g_INTERFACES_SHOWN) {
                types.push_back(full);
            }
        }
    }
    json out{{"types", std::move(types)}};
    if (matched > g_INTERFACES_SHOWN) {
        out["note"] = "Showing " + std::to_string(g_INTERFACES_SHOWN) + " of " +
                      std::to_string(matched) + " types; narrow the filters.";
    }
    co_return out;
}

// Diagnosis.

/// The topic that carries diagnostics: /diagnostics_agg, from an aggregator, when something
/// publishes it, else /diagnostics; empty when nothing publishes either.
std::string diagnostics_topic(const std::function<bool(const std::string&)>& published) {
    for (const char* topic : {"/diagnostics_agg", "/diagnostics"}) {
        if (published(topic)) {
            return topic;
        }
    }
    return {};
}

/// The newest status of each component in the diagnostics @p tap heard.
std::map<std::string, diagnostic_msgs::msg::DiagnosticStatus> latest_statuses(const TopicTap& tap) {
    std::map<std::string, diagnostic_msgs::msg::DiagnosticStatus> out;
    for (const auto& sample : tap.samples()) {
        auto array = deserialize<diagnostic_msgs::msg::DiagnosticArray>(sample);
        for (auto& status : array.status) {
            out[status.name] = std::move(status);
        }
    }
    return out;
}

/// How urgent a diagnostic level is, for sorting: error, then stale, warn and ok.
int urgency(std::uint8_t level) {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    if (level == Status::OK) {
        return 0;
    }
    if (level == Status::WARN) {
        return 1;
    }
    return level == Status::STALE ? 2 : 3;
}

mcp::Task<json> doctor(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const double wait = number_arg(args, "wait", 0, 30).value_or(2);
    co_await settle(ctx, *tools);
    const auto start = Clock::now();
    const Graph graph = ros.graph();
    std::vector<Problem> problems = graph_problems(graph);
    json checked{{"nodes", graph.node_names.size()},
                 {"topics", graph.topics.size()},
                 {"services", offered_services(graph).size()}};

    // Transforms and diagnostics arrive while the lifecycle nodes are asked for their states.
    const auto published = [&graph](const std::string& topic) {
        const auto found = graph.topics.find(topic);
        return found != graph.topics.end() && !found->second.publishers.empty();
    };
    const bool transforms = published("/tf") || published("/tf_static");
    if (transforms) {
        ros.listen_to_transforms();
    }
    std::shared_ptr<TopicTap> diagnostics;
    if (const std::string topic = diagnostics_topic(published); !topic.empty()) {
        try {
            diagnostics = ros.tap(
                topic, ros.topic_type(topic, std::string("diagnostic_msgs/msg/DiagnosticArray")), 1000,
                true, QosRequest{});
        } catch (const std::exception& error) {
            problems.push_back(
                {"warning", "diagnostics", "Cannot read " + topic + ": " + error.what()});
        }
    }
    const json lifecycle = co_await lifecycle_states(ctx, ros, start + seconds(std::max(wait, 1.0)));
    co_await wait_until(ctx, start + seconds(wait), [] { return false; });

    std::vector<std::string> inactive;
    for (const json& node : lifecycle) {
        const std::string name = node.at("node");
        if (node.at("state").is_null()) {
            problems.push_back(
                {"warning", "lifecycle", name + " did not say its lifecycle state in time."});
            continue;
        }
        const std::string state = node.at("state");
        if (state == "finalized" || state == "errorprocessing") {
            problems.push_back({"warning", "lifecycle", name + " is " + state + "."});
        } else if (state != "active") {
            inactive.push_back(name + " (" + state + ")");
        }
    }
    if (!inactive.empty()) {
        problems.push_back(
            {"info", "lifecycle", "These lifecycle nodes are not active: " + joined(inactive) + "."});
    }
    checked["lifecycle_nodes"] = lifecycle.size();

    if (transforms) {
        const auto frames = parse_frames(ros.frames_yaml());
        tf_tree_json(frames, problems);
        checked["frames"] = frames.size();
    }
    if (diagnostics) {
        const auto statuses = latest_statuses(*diagnostics);
        for (const auto& [name, status] : statuses) {
            if (urgency(status.level) == 0) {
                continue;
            }
            problems.push_back({urgency(status.level) == 3 ? "error" : "warning", "diagnostics",
                                name + " reports " + diagnostic_level_name(status.level) +
                                    (status.message.empty() ? std::string() : ": " + status.message)});
        }
        checked["diagnostics"] = statuses.size();
    }
    if (ros.log_capacity() > 0) {
        std::map<std::string, std::pair<std::size_t, std::string>> errors;
        const auto now = Clock::now();
        const auto logs = ros.logs();
        for (const LogEntry& entry : logs) {
            if (entry.log.level >= rcl_interfaces::msg::Log::ERROR &&
                now - entry.received <= seconds(g_LOG_CHECK_SECONDS)) {
                auto& [count, newest] = errors[entry.log.name];
                ++count;
                newest = entry.log.msg;
            }
        }
        // The server hears only what is logged while it runs.
        const double window =
            std::min(g_LOG_CHECK_SECONDS, std::chrono::duration<double>(now - ros.started()).count());
        const std::string when =
            window < g_LOG_CHECK_SECONDS
                ? "since the server started " + number_text(std::round(window)) + " s ago"
                : std::string("in the last 5 minutes");
        for (const auto& [logger, found] : errors) {
            problems.push_back({"warning", "logs",
                                logger + " logged " + std::to_string(found.first) +
                                    (found.first == 1 ? " error " : " errors ") + when +
                                    ", the newest: " + shortened(found.second)});
        }
        checked["log_messages"] = logs.size();
        checked["log_seconds"] = std::round(window);
    }

    const auto rank = [](const Problem& problem) {
        return problem.severity == "error" ? 0 : (problem.severity == "warning" ? 1 : 2);
    };
    std::stable_sort(problems.begin(), problems.end(),
                     [&rank](const Problem& a, const Problem& b) { return rank(a) < rank(b); });
    json list = json::array();
    std::array<std::size_t, 3> counts{};
    for (const auto& problem : problems) {
        ++counts.at(static_cast<std::size_t>(rank(problem)));
        list.push_back(problem_json(problem));
    }
    json out{{"problems", std::move(list)},
             {"summary", {{"errors", counts[0]}, {"warnings", counts[1]}, {"info", counts[2]}}},
             {"checked", std::move(checked)}};
    if (problems.empty()) {
        out["note"] = "No problems found.";
    }
    co_return out;
}

mcp::Task<json> get_diagnostics(mcp::Context& ctx, Tools tools, json args) {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    Ros& ros = tools->ros;
    const std::string level = string_arg(args, "level").value_or("ok");
    // The input schema lists the levels, so the SDK refuses any other before this runs.
    const std::map<std::string, int> minimums{{"ok", 0}, {"warn", 1}, {"stale", 2}, {"error", 3}};
    const auto contains = string_arg(args, "contains");
    const bool values = bool_arg(args, "values");
    const double wait = number_arg(args, "wait", 0.5, 30).value_or(3);
    co_await settle(ctx, *tools);
    std::string topic;
    if (const auto given = string_arg(args, "topic"); given && !given->empty()) {
        topic = qualified_name(*given);
    } else {
        const json listed = ros.topics(false);
        topic = diagnostics_topic([&listed](const std::string& name) {
            return std::any_of(listed.begin(), listed.end(), [&name](const json& entry) {
                return entry.at("name") == name && entry.at("publishers").get<std::size_t>() > 0;
            });
        });
        if (topic.empty()) {
            throw RosError(
                "No node publishes /diagnostics or /diagnostics_agg. Drivers that report their "
                "status, such as through diagnostic_updater, publish /diagnostics.");
        }
    }
    const auto tap =
        ros.tap(topic, ros.topic_type(topic, std::string("diagnostic_msgs/msg/DiagnosticArray")), 1000,
                true, qos_arg(args));
    const auto start = Clock::now();
    co_await wait_until(
        ctx, start + seconds(wait), [] { return false; },
        [&]() -> std::optional<Progress> {
            const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
            return Progress{rounded(elapsed, 1), wait, std::to_string(tap->count()) + " messages"};
        });

    const auto statuses = latest_statuses(*tap);
    std::vector<const Status*> shown;
    json counts{{"ok", 0}, {"warn", 0}, {"error", 0}, {"stale", 0}};
    for (const auto& [name, status] : statuses) {
        const std::string level_name = diagnostic_level_name(status.level);
        counts[level_name] = counts[level_name].get<int>() + 1;
        if (urgency(status.level) < minimums.at(level) ||
            (contains && lower(name).find(lower(*contains)) == std::string::npos &&
             lower(status.hardware_id).find(lower(*contains)) == std::string::npos)) {
            continue;
        }
        shown.push_back(&status);
    }
    std::stable_sort(shown.begin(), shown.end(), [](const Status* a, const Status* b) {
        return urgency(a->level) > urgency(b->level);
    });
    json list = json::array();
    for (const Status* status : shown) {
        json entry{{"name", status->name},
                   {"level", diagnostic_level_name(status->level)},
                   {"message", status->message}};
        if (!status->hardware_id.empty()) {
            entry["hardware_id"] = status->hardware_id;
        }
        if (values) {
            json pairs = json::object();
            for (const auto& pair : status->values) {
                pairs[pair.key] = pair.value;
            }
            entry["values"] = std::move(pairs);
        }
        list.push_back(std::move(entry));
    }
    json out{{"topic", topic}, {"statuses", std::move(list)}, {"counts", std::move(counts)}};
    if (tap->count() == 0) {
        out["note"] = ctx.is_cancelled() ? std::string("The call was cancelled.")
                                         : "No message on " + topic + " in " + number_text(wait) +
                                               " s. topic_info shows who publishes it.";
    }
    co_return out;
}

mcp::Task<json> tf_tree(mcp::Context& ctx, Tools tools, json args) {
    Ros& ros = tools->ros;
    const double wait = number_arg(args, "wait", 0, 30).value_or(1);
    ros.listen_to_transforms();
    co_await wait_until(ctx, Clock::now() + seconds(wait), [] { return false; });
    std::vector<Problem> problems;
    json out = tf_tree_json(parse_frames(ros.frames_yaml()), problems);
    if (!problems.empty()) {
        json list = json::array();
        for (const auto& problem : problems) {
            list.push_back(problem_json(problem));
        }
        out["problems"] = std::move(list);
    }
    if (out.at("frames").empty()) {
        out["note"] = "No transforms heard on /tf or /tf_static; topic_info shows who publishes them.";
    }
    co_return out;
}

mcp::Task<json> view_graph(mcp::Context& ctx, Tools tools, json args) {
    GraphView view;
    if (const auto space = string_arg(args, "namespace"); space && !space->empty()) {
        view.space = qualified_name(*space);
    }
    if (const auto node = string_arg(args, "node"); node && !node->empty()) {
        view.node = qualified_name(*node);
    }
    view.hidden = bool_arg(args, "hidden");
    view.services = bool_arg(args, "services");
    co_await settle(ctx, *tools);
    const std::string chart = graph_mermaid(tools->ros.graph(), view);
    co_return json{
        {"content", json::array({json{{"type", "text"}, {"text", "```mermaid\n" + chart + "```"}}})}};
}

// Prompts.

std::string diagnose_node_prompt(const std::string& node, bool logs) {
    return "Find out what is wrong with the ROS 2 node " + node +
           ". Use node_info to see what it publishes, subscribes to, offers and calls; topic_info and "
           "topic_hz on its main topics to check that messages flow and that QoS matches; " +
           (logs ? "get_logs with node " + node + " and level warn for its warnings and errors; "
                 : std::string()) +
           "get_parameters for its configuration; lifecycle_state if it is a lifecycle node; and "
           "doctor for problems around it. Report the likely causes, each with its evidence, and "
           "the fixes you suggest. Do not change parameters, states or anything else without "
           "asking me first.";
}

std::string why_no_messages_prompt(const std::string& topic, bool logs) {
    return "Find out why " + topic +
           " has no messages, or not the ones expected. Use topic_info for its publishers, "
           "subscribers, types and QoS; topic_hz for whether and how often messages arrive; echo "
           "with a short timeout to see one; node_info on its publishers to see what they need "
           "themselves; " +
           (logs ? std::string("get_logs for what those nodes logged; ") : std::string()) +
           "and doctor for QoS mismatches and missing publishers. Report what you found and what "
           "would fix it, without changing anything.";
}

std::string check_tf_prompt(const std::string& source, const std::string& target) {
    const bool pair = !source.empty() && !target.empty();
    return "Check the TF tree" + (pair ? " between " + source + " and " + target : std::string()) +
           ". Use tf_tree for the frames, their parents, rates and ages" +
           (pair ? "; lookup_transform from " + source + " to " + target : std::string()) +
           "; and topic_info on /tf and /tf_static for the nodes that publish them. Explain "
           "separate trees, missing frames and transforms that stopped coming, and which node "
           "should publish what is missing.";
}

std::string robot_health_prompt() {
    return "Give me an overview of the robot's health. Run doctor, then topic_hz on the main sensor "
           "topics, and follow up on what doctor found. Summarize what works, what does not, and "
           "what to look at first.";
}

/// Completions of node, topic and frame names for the prompts' arguments and for the topic of
/// ros://topic{+topic}.
mcp::Task<mcp::CompleteResult> complete(Tools tools, mcp::CompleteParams params) {
    const std::string& argument = params.argument.name;
    const bool prompt = std::holds_alternative<mcp::PromptReference>(params.ref);
    const bool topic_template =
        !prompt && std::get<mcp::ResourceTemplateReference>(params.ref).uri == g_TOPIC_URI + "{+topic}";
    std::vector<std::string> names;
    try {
        Ros& ros = tools->ros;
        if (prompt && argument == "node") {
            names = ros.nodes().get<std::vector<std::string>>();
        } else if ((prompt || topic_template) && argument == "topic") {
            for (const json& topic : ros.topics(false)) {
                names.push_back(topic.at("name"));
            }
        } else if (prompt && (argument == "source" || argument == "target")) {
            names = ros.frames();
        }
    } catch (const std::exception&) {
        // The graph can change while it is read; offer nothing this time.
    }
    const std::string typed = lower(params.argument.value);
    std::vector<std::string> matching;
    for (const auto& name : names) {
        const std::string plain = lower(name);
        if (plain.starts_with(typed) || (!typed.starts_with("/") && plain.starts_with("/" + typed))) {
            matching.push_back(name);
        }
    }
    mcp::CompleteResult result;
    result.completion.total = static_cast<std::int64_t>(matching.size());
    result.completion.hasMore = matching.size() > g_MAX_COMPLETIONS;
    if (matching.size() > g_MAX_COMPLETIONS) {
        matching.resize(g_MAX_COMPLETIONS);
    }
    result.completion.values = std::move(matching);
    co_return result;
}

// Started programs.

json launchables_json(const Launchables& found) {
    return json{{"executables", found.executables}, {"launch_files", found.launch_files}};
}

mcp::Task<json> list_launchables(mcp::Context& /*ctx*/, Tools /*tools*/, json args) {
    if (const auto package = string_arg(args, "package"); package && !package->empty()) {
        json out = launchables_json(launchables_of(*package));
        out["package"] = *package;
        co_return out;
    }
    const auto contains = string_arg(args, "contains");
    const std::string wanted = contains ? lower(*contains) : std::string();
    const auto matches = [&wanted](const std::string& name) {
        return lower(name).find(wanted) != std::string::npos;
    };
    std::map<std::string, Launchables> shown;
    std::size_t names = 0;
    for (auto& [package, found] : installed_launchables()) {
        if (!wanted.empty() && !matches(package)) {
            // Keep only the names that match.
            std::erase_if(found.executables, [&](const std::string& name) { return !matches(name); });
            std::erase_if(found.launch_files, [&](const std::string& name) { return !matches(name); });
            if (found.executables.empty() && found.launch_files.empty()) {
                continue;
            }
        }
        names += found.executables.size() + found.launch_files.size();
        shown[package] = std::move(found);
    }
    json packages = json::object();
    if (wanted.empty() && names > g_LAUNCHABLES_SHOWN) {
        for (const auto& [package, found] : shown) {
            packages[package] = {{"executables", found.executables.size()},
                                 {"launch_files", found.launch_files.size()}};
        }
        co_return json{{"packages", std::move(packages)},
                       {"note", "Counts per package; package or contains list the names."}};
    }
    for (const auto& [package, found] : shown) {
        packages[package] = launchables_json(found);
    }
    json out{{"packages", std::move(packages)}};
    if (shown.empty()) {
        out["note"] = contains ? "Nothing matches " + *contains + "."
                               : std::string("No installed package has executables or launch files.");
    }
    co_return out;
}

json process_json(const RosTools::Shared::Started& started, std::size_t lines) {
    Process& process = *started.process;
    const bool running = process.running();
    const bool alive = process.alive();
    json out{
        {"id", started.id},
        {"kind", started.kind},
        {"package", started.package},
        {started.kind == "launch" ? "file" : (started.kind == "run" ? "executable" : "bag"),
         started.target},
        {"command", joined(started.command, " ")},
        {"pid", process.pid()},
        {"status",
         running ? "running" : (alive ? "exited, with processes it started still running" : "exited")},
        {"started_seconds_ago",
         rounded(std::chrono::duration<double>(Clock::now() - started.started).count(), 1)},
        {"output_lines", process.output_count()}};
    if (const auto code = process.exit_code()) {
        out["exit_code"] = *code;
    }
    out["output"] = process.output(lines);
    return out;
}

/// Starts @p command and keeps it under a new ID.
RosTools::Shared::Started spawn(RosTools::Shared& tools, std::string kind, std::string package,
                                std::string target, const std::vector<std::string>& command,
                                std::shared_ptr<RecorderStop> recorder = nullptr) {
    tools.check_room();
    RosTools::Shared::Started started{{},
                                      std::move(kind),
                                      std::move(package),
                                      std::move(target),
                                      command,
                                      Clock::now(),
                                      std::make_shared<Process>(command),
                                      std::move(recorder)};
    started.id = tools.add_process(started);
    return started;
}

mcp::Task<json> start_program(mcp::Context& ctx, Tools tools, std::string kind, std::string package,
                              std::string target, std::vector<std::string> command, double watch,
                              std::shared_ptr<RecorderStop> recorder = nullptr) {
    const auto started = spawn(*tools, std::move(kind), std::move(package), std::move(target), command,
                               std::move(recorder));
    // Watch it for a moment, so that a program that fails at once shows why.
    Process& process = *started.process;
    co_await wait_until(ctx, Clock::now() + seconds(watch), [&process] { return !process.running(); });
    if (!process.running()) {
        // Its last output may still be in the pipe; processes it started can keep that open.
        co_await wait_until(ctx, Clock::now() + std::chrono::milliseconds(500),
                            [&process] { return process.output_ended(); });
    }
    json out = process_json(started, 20);
    out["note"] =
        process.running()
            ? std::string("It runs on: list_processes shows its output, and stop_process stops it.")
            : std::string("It has exited already; its output says why.");
    co_return out;
}

mcp::Task<json> launch(mcp::Context& ctx, Tools tools, json args) {
    const std::string package = required_string(args, "package");
    const std::string file = required_string(args, "file");
    tools->access.check("launch", "/" + package);
    check_launch_file(package, file);
    std::vector<std::string> command{"ros2", "launch", package, file};
    if (const auto it = args.find("arguments"); it != args.end() && it->is_object()) {
        for (const auto& [name, value] : it->items()) {
            // A name starting with '-' would reach ros2 launch as an option of its own.
            if (name.empty() || name.front() == '-' || name.find_first_of(" :=") != std::string::npos) {
                throw std::invalid_argument("'" + name + "' is not a launch argument name");
            }
            command.push_back(name +
                              ":=" + (value.is_string() ? value.get<std::string>() : value.dump()));
        }
    }
    const double watch = number_arg(args, "watch", 0, 60).value_or(3);
    co_await confirm(ctx, *tools, "Start " + joined(command, " "));
    co_return co_await start_program(ctx, tools, "launch", package, file, std::move(command), watch);
}

mcp::Task<json> run_executable(mcp::Context& ctx, Tools tools, json args) {
    const std::string package = required_string(args, "package");
    const std::string executable = required_string(args, "executable");
    tools->access.check("run", "/" + package);
    [[maybe_unused]] const auto path = find_executable(package, executable);
#ifdef _WIN32
    // ros2 run knows how to start each kind of executable on Windows, and the job the server puts
    // it in stops the executable with it.
    std::vector<std::string> command{"ros2", "run", package, executable};
#else
    // Started directly, the node gets the interrupt that the server's exit sends to the program
    // (see Process); ros2 run would get it instead and keep waiting for the node.
    std::vector<std::string> command{path.string()};
#endif
    if (const auto it = args.find("arguments"); it != args.end() && it->is_array()) {
        for (const json& arg : *it) {
            if (!arg.is_string()) {
                throw std::invalid_argument("arguments are strings, such as \"--ros-args\"");
            }
            command.push_back(arg.get<std::string>());
        }
    }
    const double watch = number_arg(args, "watch", 0, 60).value_or(3);
    co_await confirm(ctx, *tools, "Start " + joined(command, " "));
    co_return co_await start_program(ctx, tools, "run", package, executable, std::move(command), watch);
}

RosTools::Shared::Started started_program(RosTools::Shared& tools, const std::string& id) {
    auto started = tools.process(id);
    if (!started) {
        throw std::invalid_argument("There is no started program " + id +
                                    "; list_processes lists them");
    }
    return std::move(*started);
}

mcp::Task<json> list_processes(mcp::Context& /*ctx*/, Tools tools, json args) {
    if (const auto id = string_arg(args, "id"); id && !id->empty()) {
        const std::size_t lines = count_arg(args, "lines", 0, 500).value_or(50);
        co_return process_json(started_program(*tools, *id), lines);
    }
    const std::size_t lines = count_arg(args, "lines", 0, 500).value_or(5);
    json processes = json::array();
    for (const auto& started : tools->processes()) {
        processes.push_back(process_json(started, lines));
    }
    co_return json{{"processes", std::move(processes)}};
}

/// Stops @p process as Ctrl-C does, waiting @p timeout seconds, then in harder ways what is left.
/// Returns the way that stopped it: interrupt, terminate or kill; empty when the call was
/// cancelled first.
mcp::Task<std::string> stop(mcp::Context& ctx, Process& process, double timeout) {
    const auto gone = [&process] { return !process.alive(); };
    if (process.interrupt() && co_await wait_until(ctx, Clock::now() + seconds(timeout), gone)) {
        co_return std::string("interrupt");
    }
    if (ctx.is_cancelled()) {
        co_return std::string();
    }
    process.terminate();
    if (co_await wait_until(ctx, Clock::now() + std::chrono::seconds(3), gone)) {
        co_return std::string("terminate");
    }
    if (ctx.is_cancelled()) {
        co_return std::string();
    }
    process.kill();
    co_await wait_until(ctx, Clock::now() + std::chrono::seconds(2), gone);
    co_return std::string("kill");
}

/// Stops @p started as stop() does. A recording's recorder is first asked, for at most @p timeout
/// seconds, to stop recording, which finishes the bag.
mcp::Task<std::string> stop_started(mcp::Context& ctx, RosTools::Shared::Started started,
                                    double timeout) {
    if (started.recorder && started.process->running()) {
        co_await wait_until(ctx, Clock::now() + seconds(timeout),
                            [&started] { return started.recorder->done(); });
    }
    co_return co_await stop(ctx, *started.process, timeout);
}

mcp::Task<json> stop_process(mcp::Context& ctx, Tools tools, json args) {
    const auto started = started_program(*tools, required_string(args, "id"));
    // A recording reads topics, which --allow does not limit.
    if (started.kind != "bag") {
        tools->access.check("stop programs of", "/" + started.package);
    }
    const double timeout = number_arg(args, "timeout", 1, 120).value_or(10);
    Process& process = *started.process;
    if (!process.alive()) {
        json out = process_json(started, 20);
        out["note"] = "It had already exited.";
        co_return out;
    }
    const std::string how = co_await stop_started(ctx, started, timeout);
    json out = process_json(started, 20);
    if (!how.empty()) {
        out["stopped_by"] = how;
    }
    if (process.alive()) {
        out["note"] = ctx.is_cancelled()
                          ? std::string("The call was cancelled before the program stopped.")
                          : std::string("Some of its processes are still running.");
    }
    co_return out;
}

// Bags.

/// The bag named @p name in the bag directory. Names are plain, such as drive_1.
std::filesystem::path bag_path(const RosTools::Shared& tools, const std::string& name) {
    const bool plain =
        !name.empty() && name.front() != '.' && std::all_of(name.begin(), name.end(), [](char c) {
            return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '-' || c == '.';
        });
    if (!plain) {
        throw std::invalid_argument("'" + name +
                                    "' is not a bag name: letters, digits, '_', '-' and '.', such as "
                                    "drive_1");
    }
    return tools.bag_dir / name;
}

/// Runs @p command to its end, for at most @p timeout seconds, and returns its output; throws
/// when it fails.
mcp::Task<std::vector<std::string>> run_to_end(mcp::Context& ctx, std::vector<std::string> command,
                                               double timeout) {
    Process process(command);
    const bool ended = co_await wait_until(ctx, Clock::now() + seconds(timeout), [&process] {
        return !process.alive() && process.output_ended();
    });
    if (!ended) {
        process.kill();
        throw RosError(joined(command, " ") + " did not finish: " + stopped(ctx, timeout));
    }
    auto lines = process.output(500);
    if (process.exit_code().value_or(1) != 0) {
        throw RosError(joined(command, " ") + " failed: " + joined(lines, "\n"));
    }
    co_return lines;
}

/// A bag name from the current local time, such as bag_20261203_141500.
std::string timestamped_bag_name() {
    const std::time_t now = std::time(nullptr);
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local, &now);
#else
    localtime_r(&now, &local);
#endif
    std::array<char, 32> text{};
    const std::size_t size = std::strftime(text.data(), text.size(), "bag_%Y%m%d_%H%M%S", &local);
    return std::string(text.data(), size);
}

mcp::Task<json> bag_record(mcp::Context& ctx, Tools tools, json args) {
    std::vector<std::string> topics;
    if (const auto it = args.find("topics"); it != args.end() && it->is_array()) {
        for (const json& name : *it) {
            if (name.is_string() && !name.get<std::string>().empty()) {
                const std::string qualified = qualified_name(name.get<std::string>());
                if (std::find(topics.begin(), topics.end(), qualified) == topics.end()) {
                    topics.push_back(qualified);
                }
            }
        }
    }
    const bool all = bool_arg(args, "all");
    if (all == !topics.empty()) {
        throw std::invalid_argument("Give topics, or all: true to record every topic");
    }
    const auto given = string_arg(args, "name");
    std::string name = given.value_or(timestamped_bag_name());
    std::error_code error;
    // Two recordings started within a second get the same time in their names.
    for (int k = 2; !given && std::filesystem::exists(bag_path(*tools, name), error); ++k) {
        name = timestamped_bag_name() + "_" + std::to_string(k);
    }
    const auto path = bag_path(*tools, name);
    if (std::filesystem::exists(path, error)) {
        throw std::invalid_argument("There is a bag named " + name + " in " + tools->bag_dir.string() +
                                    " already; give another name");
    }
    const auto duration = number_arg(args, "duration", 0.5, 86400);
    const std::string recorder = tools->recorder_name();
    std::vector<std::string> command{"ros2", "bag", "record", "--output", path.string()};
    command.insert(command.end(), {"--node-name", recorder});
    if (all) {
        command.emplace_back("--all-topics");
    } else {
        command.emplace_back("--topics");
        command.insert(command.end(), topics.begin(), topics.end());
    }
    co_await confirm(ctx, *tools,
                     "Record " + (all ? std::string("every topic") : joined(topics)) +
                         " into the bag " + path.string() +
                         (duration ? " for " + number_text(*duration) + " s"
                                   : std::string(", until stop_process stops it")));
    std::filesystem::create_directories(tools->bag_dir, error);
    auto stopper = std::make_shared<RecorderStop>(tools->ros, recorder);
    if (!duration) {
        co_return co_await start_program(ctx, tools, "bag", "ros2bag", name, command, 3,
                                         std::move(stopper));
    }

    const auto started = spawn(*tools, "bag", "ros2bag", name, command, std::move(stopper));
    Process& process = *started.process;
    // The recorder takes a moment to start; the duration counts from when it says it records.
    co_await wait_until(ctx, Clock::now() + seconds(15), [&process] {
        const auto lines = process.output(200);
        return !process.running() ||
               std::any_of(lines.begin(), lines.end(), [](const std::string& line) {
                   return line.find("Recording...") != std::string::npos;
               });
    });
    const auto begun = Clock::now();
    co_await wait_until(
        ctx, begun + seconds(*duration), [&process] { return !process.running(); },
        [&]() -> std::optional<Progress> {
            const double elapsed = std::chrono::duration<double>(Clock::now() - begun).count();
            return Progress{rounded(elapsed, 1), duration, "Recording"};
        });
    std::string how;
    if (process.alive()) {
        how = co_await stop_started(ctx, started, 10);
    }
    co_await wait_until(ctx, Clock::now() + std::chrono::milliseconds(500),
                        [&process] { return process.output_ended(); });
    json out = process_json(started, 20);
    out["path"] = path.string();
    if (!how.empty()) {
        out["stopped_by"] = how;
    }
    if (std::filesystem::exists(path / "metadata.yaml", error)) {
        try {
            std::vector<std::string> info_command{"ros2", "bag", "info", path.string()};
            std::vector<std::string> info = co_await run_to_end(ctx, std::move(info_command), 30);
            out["info"] = std::move(info);
        } catch (const std::exception& failure) {
            out["note"] = std::string("bag_info cannot read it: ") + failure.what();
        }
    } else {
        out["note"] = "The recorder did not finish the bag; its output says why.";
    }
    co_return out;
}

mcp::Task<json> bag_info(mcp::Context& ctx, Tools tools, json args) {
    const auto name = string_arg(args, "name");
    std::error_code error;
    if (!name || name->empty()) {
        std::vector<json> bags;
        for (std::filesystem::directory_iterator it(tools->bag_dir, error), end; !error && it != end;
             it.increment(error)) {
            std::error_code ignored;
            if (!it->is_directory(ignored) ||
                !std::filesystem::exists(it->path() / "metadata.yaml", ignored)) {
                continue;
            }
            std::uintmax_t bytes = 0;
            for (std::filesystem::directory_iterator file(it->path(), ignored), last;
                 !ignored && file != last; file.increment(ignored)) {
                if (const auto size = file->file_size(ignored); !ignored) {
                    bytes += size;
                }
            }
            bags.push_back(json{{"name", it->path().filename().string()}, {"bytes", bytes}});
        }
        std::sort(bags.begin(), bags.end(),
                  [](const json& a, const json& b) { return a.at("name") < b.at("name"); });
        co_return json{{"directory", tools->bag_dir.string()}, {"bags", bags}};
    }
    const auto path = bag_path(*tools, *name);
    if (!std::filesystem::exists(path, error)) {
        throw std::invalid_argument("There is no bag " + *name + " in " + tools->bag_dir.string() +
                                    "; bag_info without a name lists the bags there");
    }
    std::vector<std::string> info_command{"ros2", "bag", "info", path.string()};
    std::vector<std::string> info = co_await run_to_end(ctx, std::move(info_command), 30);
    co_return json{{"bag", *name}, {"path", path.string()}, {"info", std::move(info)}};
}

}  // namespace

// Resources: ros://graph, and the latest message of each topic as ros://topic{+topic}.

struct RosTools::Watches : std::enable_shared_from_this<RosTools::Watches> {
    Watches(mcp::Server& server_ref, Ros& ros_ref, Spawn spawn_fn, const Options& options)
        : server(server_ref),
          ros(ros_ref),
          spawn(std::move(spawn_fn)),
          resource_wait(options.resource_wait),
          notify_interval(seconds(options.notify_interval)) {}

    struct Watch {
        std::size_t subscribers = 0;
        std::shared_ptr<TopicTap> tap;
    };

    /// The topic a ros://topic URI names.
    static std::optional<std::string> topic_of(const std::string& uri) {
        if (!uri.starts_with(g_TOPIC_URI + "/") || uri.size() <= g_TOPIC_URI.size() + 1) {
            return std::nullopt;
        }
        return qualified_name(uri.substr(g_TOPIC_URI.size()));
    }

    /// The tap of the watched @p uri, created if the watch has none, for example because the topic
    /// was unknown when the client subscribed.
    std::shared_ptr<TopicTap> tap(const std::string& uri) {
        const std::lock_guard lock(mutex);
        const auto found = by_uri.find(uri);
        if (found == by_uri.end()) {
            return nullptr;
        }
        if (!found->second.tap) {
            found->second.tap = make_tap(uri);
        }
        return found->second.tap;
    }

    void subscribe(const std::string& uri) {
        if (!topic_of(uri)) {
            return;
        }
        const std::lock_guard lock(mutex);
        Watch& watch = by_uri[uri];
        ++watch.subscribers;
        if (!watch.tap) {
            watch.tap = make_tap(uri);
        }
    }

    void unsubscribe(const std::string& uri) {
        const std::lock_guard lock(mutex);
        const auto found = by_uri.find(uri);
        if (found != by_uri.end() && --found->second.subscribers == 0) {
            by_uri.erase(found);
        }
    }

    /// Stops watching and waits for in-flight notifications, which reference the server.
    void close() {
        {
            const std::lock_guard lock(notice_mutex);
            open = false;
        }
        {
            const std::lock_guard lock(mutex);
            by_uri.clear();
        }
        std::unique_lock lock(notice_mutex);
        notices_idle.wait_for(lock, g_CLOSE_WAIT, [this] { return notices == 0; });
    }

    void notice_done() {
        const std::lock_guard lock(notice_mutex);
        --notices;
        notices_idle.notify_all();
    }

    mcp::Server& server;
    Ros& ros;
    Spawn spawn;
    const double resource_wait;
    const Clock::duration notify_interval;
    std::mutex mutex;
    std::map<std::string, Watch> by_uri;
    std::mutex notice_mutex;
    std::condition_variable notices_idle;
    bool open = true;
    std::size_t notices = 0;

   private:
    static mcp::Task<void> notify(std::shared_ptr<Watches> watches, std::string uri) {
        try {
            co_await watches->server.notify_resource_updated(uri);
        } catch (const std::exception&) {
            // The session is closed; the notification is dropped.
        }
        watches->notice_done();
    }

    std::shared_ptr<TopicTap> make_tap(const std::string& uri) {
        try {
            const std::string topic = *topic_of(uri);
            auto tap = ros.tap(topic, ros.topic_type(topic, std::nullopt), 1, true, {});
            // Notify subscribers of new messages, at most once per notify_interval.
            auto last = std::make_shared<std::pair<std::mutex, Clock::time_point>>();
            tap->on_message([self = weak_from_this(), uri, last] {
                const auto watches = self.lock();
                if (!watches) {
                    return;
                }
                {
                    const std::lock_guard lock(last->first);
                    const auto now = Clock::now();
                    if (last->second != Clock::time_point{} &&
                        now - last->second < watches->notify_interval) {
                        return;
                    }
                    last->second = now;
                }
                {
                    const std::lock_guard lock(watches->notice_mutex);
                    if (!watches->open) {
                        return;
                    }
                    ++watches->notices;
                }
                try {
                    watches->spawn(notify(watches, uri));
                } catch (const std::exception&) {
                    watches->notice_done();
                }
            });
            return tap;
        } catch (const std::exception& error) {
            std::cerr << "mcp-ros2: cannot watch " << uri << " yet: " << error.what() << "\n";
            return nullptr;
        }
    }
};

namespace {

mcp::Task<mcp::ReadResourceResult> read_topic(mcp::Context& ctx,
                                              std::shared_ptr<RosTools::Watches> watches,
                                              std::string uri) {
    Ros& ros = watches->ros;
    json body;
    try {
        const auto topic = RosTools::Watches::topic_of(uri);
        if (!topic) {
            throw std::invalid_argument(
                "A topic resource is ros://topic/<name>, such as ros://topic/odom");
        }
        auto tap = watches->tap(uri);
        if (!tap || !tap->latest()) {
            tap = ros.tap(*topic, ros.topic_type(*topic, std::nullopt), 1, true, {});
            co_await wait_until(ctx, Clock::now() + seconds(watches->resource_wait),
                                [&tap] { return tap->count() > 0; });
        }
        body = json{{"topic", *topic}, {"type", tap->type()->name}};
        if (const auto latest = tap->latest()) {
            body["message"] = ros.message_json(*tap, *latest, ros.limits());
        } else {
            body["message"] = nullptr;
            body["note"] = "No message within " + number_text(watches->resource_wait) + " s";
        }
    } catch (const std::exception& error) {
        body = json{{"error", error.what()}};
    }
    mcp::TextResourceContents content;
    content.uri = uri;
    content.text = body.dump(2);
    content.mimeType = "application/json";
    mcp::ReadResourceResult result;
    result.contents.emplace_back(std::move(content));
    co_return result;
}

}  // namespace

RosTools::RosTools(mcp::Server& server, Ros& ros, const Options& options, Spawn spawn)
    : shared_(std::make_shared<Shared>(ros, options)),
      watches_(std::make_shared<Watches>(server, ros, std::move(spawn), options)) {
    server.set_instructions(server_instructions(options));
    const auto add = [&server, tools = shared_](const mcp::Tool& definition,
                                                mcp::Task<json> (*run)(mcp::Context&, Tools, json)) {
        server.add_tool(definition,
                        [tools, run](mcp::Context& ctx, const json& args) -> mcp::Task<json> {
                            return run(ctx, tools, args);
                        });
    };
    // Tools whose handlers return a complete CallToolResult, such as one with an image.
    const auto add_raw = [&server, tools = shared_](
                             const mcp::Tool& definition,
                             mcp::Task<json> (*run)(mcp::Context&, Tools, json)) {
        server.add_raw_tool(definition,
                            [tools, run](mcp::Context& ctx, const json& args) -> mcp::Task<json> {
                                return run(ctx, tools, args);
                            });
    };
    const auto add_query = [&server, tools = shared_](const mcp::Tool& definition, GraphQuery query) {
        server.add_tool(
            definition,
            [tools, query = std::move(query)](mcp::Context& ctx, const json& args) -> mcp::Task<json> {
                return query_graph(ctx, tools, query, args);
            });
    };

    // The graph.
    add_query(
        tool("list_nodes", "List nodes", "The nodes running in the ROS graph, by fully qualified name.",
             object_schema(json::object()), g_READS),
        [&ros](const json&) { return json{{"nodes", ros.nodes()}}; });
    add_query(
        tool("list_topics", "List topics",
             "The topics in use, with their message types and how many publishers and "
             "subscribers each has.",
             object_schema({{"hidden", property("boolean",
                                                "Also list hidden topics, such as those that make up "
                                                "actions (default false)")}}),
             g_READS),
        [&ros](const json& args) { return json{{"topics", ros.topics(bool_arg(args, "hidden"))}}; });
    add_query(
        tool(
            "list_services", "List services",
            "The services offered, with their types. Every node's parameter and type "
            "description services are left out unless all is true.",
            object_schema({{"hidden", property("boolean", "Also list hidden services (default false)")},
                           {"all", property("boolean",
                                            "Also list every node's parameter and type description "
                                            "services (default false)")}}),
            g_READS),
        [&ros](const json& args) {
            return json{{"services", ros.services(bool_arg(args, "hidden"), bool_arg(args, "all"))}};
        });
    add_query(tool("list_actions", "List actions", "The actions offered, with their types.",
                   object_schema(json::object()), g_READS),
              [&ros](const json&) { return json{{"actions", ros.actions()}}; });
    add_query(
        tool("node_info", "Describe a node",
             "What a node publishes and subscribes to, the services and actions it offers, "
             "and those it uses.",
             object_schema({{"node", property("string", "The node, such as /turtlesim")}}, {"node"}),
             g_READS),
        [&ros](const json& args) { return ros.node_info(required_string(args, "node")); });
    add_query(
        tool("topic_info", "Describe a topic",
             "Who publishes and subscribes to a topic, with each one's QoS. Use it when "
             "echo hears nothing: a reliable subscriber hears no best-effort publisher, "
             "and a transient-local one no volatile publisher.",
             object_schema({{"topic", property("string", "The topic, such as /odom")}}, {"topic"}),
             g_READS),
        [&ros](const json& args) { return ros.topic_info(required_string(args, "topic")); });
    server.add_tool(
        tool("describe_interface", "Describe a type",
             "The fields of a message, service or action type, nested types expanded, "
             "with each field's type and array bounds. Use it to write the JSON for "
             "publish, call_service and send_action_goal.",
             object_schema({{"type", property("string",
                                              "The type, such as geometry_msgs/msg/Twist, "
                                              "std_srvs/srv/SetBool or nav2_msgs/action/"
                                              "NavigateToPose; the middle part may be left out")}},
                           {"type"}),
             g_READS),
        [&ros](const json& args) { return ros.describe_interface(required_string(args, "type")); });

    // Topics.
    add(tool("echo", "Read messages",
             "Waits for the next messages on a topic, or on several, and returns them as JSON. With "
             "duration it listens that long and returns what arrived. Arrays longer than max_array "
             "come back as {length, head}. field picks part of each message, such as "
             "pose.pose.position.",
             object_schema(
                 {{"topic", property("string", "The topic, such as /odom")},
                  {"topics",
                   {{"type", "array"},
                    {"items", {{"type", "string"}}},
                    {"minItems", 1},
                    {"maxItems", g_MAX_ECHO_TOPICS},
                    {"description", "Several topics to read at once, instead of topic"}}},
                  {"type", property("string", "The message type, when no node uses the topic yet")},
                  {"count",
                   bounded_property("integer", 1, 100,
                                    "How many messages to wait for on each topic (default 1); with "
                                    "duration, the most to return of each, the newest (default 100)")},
                  {"duration", bounded_property("number", 0.1, 300,
                                                "Listen this many seconds and return what arrived")},
                  {"timeout", bounded_property("number", 0.1, 300,
                                               "Seconds to wait without duration (default 5)")},
                  {"field", property("string",
                                     "A dotted path into each message, such as "
                                     "pose.position or ranges.0")},
                  {"max_array",
                   {{"type", "integer"},
                    {"minimum", 1},
                    {"description", "Show at most this many values of each array"}}},
                  {"qos", qos_property()}}),
             g_READS),
        echo);
    add(tool("topic_hz", "Measure a topic",
             "Listens to a topic for a while and reports its message rate, the spread of the time "
             "between messages, and its bandwidth.",
             object_schema(
                 {{"topic", property("string", "The topic, such as /scan")},
                  {"type", property("string", "The message type, when no node uses the topic yet")},
                  {"seconds", bounded_property("number", 0.5, 60, "How long to listen (default 5)")},
                  {"qos", qos_property()}},
                 {"topic"}),
             g_READS),
        topic_hz);

    // Transforms.
    add(tool("lookup_transform", "Look up a transform",
             "The newest transform from source_frame to target_frame from /tf and /tf_static: "
             "translation, rotation as a quaternion and as roll, pitch and yaw in degrees, and its "
             "age.",
             object_schema(
                 {{"target_frame", property("string", "The frame to express the pose in, such as map")},
                  {"source_frame",
                   property("string", "The frame whose pose to look up, such as base_link")},
                  {"timeout",
                   bounded_property("number", 0, 60, "Seconds to wait for the transform (default 2)")}},
                 {"target_frame", "source_frame"}),
             g_READS),
        lookup_transform);

    // Parameters.
    add(tool("get_parameters", "Read parameters",
             "The parameters of a node and their values and, where the node gives them, their "
             "descriptions, allowed ranges and whether they are read-only.",
             object_schema({{"node", property("string", "The node, such as /turtlesim")},
                            {"names", string_list_property("The parameters to read (default: all)")},
                            {"timeout", bounded_property("number", 0.1, 60,
                                                         "Seconds to wait for the node (default 5)")}},
                           {"node"}),
             g_READS),
        get_parameters);

    // Pictures.
    const json timeout_property =
        bounded_property("number", 0.1, 300, "Seconds to wait for a message (default 5)");
    const json max_size_property = bounded_property(
        "integer", 16, 4096,
        "Scale the picture down so that its longer side is at most this (default 1024)");
    add_raw(tool("view_image", "View a camera image",
                 "The next image on a sensor_msgs/msg/Image or CompressedImage topic, as an image you "
                 "can see. Raw images become PNG, scaled down to max_size; depth images (16UC1, 32FC1) "
                 "are shown nearer brighter, with their range in the text. Compressed images come as "
                 "published.",
                 object_schema({{"topic", property("string", "The topic, such as /camera/image_raw")},
                                {"max_size", max_size_property},
                                {"timeout", timeout_property},
                                {"qos", qos_property()}},
                               {"topic"}),
                 g_READS),
            view_image);
    add_raw(tool("view_map", "View a map",
                 "The next nav_msgs/msg/OccupancyGrid on a topic, such as a SLAM map or a costmap, as "
                 "an image: free white, occupied black, unknown light blue, with +y up. The text gives "
                 "the meters per pixel and the origin, to turn pixels into map coordinates.",
                 object_schema({{"topic", property("string", "The topic (default /map)")},
                                {"max_size", max_size_property},
                                {"timeout", timeout_property},
                                {"qos", qos_property()}}),
                 g_READS),
            view_map);
    add_raw(
        tool("view_point_cloud", "View a point cloud",
             "The next sensor_msgs/msg/PointCloud2 on a topic, seen from above in its own frame "
             "as an image: +x up, +y left, the frame origin at the white cross in the middle, "
             "colored by height from blue to red.",
             object_schema(
                 {{"topic", property("string", "The topic, such as /points")},
                  {"range",
                   bounded_property("number", 0.5, 1000,
                                    "Meters shown in each direction from the origin (default 10)")},
                  {"size", bounded_property("integer", 64, 2048,
                                            "Side of the square image in pixels (default 512)")},
                  {"z_min", property("number", "Leave out points lower than this, such as the floor")},
                  {"z_max", property("number", "Leave out points higher than this, such as a ceiling")},
                  {"timeout", timeout_property},
                  {"qos", qos_property()}},
                 {"topic"}),
             g_READS),
        view_point_cloud);

    // Logs.
    if (options.log_buffer > 0) {
        add(tool(
                "get_logs", "Read logs",
                "Log messages the nodes sent to /rosout since this server started, newest last, "
                "filtered by level, node and text. Use it to find out why something failed.",
                object_schema(
                    {{"level",
                      {{"type", "string"},
                       {"enum", {"debug", "info", "warn", "error", "fatal"}},
                       {"description", "The lowest level to return (default info)"}}},
                     {"node", property("string",
                                       "A node, such as /controller_server, or part of a logger name")},
                     {"contains", property("string", "Only messages containing this text")},
                     {"seconds", bounded_property("number", 0.1, 86400,
                                                  "Only messages from the last this many seconds")},
                     {"limit",
                      bounded_property("integer", 1, 1000,
                                       "The most messages to return, the newest (default 50)")}}),
                g_READS),
            get_logs);
    }

    // Lifecycle nodes and interface types.
    add(tool(
            "lifecycle_state", "Read lifecycle states",
            "The state of a lifecycle (managed) node, such as inactive or active, and the "
            "transitions it can take from there. Without node, the state of every lifecycle node.",
            object_schema({{"node", property("string", "The node, such as /controller_server")},
                           {"timeout", bounded_property("number", 0.1, 60,
                                                        "Seconds to wait for the nodes (default 5)")}}),
            g_READS),
        lifecycle_state);
    add(tool("list_interfaces", "List interface types",
             "The installed message, service and action types. Without arguments, how many each "
             "package has; with package, kind or contains, their names, for describe_interface.",
             object_schema(
                 {{"package", property("string", "Only this package's types, such as nav_msgs")},
                  {"kind",
                   {{"type", "string"},
                    {"enum", {"msg", "srv", "action"}},
                    {"description", "Only messages, services or actions"}}},
                  {"contains", property("string", "Only types whose name contains this")}}),
             g_READS),
        list_interfaces);

    // Diagnosis.
    const std::string doctor_text =
        std::string(
            "Looks for common problems at once: nodes that share a name, topics used with "
            "several types, publishers and subscribers whose QoS keeps them apart, clients "
            "without a server, separate or stale TF trees, lifecycle nodes that are not "
            "active, ") +
        (options.log_buffer > 0 ? "diagnostics that are not ok, and errors logged in the last 5 "
                                  "minutes while the server ran. "
                                : "and diagnostics that are not ok. ") +
        "Subscriptions to topics nobody publishes come as information, since an idle input such as "
        "/cmd_vel is normal. A good first step when something does not work.";
    add(tool("doctor", "Check the system", doctor_text,
             object_schema(
                 {{"wait",
                   bounded_property("number", 0, 30,
                                    "Seconds to listen to transforms and diagnostics (default 2)")}}),
             g_READS),
        doctor);
    add(tool("get_diagnostics", "Read diagnostics",
             "The newest status of each component on /diagnostics_agg, or else /diagnostics: ok, "
             "warn, error or stale, with its message, most urgent first. This is the hardware "
             "status that drivers report, as rqt_robot_monitor shows it.",
             object_schema(
                 {{"level",
                   {{"type", "string"},
                    {"enum", {"ok", "warn", "stale", "error"}},
                    {"description", "The least urgent level to return (default ok, all)"}}},
                  {"contains", property("string",
                                        "Only components whose name or hardware id "
                                        "contains this")},
                  {"values", property("boolean", "Also each component's key values (default false)")},
                  {"topic", property("string", "The topic to read instead, such as /diagnostics")},
                  {"wait", bounded_property("number", 0.5, 30, "Seconds to listen (default 3)")},
                  {"qos", qos_property()}}),
             g_READS),
        get_diagnostics);
    add(tool("tf_tree", "Show the TF tree",
             "The coordinate frames heard of on /tf and /tf_static as a tree: each frame's parent "
             "and, for moving frames, the rate and age of its transforms. Points out separate trees "
             "and transforms that stopped coming. The first call listens for wait seconds.",
             object_schema(
                 {{"wait", bounded_property("number", 0, 30, "Seconds to listen first (default 1)")}}),
             g_READS),
        tf_tree);
    add_raw(
        tool("view_graph", "Draw the graph",
             "The nodes and the topics between them, from publishers to subscribers, as a "
             "Mermaid flowchart. /rosout, /parameter_events and hidden topics are left out "
             "unless hidden is true.",
             object_schema({{"namespace", property("string",
                                                   "Only the nodes in this namespace, such as "
                                                   "/robot1")},
                            {"node", property("string", "Only this node and the nodes it talks to")},
                            {"services", property("boolean",
                                                  "Also services, from their clients to their "
                                                  "servers (default false)")},
                            {"hidden", property("boolean",
                                                "Also hidden topics, /rosout and "
                                                "/parameter_events (default false)")}}),
             g_READS),
        view_graph);

    if (!options.read_only) {
        add(tool(
                "publish", "Publish a message",
                "Publishes a message on a topic, once or several times at a rate. The message is a "
                "JSON object of the type's fields; fields left out keep their defaults, and a "
                "builtin_interfaces/msg/Time field may be \"now\". This acts on the running system: "
                "a velocity command moves a robot.",
                object_schema(
                    {{"topic", property("string", "The topic, such as /cmd_vel")},
                     {"type", property("string", "The message type, when no node uses the topic yet")},
                     {"message", property("object", "The message, such as {\"linear\": {\"x\": 0.2}}")},
                     {"times",
                      bounded_property("integer", 1, 1000, "How many times to publish it (default 1)")},
                     {"rate", bounded_property("number", 0.1, 1000,
                                               "Messages per second when times > 1 (default 10)")},
                     {"wait_for_subscribers",
                      bounded_property("number", 0, 30,
                                       "Seconds to wait for a subscriber first (default 1)")},
                     {"qos", qos_property()}},
                    {"topic"}),
                g_ACTS),
            publish);
        add(tool(
                "call_service", "Call a service",
                "Calls a service and returns its response. The request is a JSON object of the "
                "type's request fields. This acts on the running system.",
                object_schema(
                    {{"service", property("string", "The service, such as /reset")},
                     {"type", property("string", "The service type, when the graph does not know it")},
                     {"request", property("object", "The request fields (default: all defaults)")},
                     {"timeout", bounded_property(
                                     "number", 0.1, 300,
                                     "Seconds to wait for the service and its response (default 10)")}},
                    {"service"}),
                g_ACTS),
            call_service);
        add(tool("send_action_goal", "Send an action goal",
                 "Sends a goal to an action server and waits for its result, reporting feedback as "
                 "progress. A goal still running at the timeout, or when the call is cancelled, is "
                 "cancelled. With wait false it returns once the goal is accepted, with a goal_id for "
                 "action_goal_status and cancel_action_goal, and the goal runs on: use that for goals "
                 "that take longer than a call should. This acts on the running system: a navigation "
                 "goal moves a robot.",
                 object_schema(
                     {{"action", property("string", "The action, such as /navigate_to_pose")},
                      {"type", property("string", "The action type, when the graph does not know it")},
                      {"goal", property("object", "The goal fields")},
                      {"wait", property("boolean", "Wait for the result (default true)")},
                      {"timeout",
                       bounded_property(
                           "number", 1, 3600,
                           "Seconds to wait for acceptance and, with wait, the result (default 120)")}},
                     {"action"}),
                 g_ACTS),
            send_action_goal);
        add(tool(
                "action_goal_status", "Follow an action goal",
                "The status, newest feedback and, once finished, result of a goal sent with wait "
                "false. wait waits for the goal to finish, reporting feedback as progress. Without "
                "goal_id, lists the goals sent that way.",
                object_schema(
                    {{"goal_id", property("string", "The goal_id send_action_goal returned")},
                     {"wait", bounded_property("number", 0, 3600,
                                               "Seconds to wait for the goal to finish (default 0)")}}),
                g_READS),
            action_goal_status);
        add(tool(
                "cancel_action_goal", "Cancel an action goal",
                "Asks the action server to cancel a goal sent with wait false, and waits for it to "
                "finish. This acts on the running system.",
                object_schema({{"goal_id", property("string", "The goal_id send_action_goal returned")},
                               {"timeout", bounded_property(
                                               "number", 0, 60,
                                               "Seconds to wait for the goal to finish (default 5)")}},
                              {"goal_id"}),
                g_ACTS),
            cancel_action_goal);
        add(tool("set_parameters", "Set parameters",
                 "Sets parameters of a node. Values take the parameter's current type. This acts on "
                 "the running system.",
                 object_schema(
                     {{"node", property("string", "The node, such as /turtlesim")},
                      {"parameters",
                       property("object", "The new values, such as {\"background_r\": 255}")},
                      {"timeout", bounded_property("number", 0.1, 60,
                                                   "Seconds to wait for the node (default 5)")}},
                     {"node", "parameters"}),
                 g_ACTS),
            set_parameters);
        add(tool("lifecycle_transition", "Change a lifecycle state",
                 "Asks a lifecycle (managed) node to take a transition: configure, activate, "
                 "deactivate, cleanup or shutdown. lifecycle_state shows the ones it can take. This "
                 "acts "
                 "on the running system: activating a controller can move a robot.",
                 object_schema(
                     {{"node", property("string", "The node, such as /controller_server")},
                      {"transition", property("string", "The transition, such as activate")},
                      {"timeout", bounded_property("number", 0.1, 300,
                                                   "Seconds to wait for the node (default 30)")}},
                     {"node", "transition"}),
                 g_ACTS),
            lifecycle_transition);
    }

    const bool launching = options.allow_launch && !options.read_only;
    const bool recording = !options.bag_dir.empty() && !options.read_only;
    if (launching) {
        const json watch_property = bounded_property(
            "number", 0, 60, "Seconds to watch the program before returning (default 3)");
        add(tool("list_launchables", "List what can be started",
                 "The executables (for run) and launch files (for launch) of the installed packages. "
                 "Without arguments, all of them, or counts per package when there are many.",
                 object_schema(
                     {{"package", property("string", "Only this package, such as nav2_bringup")},
                      {"contains", property("string", "Only names containing this")}}),
                 g_READS),
            list_launchables);
        add(tool("launch", "Start a launch file",
                 "Starts ros2 launch with a package's launch file, and keeps it running. Returns its "
                 "first output; list_processes shows more, and stop_process stops it with the nodes it "
                 "started. This acts on the running system: launching drivers or controllers can move "
                 "a robot.",
                 object_schema({{"package", property("string", "The package, such as nav2_bringup")},
                                {"file", property("string",
                                                  "The launch file's name, such as "
                                                  "navigation_launch.py")},
                                {"arguments", property("object",
                                                       "Launch arguments, such as "
                                                       "{\"use_sim_time\": \"true\"}")},
                                {"watch", watch_property}},
                               {"package", "file"}),
                 g_ACTS),
            launch);
        add(tool("run", "Start an executable",
                 "Starts a package's executable, as ros2 run does, and keeps it running. Returns its "
                 "first output; list_processes shows more, and stop_process stops it. This acts on "
                 "the running system.",
                 object_schema(
                     {{"package", property("string", "The package, such as turtlesim")},
                      {"executable", property("string", "The executable, such as turtlesim_node")},
                      {"arguments", string_list_property("Command-line arguments, such as "
                                                         "[\"--ros-args\", \"-p\", \"rate:=5\"]")},
                      {"watch", watch_property}},
                     {"package", "executable"}),
                 g_ACTS),
            run_executable);
    }
    if (launching || recording) {
        add(tool("list_processes", "List started programs",
                 "The programs started with launch, run and bag_record: whether they still run, their "
                 "exit code and their newest output lines.",
                 object_schema(
                     {{"id", property("string", "One program's id, for more of its output")},
                      {"lines", bounded_property("integer", 0, 500,
                                                 "Output lines of each (default 5, or 50 with id)")}}),
                 g_READS),
            list_processes);
        add(tool("stop_process", "Stop a started program",
                 "Stops a program started with launch, run or bag_record, and the processes it "
                 "started: first as Ctrl-C does, which lets ROS nodes shut down cleanly, then "
                 "forcibly after timeout.",
                 object_schema(
                     {{"id", property("string",
                                      "The id launch, run or bag_record "
                                      "returned")},
                      {"timeout", bounded_property("number", 1, 120,
                                                   "Seconds to wait for a clean stop (default 10)")}},
                     {"id"}),
                 g_ACTS),
            stop_process);
    }
    if (recording) {
        add(tool("bag_record", "Record a bag",
                 "Records topics with ros2 bag record into a bag in the bag directory. "
                 "With duration it records that long and returns what the bag holds; without, it "
                 "records until stop_process stops it.",
                 object_schema(
                     {{"topics", string_list_property("The topics to record, such as [\"/odom\", "
                                                      "\"/scan\"]")},
                      {"all", property("boolean", "Record every topic instead (default false)")},
                      {"name", property("string",
                                        "The bag's name, letters, digits, '_', '-' and "
                                        "'.' (default: bag_ and the time)")},
                      {"duration",
                       bounded_property("number", 0.5, 86400, "Seconds to record before returning")}}),
                 g_WRITES),
            bag_record);
    }
    if (!options.bag_dir.empty()) {
        add(tool("bag_info", "Describe bags",
                 "The bags in the bag directory or, with name, what one holds: its "
                 "duration, topics, types and message counts, as ros2 bag info reports them.",
                 object_schema({{"name", property("string", "The bag, such as drive_1")}}), g_READS),
            bag_info);
    }

    // Prompts, and completions of their arguments and of the topic resource's topic.
    const bool logs = options.log_buffer > 0;
    const auto prompt = [](const char* name, const char* title, const char* description,
                           std::vector<mcp::PromptArgument> arguments) {
        mcp::Prompt out;
        out.name = name;
        out.title = title;
        out.description = description;
        if (!arguments.empty()) {
            out.arguments = std::move(arguments);
        }
        return out;
    };
    const auto argument = [](const char* name, const char* description, bool required) {
        mcp::PromptArgument out;
        out.name = name;
        out.description = description;
        out.required = required;
        return out;
    };
    using Arguments = mcp::Server::PromptArguments;
    server.add_text_prompt(
        prompt("diagnose_node", "Diagnose a node",
               "Find out why a node misbehaves, from its connections, data, logs and state",
               {argument("node", "The node, such as /controller_server", true)}),
        [logs](const Arguments& args) { return diagnose_node_prompt(args.at("node"), logs); });
    server.add_text_prompt(
        prompt("why_no_messages", "Why no messages",
               "Find out why a topic has no messages, or not the expected ones",
               {argument("topic", "The topic, such as /scan", true)}),
        [logs](const Arguments& args) { return why_no_messages_prompt(args.at("topic"), logs); });
    server.add_text_prompt(
        prompt("check_tf", "Check transforms",
               "Check the TF tree, and optionally the transform between two frames",
               {argument("source", "The frame to transform from, such as base_link", false),
                argument("target", "The frame to transform to, such as map", false)}),
        [](const Arguments& args) {
            const auto value = [&args](const char* name) {
                const auto found = args.find(name);
                return found != args.end() ? found->second : std::string();
            };
            return check_tf_prompt(value("source"), value("target"));
        });
    server.add_text_prompt(
        prompt("robot_health", "Robot health", "An overview of what works and what does not", {}),
        [](const Arguments&) { return robot_health_prompt(); });
    server.set_completion_provider(
        [tools = shared_](const mcp::CompleteParams& params) { return complete(tools, params); });

    mcp::Resource graph;
    graph.uri = g_GRAPH_URI;
    graph.name = "ROS graph";
    graph.description = "The nodes, topics, services and actions of the ROS graph";
    graph.mimeType = "application/json";
    server.add_text_resource(graph, [&ros]() -> std::string {
        try {
            return json{{"nodes", ros.nodes()},
                        {"topics", ros.topics(false)},
                        {"services", ros.services(false, false)},
                        {"actions", ros.actions()}}
                .dump(2);
        } catch (const std::exception& error) {
            return json{{"error", error.what()}}.dump(2);
        }
    });

    mcp::ResourceTemplate topic_template;
    topic_template.uriTemplate = g_TOPIC_URI + "{+topic}";
    topic_template.name = "ROS topic";
    topic_template.description =
        "The newest message on a topic, such as ros://topic/odom. Subscribe to hear when new messages "
        "arrive, at most once a second.";
    topic_template.mimeType = "application/json";
    server.add_resource_template<mcp::ReadResourceRequestParams, mcp::ReadResourceResult>(
        topic_template,
        [watches = watches_](mcp::Context& ctx, const mcp::ReadResourceRequestParams& params) {
            return read_topic(ctx, watches, params.uri);
        });
    server.on_subscribe([watches = watches_](const mcp::Context& /*ctx*/, std::string_view uri) {
        watches->subscribe(std::string(uri));
    });
    server.on_unsubscribe([watches = watches_](const mcp::Context& /*ctx*/, std::string_view uri) {
        watches->unsubscribe(std::string(uri));
    });
    server.capabilities().resources->subscribe = true;
}

RosTools::~RosTools() {
    watches_->close();
    shared_->stop_processes();
}

std::string server_instructions(const Options& options) {
    std::string text =
        "A running ROS 2 system, seen from a node of its own. list_nodes, list_topics, "
        "list_services and list_actions give an overview; when something does not work, start "
        "with doctor. Messages are JSON objects with the type's field names; long arrays in "
        "returned messages are shortened to {length, head}.";
    if (options.read_only) {
        text +=
            " This server is read-only: it does not publish, call services, send goals, set "
            "parameters, change lifecycle states, start programs or record bags.";
        return text;
    }
    text +=
        " The tools that publish, call services, send goals, set parameters and change lifecycle "
        "states act on the running system, which may move a robot: check the topic, type and "
        "values with the user before moving real hardware.";
    if (options.allow_launch) {
        text += " Check with the user before starting drivers or controllers with launch or run.";
    }
    if (options.confirm) {
        text +=
            " Each call that starts or changes something asks the user first; stopping and "
            "cancelling never wait for an answer. When the user declines, ask them how to go on "
            "instead of trying another way.";
    }
    if (const AccessRules access(options.allow, options.deny); access.limited()) {
        text += " " + access.describe();
    }
    return text;
}

}  // namespace mcp_ros2
