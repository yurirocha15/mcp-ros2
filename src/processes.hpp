#pragma once

// Programs the server starts, such as `ros2 launch` and `ros2 run`: their output, and stopping
// them together with the processes they start.

#include <atomic>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace mcp_ros2 {

/// Thrown when a program cannot be started.
class ProcessError : public std::runtime_error {
   public:
    using std::runtime_error::runtime_error;
};

/// A started program and the processes it starts in turn: one process group on POSIX, one job on
/// Windows. Its standard output and error are kept as lines. Destruction kills what is left. On
/// Linux the program itself, but not what it starts, is also interrupted when the server exits
/// without destroying it, as when it is killed; on Windows the job stops everything then.
class Process {
   public:
    /// Starts @p argv, with standard input empty. A program name without a directory is looked up
    /// on PATH. Throws ProcessError when it cannot be started.
    explicit Process(const std::vector<std::string>& argv);
    ~Process();
    Process(const Process&) = delete;
    Process& operator=(const Process&) = delete;

    /// Whether the started program is still running.
    [[nodiscard]] bool running();
    /// Whether any of its processes is left: the program or one it started.
    [[nodiscard]] bool alive();
    /// The program's exit code once it has exited: negative when a signal ended it, as -SIGINT.
    [[nodiscard]] std::optional<int> exit_code();
    /// The newest @p count lines of output, oldest first.
    [[nodiscard]] std::vector<std::string> output(std::size_t count) const;
    /// How many lines the program has written, including those no longer kept.
    [[nodiscard]] std::size_t output_count() const;
    /// Whether all output has been read: the program and the processes it started have closed it.
    [[nodiscard]] bool output_ended() const;
    [[nodiscard]] long pid() const;

    /// Asks all its processes to stop, as Ctrl-C in a terminal does: SIGINT to the process group,
    /// or Ctrl-Break on Windows when the server has a console. Returns whether it was delivered.
    bool interrupt();
    /// Ends all its processes: SIGTERM to the process group; on Windows, as kill().
    void terminate();
    /// Kills all its processes: SIGKILL to the process group, or ending the job on Windows.
    void kill();

   private:
    void read_output();
    void add_output(std::string_view text);
    void end_line();

    mutable std::mutex mutex_;
    std::optional<int> exit_code_;
    std::deque<std::string> lines_;
    std::size_t line_count_ = 0;
    std::string partial_;
    std::atomic<bool> stopping_{false};
    std::atomic<bool> output_ended_{false};
    std::thread reader_;
#ifdef _WIN32
    void* process_ = nullptr;
    void* job_ = nullptr;
    void* output_ = nullptr;
    unsigned long pid_ = 0;
    bool console_ = false;
#else
    int output_ = -1;
    int pid_ = -1;
#endif
};

/// @p text with bytes that are not UTF-8, escape sequences and control characters other than tab
/// removed, so it can go into JSON.
std::string printable(std::string_view text);

}  // namespace mcp_ros2
