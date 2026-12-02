#include "processes.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <cwchar>
#else
#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <fstream>
#ifdef __linux__
#include <sys/prctl.h>
#include <sys/syscall.h>
#endif
extern char** environ;  // NOLINT(readability-identifier-naming)
#endif

namespace mcp_ros2 {

namespace {

constexpr std::size_t g_MAX_LINES = 500;
constexpr std::size_t g_MAX_LINE = 2000;
constexpr auto g_READ_POLL = std::chrono::milliseconds(200);

/// Environment settings for started programs: Python writes its output as it goes rather than when
/// its buffer fills, and ROS logging leaves out color codes.
const std::array<std::pair<const char*, const char*>, 2> g_ENVIRONMENT{
    {{"PYTHONUNBUFFERED", "1"}, {"RCUTILS_COLORIZED_OUTPUT", "0"}}};

/// The length of the UTF-8 sequence starting at @p text[i], or 0 when it is not valid UTF-8.
std::size_t utf8_length(std::string_view text, std::size_t i) {
    const auto byte = [&text](std::size_t at) { return static_cast<unsigned char>(text[at]); };
    const unsigned char lead = byte(i);
    std::size_t length = 0;
    if (lead < 0x80) {
        return 1;
    }
    if (lead >= 0xC2 && lead <= 0xDF) {
        length = 2;
    } else if (lead >= 0xE0 && lead <= 0xEF) {
        length = 3;
    } else if (lead >= 0xF0 && lead <= 0xF4) {
        length = 4;
    } else {
        return 0;
    }
    if (i + length > text.size()) {
        return 0;
    }
    for (std::size_t k = 1; k < length; ++k) {
        if ((byte(i + k) & 0xC0) != 0x80) {
            return 0;
        }
    }
    // Overlong forms, surrogates and code points past U+10FFFF.
    if ((lead == 0xE0 && byte(i + 1) < 0xA0) || (lead == 0xED && byte(i + 1) > 0x9F) ||
        (lead == 0xF0 && byte(i + 1) < 0x90) || (lead == 0xF4 && byte(i + 1) > 0x8F)) {
        return 0;
    }
    return length;
}

}  // namespace

std::string printable(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    std::size_t i = 0;
    while (i < text.size()) {
        const auto byte = static_cast<unsigned char>(text[i]);
        if (byte == 0x1B) {
            // An escape sequence, such as a color code: ESC [ parameters final-letter.
            ++i;
            if (i < text.size() && text[i] == '[') {
                ++i;
                while (i < text.size() && !(text[i] >= '@' && text[i] <= '~')) {
                    ++i;
                }
            }
            ++i;
            continue;
        }
        if (byte < 0x20 && byte != '\t') {
            ++i;
            continue;
        }
        const std::size_t length = utf8_length(text, i);
        if (length == 0) {
            out += '?';
            ++i;
            continue;
        }
        out.append(text.substr(i, length));
        i += length;
    }
    return out;
}

void Process::add_output(std::string_view text) {
    const std::lock_guard lock(mutex_);
    for (const char c : text) {
        if (c == '\n') {
            end_line();
        } else if (partial_.size() < g_MAX_LINE) {
            partial_ += c;
        }
    }
}

void Process::end_line() {
    lines_.push_back(printable(partial_));
    partial_.clear();
    ++line_count_;
    while (lines_.size() > g_MAX_LINES) {
        lines_.pop_front();
    }
}

std::vector<std::string> Process::output(std::size_t count) const {
    const std::lock_guard lock(mutex_);
    const std::size_t first = lines_.size() > count ? lines_.size() - count : 0;
    std::vector<std::string> out(lines_.begin() + static_cast<std::ptrdiff_t>(first), lines_.end());
    if (!partial_.empty() && count > 0) {
        if (out.size() == count) {
            out.erase(out.begin());
        }
        out.push_back(printable(partial_));
    }
    return out;
}

std::size_t Process::output_count() const {
    const std::lock_guard lock(mutex_);
    return line_count_ + (partial_.empty() ? 0 : 1);
}

bool Process::output_ended() const { return output_ended_; }

std::optional<int> Process::exit_code() {
    (void)running();
    const std::lock_guard lock(mutex_);
    return exit_code_;
}

long Process::pid() const { return static_cast<long>(pid_); }

#ifdef _WIN32

namespace {

std::wstring widen(const std::string& text) {
    if (text.empty()) {
        return {};
    }
    const int size =
        MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0);
    std::wstring out(static_cast<std::size_t>(size), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), out.data(), size);
    return out;
}

/// @p arg quoted for a command line, as CommandLineToArgvW and the C runtime split it.
std::wstring quoted(const std::wstring& arg) {
    if (!arg.empty() && arg.find_first_of(L" \t\n\v\"") == std::wstring::npos) {
        return arg;
    }
    std::wstring out = L"\"";
    std::size_t backslashes = 0;
    for (const wchar_t c : arg) {
        if (c == L'\\') {
            ++backslashes;
            continue;
        }
        if (c == L'"') {
            out.append(backslashes * 2 + 1, L'\\');
        } else {
            out.append(backslashes, L'\\');
        }
        backslashes = 0;
        out += c;
    }
    out.append(backslashes * 2, L'\\');
    out += L'"';
    return out;
}

/// The full path of @p name on PATH, trying .exe, .bat and .cmd; empty when not found.
std::wstring find_program(const std::wstring& name) {
    for (const wchar_t* extension : {L".exe", L".bat", L".cmd"}) {
        std::wstring path(MAX_PATH, L'\0');
        const DWORD size = SearchPathW(nullptr, name.c_str(), extension,
                                       static_cast<DWORD>(path.size()), path.data(), nullptr);
        if (size > 0 && size < path.size()) {
            path.resize(size);
            return path;
        }
    }
    return {};
}

std::wstring environment_block() {
    std::vector<std::wstring> entries;
    if (wchar_t* block = GetEnvironmentStringsW(); block != nullptr) {
        for (const wchar_t* at = block; *at != L'\0'; at += std::wcslen(at) + 1) {
            entries.emplace_back(at);
        }
        FreeEnvironmentStringsW(block);
    }
    for (const auto& [name, value] : g_ENVIRONMENT) {
        const std::wstring key = widen(name) + L"=";
        std::erase_if(entries, [&key](const std::wstring& entry) {
            return entry.size() >= key.size() && _wcsnicmp(entry.c_str(), key.c_str(), key.size()) == 0;
        });
        entries.push_back(key + widen(value));
    }
    std::sort(entries.begin(), entries.end(), [](const std::wstring& a, const std::wstring& b) {
        return _wcsicmp(a.c_str(), b.c_str()) < 0;
    });
    std::wstring out;
    for (const auto& entry : entries) {
        out += entry;
        out += L'\0';
    }
    out += L'\0';
    return out;
}

std::string last_error() { return std::to_string(GetLastError()); }

}  // namespace

Process::Process(const std::vector<std::string>& argv) {
    if (argv.empty()) {
        throw ProcessError("no program to start");
    }
    const std::wstring program = find_program(widen(argv.front()));
    if (program.empty()) {
        throw ProcessError(argv.front() + " is not on PATH");
    }
    std::wstring line;
    for (std::size_t i = 0; i < argv.size(); ++i) {
        line += (i == 0 ? L"" : L" ") + quoted(i == 0 ? program : widen(argv[i]));
    }
    const std::wstring extension = program.size() >= 4 ? program.substr(program.size() - 4) : L"";
    std::wstring application = program;
    if (_wcsicmp(extension.c_str(), L".exe") != 0) {
        // A batch file runs in cmd.exe; /s keeps the quotes of the command inside.
        wchar_t system[MAX_PATH];
        GetSystemDirectoryW(system, MAX_PATH);
        application = std::wstring(system) + L"\\cmd.exe";
        line = L"cmd.exe /d /s /c \"" + line + L"\"";
    }

    SECURITY_ATTRIBUTES inherit{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
    HANDLE read_end = nullptr;
    HANDLE write_end = nullptr;
    if (CreatePipe(&read_end, &write_end, &inherit, 0) == 0) {
        throw ProcessError("cannot create a pipe: error " + last_error());
    }
    SetHandleInformation(read_end, HANDLE_FLAG_INHERIT, 0);
    HANDLE input = CreateFileW(L"NUL", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, &inherit,
                               OPEN_EXISTING, 0, nullptr);

    // Only the pipe and the empty input go to the child, not other inheritable handles.
    std::array<HANDLE, 2> handles{input, write_end};
    SIZE_T attribute_size = 0;
    InitializeProcThreadAttributeList(nullptr, 1, 0, &attribute_size);
    std::vector<unsigned char> attribute_storage(attribute_size);
    auto* attributes = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(attribute_storage.data());
    InitializeProcThreadAttributeList(attributes, 1, 0, &attribute_size);
    UpdateProcThreadAttribute(attributes, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, handles.data(),
                              sizeof(HANDLE) * handles.size(), nullptr, nullptr);

    STARTUPINFOEXW startup{};
    startup.StartupInfo.cb = sizeof startup;
    startup.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
    startup.StartupInfo.hStdInput = input;
    startup.StartupInfo.hStdOutput = write_end;
    startup.StartupInfo.hStdError = write_end;
    startup.lpAttributeList = attributes;

    // Ctrl-Break reaches the program only through a console it shares with the server; without
    // one, the program runs without a console window and stops when its job ends.
    console_ = GetConsoleWindow() != nullptr;
    DWORD flags = CREATE_NEW_PROCESS_GROUP | CREATE_SUSPENDED | CREATE_UNICODE_ENVIRONMENT |
                  EXTENDED_STARTUPINFO_PRESENT;
    if (!console_) {
        flags |= CREATE_NO_WINDOW;
    }
    std::wstring environment = environment_block();
    PROCESS_INFORMATION info{};
    const BOOL created = CreateProcessW(application.c_str(), line.data(), nullptr, nullptr, TRUE, flags,
                                        environment.data(), nullptr, &startup.StartupInfo, &info);
    const std::string error = last_error();
    DeleteProcThreadAttributeList(attributes);
    CloseHandle(write_end);
    if (input != INVALID_HANDLE_VALUE) {
        CloseHandle(input);
    }
    if (created == 0) {
        CloseHandle(read_end);
        throw ProcessError("cannot start " + argv.front() + ": error " + error);
    }

    // Every process the program starts joins its job, which ends when the server exits.
    job_ = CreateJobObjectW(nullptr, nullptr);
    if (job_ != nullptr) {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
        limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        SetInformationJobObject(job_, JobObjectExtendedLimitInformation, &limits, sizeof limits);
        AssignProcessToJobObject(job_, info.hProcess);
    }
    ResumeThread(info.hThread);
    CloseHandle(info.hThread);
    process_ = info.hProcess;
    pid_ = info.dwProcessId;
    output_ = read_end;
    reader_ = std::thread([this] { read_output(); });
}

Process::~Process() {
    if (alive()) {
        kill();
        WaitForSingleObject(process_, 2000);
    }
    stopping_ = true;
    if (reader_.joinable()) {
        // A process outside the job can hold the pipe open; stop waiting for it.
        CancelSynchronousIo(reader_.native_handle());
        reader_.join();
    }
    CloseHandle(output_);
    CloseHandle(process_);
    if (job_ != nullptr) {
        CloseHandle(job_);
    }
}

void Process::read_output() {
    std::array<char, 4096> buffer{};
    while (!stopping_) {
        DWORD read = 0;
        if (ReadFile(output_, buffer.data(), static_cast<DWORD>(buffer.size()), &read, nullptr) == 0 ||
            read == 0) {
            break;
        }
        add_output(std::string_view(buffer.data(), read));
    }
    const std::lock_guard lock(mutex_);
    if (!partial_.empty()) {
        end_line();
    }
    output_ended_ = true;
}

bool Process::running() {
    const std::lock_guard lock(mutex_);
    if (exit_code_) {
        return false;
    }
    if (WaitForSingleObject(process_, 0) != WAIT_OBJECT_0) {
        return true;
    }
    DWORD code = 0;
    GetExitCodeProcess(process_, &code);
    exit_code_ = static_cast<int>(code);
    return false;
}

bool Process::alive() {
    if (running()) {
        return true;
    }
    if (job_ == nullptr) {
        return false;
    }
    JOBOBJECT_BASIC_ACCOUNTING_INFORMATION accounting{};
    if (QueryInformationJobObject(job_, JobObjectBasicAccountingInformation, &accounting,
                                  sizeof accounting, nullptr) == 0) {
        return false;
    }
    return accounting.ActiveProcesses > 0;
}

bool Process::interrupt() { return console_ && GenerateConsoleCtrlEvent(CTRL_BREAK_EVENT, pid_) != 0; }

void Process::terminate() { kill(); }

void Process::kill() {
    if (job_ != nullptr) {
        TerminateJobObject(job_, 1);
    } else {
        TerminateProcess(process_, 1);
    }
}

#else

namespace {

std::string find_program(const std::string& name) {
    if (name.find('/') != std::string::npos) {
        return name;
    }
    const char* path = std::getenv("PATH");
    std::string_view rest = path != nullptr ? path : "/usr/bin:/bin";
    while (true) {
        const std::size_t colon = rest.find(':');
        std::string directory(rest.substr(0, colon));
        if (directory.empty()) {
            directory = ".";
        }
        const std::string candidate = directory + "/" + name;
        struct stat info{};
        if (::stat(candidate.c_str(), &info) == 0 && S_ISREG(info.st_mode) &&
            ::access(candidate.c_str(), X_OK) == 0) {
            return candidate;
        }
        if (colon == std::string_view::npos) {
            return {};
        }
        rest.remove_prefix(colon + 1);
    }
}

void close_on_exec(int fd) { ::fcntl(fd, F_SETFD, ::fcntl(fd, F_GETFD) | FD_CLOEXEC); }

#ifdef __linux__
/// Whether a process of the group @p group is left that has not exited. Exited processes stay as
/// zombies until their parent reaps them, which a container's first process may never do.
bool group_has_live_process(pid_t group) {
    DIR* directory = ::opendir("/proc");
    if (directory == nullptr) {
        return ::kill(-group, 0) == 0 || errno == EPERM;
    }
    bool found = false;
    while (const dirent* entry = ::readdir(directory)) {
        const char* name = entry->d_name;
        if (name[0] < '1' || name[0] > '9') {
            continue;
        }
        // pid (command) state ppid pgrp ...; the command may contain spaces and parentheses.
        std::ifstream file(std::string("/proc/") + name + "/stat");
        const std::string stat((std::istreambuf_iterator<char>(file)),
                               std::istreambuf_iterator<char>());
        const std::size_t end = stat.rfind(')');
        if (end == std::string::npos) {
            continue;
        }
        char state = 0;
        long parent = 0;
        long process_group = 0;
        if (std::sscanf(stat.c_str() + end + 1, " %c %ld %ld", &state, &parent, &process_group) == 3 &&
            process_group == group && state != 'Z' && state != 'X') {
            found = true;
            break;
        }
    }
    ::closedir(directory);
    return found;
}
#endif

}  // namespace

Process::Process(const std::vector<std::string>& argv) {
    if (argv.empty()) {
        throw ProcessError("no program to start");
    }
    const std::string program = find_program(argv.front());
    if (program.empty()) {
        throw ProcessError(argv.front() + " is not on PATH");
    }

    // Everything the child uses is prepared before fork, which a multithreaded process may follow
    // only with async-signal-safe calls.
    std::vector<char*> args;
    for (const std::string& arg : argv) {
        args.push_back(const_cast<char*>(arg.c_str()));
    }
    args.push_back(nullptr);
    std::vector<std::string> settings;
    for (char** at = environ; at != nullptr && *at != nullptr; ++at) {
        const std::string_view entry(*at);
        const bool replaced =
            std::any_of(g_ENVIRONMENT.begin(), g_ENVIRONMENT.end(), [&entry](const auto& setting) {
                return entry.starts_with(std::string(setting.first) + "=");
            });
        if (!replaced) {
            settings.emplace_back(entry);
        }
    }
    for (const auto& [name, value] : g_ENVIRONMENT) {
        settings.push_back(std::string(name) + "=" + value);
    }
    std::vector<char*> environment;
    for (std::string& setting : settings) {
        environment.push_back(setting.data());
    }
    environment.push_back(nullptr);

    std::array<int, 2> pipe_ends{-1, -1};
    if (::pipe(pipe_ends.data()) != 0) {
        throw ProcessError(std::string("cannot create a pipe: ") + std::strerror(errno));
    }
    close_on_exec(pipe_ends[0]);
    close_on_exec(pipe_ends[1]);
    const int input = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
    const long open_max = ::sysconf(_SC_OPEN_MAX);
    const int last_fd = static_cast<int>(open_max > 0 && open_max < 65536 ? open_max : 65536);

    [[maybe_unused]] const pid_t parent = ::getpid();
    const pid_t child = ::fork();
    if (child == 0) {
        ::setpgid(0, 0);
#ifdef __linux__
        // Interrupted when the server exits, even if killed.
        ::prctl(PR_SET_PDEATHSIG, SIGINT);
        if (::getppid() != parent) {
            ::_exit(1);
        }
#endif
        sigset_t none;
        ::sigemptyset(&none);
        ::sigprocmask(SIG_SETMASK, &none, nullptr);
        ::signal(SIGINT, SIG_DFL);
        ::signal(SIGTERM, SIG_DFL);
        ::signal(SIGPIPE, SIG_DFL);
        if (input >= 0) {
            ::dup2(input, STDIN_FILENO);
        }
        ::dup2(pipe_ends[1], STDOUT_FILENO);
        ::dup2(pipe_ends[1], STDERR_FILENO);
        // The program gets only standard input, output and error, not the server's sockets, which
        // would otherwise stay open as long as it runs.
        bool closed = false;
#if defined(__linux__) && defined(SYS_close_range)
        closed = ::syscall(SYS_close_range, 3U, ~0U, 0U) == 0;
#endif
        for (int fd = 3; !closed && fd < last_fd; ++fd) {
            ::close(fd);
        }
        ::execve(program.c_str(), args.data(), environment.data());
        ::_exit(127);
    }
    const int error = errno;
    ::close(pipe_ends[1]);
    if (input >= 0) {
        ::close(input);
    }
    if (child < 0) {
        ::close(pipe_ends[0]);
        throw ProcessError("cannot start " + argv.front() + ": " + std::strerror(error));
    }
    // Also set here, so the group exists before any signal is sent to it.
    ::setpgid(child, child);
    pid_ = child;
    output_ = pipe_ends[0];
    reader_ = std::thread([this] { read_output(); });
}

Process::~Process() {
    if (alive()) {
        kill();
        for (int i = 0; i < 200 && running(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    stopping_ = true;
    if (reader_.joinable()) {
        reader_.join();
    }
    ::close(output_);
}

void Process::read_output() {
    std::array<char, 4096> buffer{};
    while (!stopping_) {
        pollfd ready{output_, POLLIN, 0};
        const int polled = ::poll(&ready, 1, static_cast<int>(g_READ_POLL.count()));
        if (polled < 0 && errno != EINTR) {
            break;
        }
        if (polled <= 0) {
            continue;
        }
        const ssize_t read = ::read(output_, buffer.data(), buffer.size());
        if (read < 0 && (errno == EINTR || errno == EAGAIN)) {
            continue;
        }
        if (read <= 0) {
            break;
        }
        add_output(std::string_view(buffer.data(), static_cast<std::size_t>(read)));
    }
    const std::lock_guard lock(mutex_);
    if (!partial_.empty()) {
        end_line();
    }
    output_ended_ = true;
}

bool Process::running() {
    const std::lock_guard lock(mutex_);
    if (exit_code_) {
        return false;
    }
    int status = 0;
    const pid_t reaped = ::waitpid(pid_, &status, WNOHANG);
    if (reaped == 0) {
        return true;
    }
    if (reaped == pid_) {
        exit_code_ =
            WIFEXITED(status) ? WEXITSTATUS(status) : (WIFSIGNALED(status) ? -WTERMSIG(status) : -1);
    } else {
        exit_code_ = -1;
    }
    return false;
}

bool Process::alive() {
    if (running()) {
        return true;
    }
    // The group outlives the program while a process it started is left. Processes of the group
    // that became this process's children, as they do when it is the container's first process,
    // are reaped here; the program itself already was.
    int status = 0;
    while (::waitpid(-pid_, &status, WNOHANG) > 0) {
    }
#ifdef __linux__
    return group_has_live_process(pid_);
#else
    return ::kill(-pid_, 0) == 0 || errno == EPERM;
#endif
}

bool Process::interrupt() { return ::kill(-pid_, SIGINT) == 0; }

void Process::terminate() { ::kill(-pid_, SIGTERM); }

void Process::kill() { ::kill(-pid_, SIGKILL); }

#endif

}  // namespace mcp_ros2
