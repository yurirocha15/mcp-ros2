// A program for the process tests. "wait" prints ready and sleeps for a minute, "exit <code>"
// exits with the code, "env <name>" prints a variable, "fds" prints how many descriptors past
// standard error it has, and anything else prints its arguments.

#ifndef _WIN32
#include <fcntl.h>
#endif

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "wait") {
        std::printf("ready\n");
        std::fflush(stdout);
        std::this_thread::sleep_for(std::chrono::seconds(60));
        return 0;
    }
    if (mode == "exit" && argc > 2) {
        std::printf("exiting\n");
        return std::atoi(argv[2]);
    }
    if (mode == "env" && argc > 2) {
        const char* value = std::getenv(argv[2]);
        std::printf("%s=%s\n", argv[2], value != nullptr ? value : "");
        return 0;
    }
    if (mode == "fds") {
        int open = 0;
#ifndef _WIN32
        for (int fd = 3; fd < 1024; ++fd) {
            if (::fcntl(fd, F_GETFD) != -1) {
                ++open;
            }
        }
#endif
        std::printf("open descriptors: %d\n", open);
        return 0;
    }
    for (int i = 1; i < argc; ++i) {
        std::printf("%s\n", argv[i]);
    }
    return 0;
}
