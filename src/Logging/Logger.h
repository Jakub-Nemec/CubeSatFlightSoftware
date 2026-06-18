#pragma once

#include <cstdio>

namespace cubesat {

enum class LogLevel { DEBUG, INFO, WARN, ERROR };

// Minimal logger — writes to stderr without heap allocation.
class Logger {
public:
    static void log(LogLevel level, const char* msg) noexcept;
    static void setMinLevel(LogLevel level) noexcept { minLevel_ = level; }

private:
    static LogLevel minLevel_;
};

}  // namespace cubesat
