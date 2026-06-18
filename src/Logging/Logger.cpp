#include "Logger.h"

namespace cubesat {

LogLevel Logger::minLevel_ = LogLevel::INFO;

void Logger::log(LogLevel level, const char* msg) noexcept {
    if (level < minLevel_) return;
    const char* prefix = "INFO ";
    switch (level) {
    case LogLevel::DEBUG: prefix = "DEBUG"; break;
    case LogLevel::INFO:  prefix = "INFO "; break;
    case LogLevel::WARN:  prefix = "WARN "; break;
    case LogLevel::ERROR: prefix = "ERROR"; break;
    }
    std::fprintf(stderr, "[%s] %s\n", prefix, msg);
}

}  // namespace cubesat
