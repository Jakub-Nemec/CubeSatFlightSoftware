#pragma once

#include "DataModels/TelemetryData.h"
#include <string>
#include <fstream>

namespace cubesat {

// CSV telemetry logger — opened once, writes one row per capture() call.
// The file is not opened until the first capture() call (lazy init).
class CsvLogger {
public:
    explicit CsvLogger(std::string path) : path_(std::move(path)) {}
    ~CsvLogger() { if (ofs_.is_open()) ofs_.close(); }

    void capture(const TelemetryData& d);
    void flush()  { if (ofs_.is_open()) ofs_.flush(); }
    void close()  { if (ofs_.is_open()) ofs_.close(); }

private:
    std::string   path_;
    std::ofstream ofs_;
    bool          headerWritten_{false};

    void ensureOpen();
};

}  // namespace cubesat
