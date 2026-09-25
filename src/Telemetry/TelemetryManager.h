#pragma once

#include "TelemetryPacket.h"
#include "DataModels/SatelliteState.h"
#include "Control/ADCSMode.h"
#include "Estimation/StateVector.h"
#include <array>
#include <cstdint>
#include <fstream>
#include <string>

namespace cubesat {

// Telemetry ring buffer + CSV flush.
// Ring buffer is pre-allocated (no heap in hot path).
// Flush to CSV happens off-cycle: call flush() whenever needsFlush() is true
// and once at the end of the run (the destructor also flushes).
//
// The CSV file is recreated (truncated) on construction and gets exactly one
// header line.  Missing parent directories are created.
class TelemetryManager {
public:
    static constexpr uint32_t RING_SIZE = 1024;

    explicit TelemetryManager(std::string csvPath = "telemetry/telemetry.csv");
    ~TelemetryManager();

    TelemetryManager(const TelemetryManager&)            = delete;
    TelemetryManager& operator=(const TelemetryManager&) = delete;
    TelemetryManager(TelemetryManager&&)                 = delete;
    TelemetryManager& operator=(TelemetryManager&&)      = delete;

    // Snapshot state into a telemetry packet and push to ring buffer.
    // Called from hot path — no allocation.  If the buffer is full the oldest
    // unflushed packet is overwritten and counted in droppedCount().
    void capture(const SatelliteState& state, ADCSMode mode,
                 double timestamp,
                 const EKFState& ekf = EKFState{},
                 bool faultActive = false,
                 const std::array<double,3>& wheelSpeeds = {},
                 uint8_t faultMask = 0);

    // Write all pending packets to the CSV file.  Call from outside hot path.
    void flush();

    // True when at least half of the ring buffer is waiting to be flushed.
    [[nodiscard]] bool needsFlush() const noexcept { return pending() >= RING_SIZE / 2; }

    // False if the CSV file could not be opened.
    [[nodiscard]] bool isOpen() const noexcept { return ofs_.is_open(); }

    // Total packets captured.
    [[nodiscard]] uint32_t packetCount() const noexcept { return seqCount_; }

    // Packets lost because the ring buffer overflowed before a flush.
    [[nodiscard]] uint32_t droppedCount() const noexcept { return dropped_; }

    [[nodiscard]] const std::array<TelemetryPacket, RING_SIZE>& buffer() const noexcept {
        return ring_;
    }

private:
    std::string   csvPath_;
    std::ofstream ofs_;
    std::array<TelemetryPacket, RING_SIZE> ring_{};
    uint32_t   seqCount_{0};   // next sequence number to be captured
    uint32_t   flushHead_{0};  // next sequence number to be written
    uint32_t   dropped_{0};

    [[nodiscard]] uint32_t pending() const noexcept { return seqCount_ - flushHead_; }
};

}  // namespace cubesat
