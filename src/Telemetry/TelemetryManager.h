#pragma once

#include "TelemetryPacket.h"
#include "DataModels/SatelliteState.h"
#include "Control/ADCSMode.h"
#include "Estimation/StateVector.h"
#include <array>
#include <cstdint>
#include <string>

namespace cubesat {

// Telemetry ring buffer + CSV flush.
// Ring buffer is pre-allocated (no heap in hot path).
// Flush to CSV happens off-cycle (or at end of simulation).
class TelemetryManager {
public:
    static constexpr int RING_SIZE = 1024;

    explicit TelemetryManager(std::string csvPath = "telemetry/telemetry.csv");

    // Snapshot state into a telemetry packet and push to ring buffer.
    // Called from hot path — no allocation.
    void capture(const SatelliteState& state, ADCSMode mode,
                 double timestamp,
                 const EKFState& ekf = EKFState{},
                 bool faultActive = false,
                 const std::array<double,3>& wheelSpeeds = {});

    // Flush ring buffer to CSV file.  Call from outside hot path.
    void flush();

    // Total packets captured.
    [[nodiscard]] uint32_t packetCount() const noexcept { return seqCount_; }

    [[nodiscard]] const std::array<TelemetryPacket, RING_SIZE>& buffer() const noexcept {
        return ring_;
    }

private:
    std::string csvPath_;
    std::array<TelemetryPacket, RING_SIZE> ring_{};
    uint32_t   head_{0};
    uint32_t   seqCount_{0};
    uint32_t   flushHead_{0};
};

}  // namespace cubesat
