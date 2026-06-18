#pragma once

#include "DataModels/TelemetryData.h"
#include <cstdint>

namespace cubesat {

// Fixed-size telemetry packet (CCSDS-inspired, no heap allocation).
struct TelemetryPacket {
    uint16_t    apid{0x100};          // Application Process Identifier
    uint32_t    sequenceCount{0};
    TelemetryData data{};

    // Populate from a TelemetryData struct (copy — no alloc)
    static TelemetryPacket create(uint32_t seqCnt, const TelemetryData& d) {
        TelemetryPacket pkt;
        pkt.sequenceCount = seqCnt;
        pkt.data = d;
        return pkt;
    }
};

}  // namespace cubesat
