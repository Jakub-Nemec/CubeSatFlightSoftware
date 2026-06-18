#include <gtest/gtest.h>
#include "Telemetry/TelemetryPacket.h"
#include "DataModels/TelemetryData.h"

using namespace cubesat;

TEST(TelemetryPacket, DefaultAPID) {
    TelemetryPacket pkt;
    EXPECT_EQ(pkt.apid, 0x100u);
}

TEST(TelemetryPacket, CreateSetsSequenceCount) {
    TelemetryData d;
    d.timestamp = 42.0;
    const TelemetryPacket pkt = TelemetryPacket::create(7, d);
    EXPECT_EQ(pkt.sequenceCount, 7u);
    EXPECT_DOUBLE_EQ(pkt.data.timestamp, 42.0);
}

TEST(TelemetryPacket, FixedSizeNoHeap) {
    // Just verify we can stack-allocate an array of 100 packets
    TelemetryPacket arr[100];
    (void)arr;
    SUCCEED();
}
