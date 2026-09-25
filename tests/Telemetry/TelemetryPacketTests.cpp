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

// ---- TelemetryManager ------------------------------------------------------

#include "Telemetry/TelemetryManager.h"
#include <filesystem>
#include <fstream>
#include <string>

namespace {
std::filesystem::path tempCsv(const char* name) {
    return std::filesystem::temp_directory_path() / "cubesat_tests" / name;
}

std::size_t countLines(const std::filesystem::path& p) {
    std::ifstream ifs(p);
    std::size_t n = 0;
    for (std::string line; std::getline(ifs, line);) ++n;
    return n;
}
}  // namespace

TEST(TelemetryManager, CreatesDirectoryAndWritesSingleHeader) {
    const auto path = tempCsv("sub/dir/tm.csv");
    std::filesystem::remove_all(path.parent_path());

    for (int run = 0; run < 2; ++run) {  // second run must truncate, not append
        TelemetryManager tm{path.string()};
        ASSERT_TRUE(tm.isOpen());
        SatelliteState s;
        tm.capture(s, ADCSMode::DETUMBLING, 0.0);
        tm.capture(s, ADCSMode::DETUMBLING, 1.0);
        tm.flush();
        tm.flush();  // idempotent
    }
    EXPECT_EQ(countLines(path), 3u);  // header + 2 rows
}

TEST(TelemetryManager, OverflowDropsOldestInsteadOfCorrupting) {
    const auto path = tempCsv("overflow.csv");
    {
        TelemetryManager tm{path.string()};
        SatelliteState s;
        const uint32_t extra = 10;
        for (uint32_t i = 0; i < TelemetryManager::RING_SIZE + extra; ++i)
            tm.capture(s, ADCSMode::DETUMBLING, static_cast<double>(i));
        EXPECT_EQ(tm.droppedCount(), extra);
        tm.flush();
    }
    EXPECT_EQ(countLines(path), 1u + TelemetryManager::RING_SIZE);

    // First data row is the oldest packet that survived
    std::ifstream ifs(path);
    std::string header, first;
    std::getline(ifs, header);
    std::getline(ifs, first);
    EXPECT_EQ(std::stod(first.substr(0, first.find(','))), 10.0);
}

TEST(TelemetryManager, NeedsFlushAtHalfCapacity) {
    TelemetryManager tm{tempCsv("half.csv").string()};
    SatelliteState s;
    for (uint32_t i = 0; i < TelemetryManager::RING_SIZE / 2 - 1; ++i)
        tm.capture(s, ADCSMode::DETUMBLING, 0.0);
    EXPECT_FALSE(tm.needsFlush());
    tm.capture(s, ADCSMode::DETUMBLING, 0.0);
    EXPECT_TRUE(tm.needsFlush());
    tm.flush();
    EXPECT_FALSE(tm.needsFlush());
}
