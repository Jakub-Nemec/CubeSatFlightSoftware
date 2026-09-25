#pragma once

#include <cstdint>
#include <array>

namespace cubesat {

enum class FaultType : uint8_t {
    NONE            = 0,
    GYRO_FAILURE    = 1,
    MAG_FAILURE     = 2,
    SUN_FAILURE     = 3,
    WHEEL_SATURATED = 4,
    WHEEL_FAILURE   = 5,
    WATCHDOG        = 6,  // flight loop repeatedly missed its deadline
    STAR_TRACKER_FAILURE = 7,
};

struct FaultStatus {
    bool     active{false};
    FaultType type{FaultType::NONE};
    uint32_t  firstDetectedTick{0};
    uint32_t  lastDetectedTick{0};
};

// Monitors system health and tracks active faults.
class FaultManager {
public:
    static constexpr int MAX_FAULTS = 8;

    void reportFault(FaultType t, uint32_t tick);
    void clearFault(FaultType t);

    [[nodiscard]] bool hasActiveFault()              const noexcept;
    [[nodiscard]] bool hasFault(FaultType t)          const noexcept;
    [[nodiscard]] FaultType primaryFault()            const noexcept;
    [[nodiscard]] uint8_t activeFaultMask()           const noexcept;

    void reset() noexcept;

private:
    std::array<FaultStatus, MAX_FAULTS> faults_{};
};

}  // namespace cubesat
