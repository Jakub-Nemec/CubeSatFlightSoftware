#pragma once

#include <cstdint>
#include <array>

namespace cubesat {

enum class CommandId : uint16_t {
    NOOP               = 0x0000,
    SET_ADCS_MODE      = 0x0100,
    SET_TARGET_ATT     = 0x0101,
    ENABLE_ACTUATOR    = 0x0200,
    DISABLE_ACTUATOR   = 0x0201,
    RESET_FAULT        = 0x0300,
    SET_RW_SPEED       = 0x0400,
    SET_MTQ_DIPOLE     = 0x0401,
};

struct Command {
    CommandId id{CommandId::NOOP};
    std::array<double, 8> params{};  // command-specific payload
    uint32_t sequenceNumber{0};
    double timestamp{0.0};
};

}  // namespace cubesat
