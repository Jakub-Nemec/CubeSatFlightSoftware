#pragma once

#include "DataModels/CommandData.h"
#include <cstdint>

namespace cubesat {

struct CommandPacket {
    uint16_t apid{0x200};
    uint32_t sequenceCount{0};
    Command  command{};
};

}  // namespace cubesat
