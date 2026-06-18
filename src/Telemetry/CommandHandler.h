#pragma once

#include "CommandPacket.h"
#include "FlightSoftware/ADCSManager.h"
#include <functional>

namespace cubesat {

// Command handler — dispatches incoming command packets to subsystems.
class CommandHandler {
public:
    explicit CommandHandler(ADCSManager& adcs) : adcs_(adcs) {}

    // Dispatch a command.  Returns true on success.
    bool dispatch(const CommandPacket& pkt);

    // Total commands processed.
    [[nodiscard]] uint32_t commandCount() const noexcept { return cmdCount_; }

private:
    ADCSManager& adcs_;
    uint32_t     cmdCount_{0};
};

}  // namespace cubesat
