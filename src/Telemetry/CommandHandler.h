#pragma once

#include "CommandPacket.h"
#include "FlightSoftware/ADCSManager.h"

namespace cubesat {

// Command handler — dispatches incoming command packets to subsystems.
class CommandHandler {
public:
    explicit CommandHandler(ADCSManager& adcs) : adcs_(adcs) {}

    // Dispatch a command.  Returns true if it was executed; false if it was
    // rejected (unknown/unsupported command or invalid parameters).
    bool dispatch(const CommandPacket& pkt);

    // Total commands processed.
    [[nodiscard]] uint32_t commandCount() const noexcept { return cmdCount_; }

    // Commands rejected.
    [[nodiscard]] uint32_t rejectedCount() const noexcept { return rejected_; }

private:
    ADCSManager& adcs_;
    uint32_t     cmdCount_{0};
    uint32_t     rejected_{0};
};

}  // namespace cubesat
