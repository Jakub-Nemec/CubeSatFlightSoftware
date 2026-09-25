#include "CommandHandler.h"
#include <cmath>

namespace cubesat {

namespace {
bool allFinite(const std::array<double, 8>& p, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i)
        if (!std::isfinite(p[i])) return false;
    return true;
}
}  // namespace

bool CommandHandler::dispatch(const CommandPacket& pkt) {
    ++cmdCount_;
    const auto& cmd = pkt.command;
    const auto& p   = cmd.params;
    switch (cmd.id) {
    case CommandId::NOOP:
        return true;

    case CommandId::SET_ADCS_MODE: {
        // params[0]: target mode (0–3)
        if (!allFinite(p, 1)) break;
        const double m = p[0];
        if (m < 0.0 || m >= ADCS_MODE_COUNT || m != std::floor(m)) break;
        adcs_.commandMode(static_cast<ADCSMode>(static_cast<int>(m)));
        return true;
    }

    case CommandId::SET_TARGET_ATT: {
        // params[0..3]: target quaternion [w, x, y, z] — must be finite and non-zero
        if (!allFinite(p, 4)) break;
        const Quaternion<BodyFrame, InertialFrame> q{p[0], p[1], p[2], p[3]};
        if (q.norm() < 1e-6) break;
        adcs_.setTargetAttitude(q.normalized());
        return true;
    }

    case CommandId::RESET_FAULT:
        // Clears all latched faults; any still-present failure is
        // re-detected on the next flight-loop step.
        adcs_.resetFaults();
        return true;

    case CommandId::ENABLE_ACTUATOR:
    case CommandId::DISABLE_ACTUATOR: {
        // params[0]: actuator index — 0/1/2 = reaction wheel X/Y/Z, 3 = magnetorquer
        if (!allFinite(p, 1) || p[0] != std::floor(p[0])) break;
        return adcs_.setActuatorEnabled(static_cast<int>(p[0]),
                                        cmd.id == CommandId::ENABLE_ACTUATOR);
    }

    case CommandId::SET_RW_SPEED:
    case CommandId::SET_MTQ_DIPOLE:
        // Direct actuator overrides are not supported: the ADCS owns the
        // actuators in every mode.  Rejected rather than silently accepted.
        break;
    }
    ++rejected_;
    return false;
}

}  // namespace cubesat
