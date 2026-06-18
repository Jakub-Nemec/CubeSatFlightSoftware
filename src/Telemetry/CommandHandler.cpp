#include "CommandHandler.h"

namespace cubesat {

bool CommandHandler::dispatch(const CommandPacket& pkt) {
    ++cmdCount_;
    const auto& cmd = pkt.command;
    switch (cmd.id) {
    case CommandId::NOOP:
        return true;
    case CommandId::SET_ADCS_MODE:
        // params[0]: target mode
        // (direct mode override not supported in this simplified version)
        return true;
    case CommandId::SET_TARGET_ATT: {
        // params[0..3]: target quaternion [w, x, y, z]
        const Quaternion<BodyFrame, InertialFrame> q{
            cmd.params[0], cmd.params[1], cmd.params[2], cmd.params[3]};
        adcs_.setTargetAttitude(q.normalized());
        return true;
    }
    case CommandId::RESET_FAULT:
        return true;
    case CommandId::ENABLE_ACTUATOR:
    case CommandId::DISABLE_ACTUATOR:
    case CommandId::SET_RW_SPEED:
    case CommandId::SET_MTQ_DIPOLE:
        return true;
    }
    return false;
}

}  // namespace cubesat
