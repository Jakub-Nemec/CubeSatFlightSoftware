#include "TelemetryManager.h"
#include "Estimation/StateVector.h"
#include "Logging/Logger.h"
#include <filesystem>
#include <iomanip>
#include <system_error>

namespace cubesat {

TelemetryManager::TelemetryManager(std::string csvPath) : csvPath_(std::move(csvPath)) {
    const std::filesystem::path parent = std::filesystem::path(csvPath_).parent_path();
    if (!parent.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(parent, ec);
    }

    ofs_.open(csvPath_, std::ios::out | std::ios::trunc);
    if (!ofs_) {
        Logger::log(LogLevel::ERROR, "telemetry: cannot open CSV file for writing");
        return;
    }

    ofs_ << "timestamp,"
            "px,py,pz,vx,vy,vz,"
            "qw,qx,qy,qz,"
            "ox,oy,oz,"
            "qw_est,qx_est,qy_est,qz_est,"
            "bx_est,by_est,bz_est,"
            "rw_x,rw_y,rw_z,"
            "mode,fault,fault_mask\n";
}

TelemetryManager::~TelemetryManager() {
    flush();
}

void TelemetryManager::capture(const SatelliteState& state, ADCSMode mode,
                                 double timestamp,
                                 const EKFState& ekf,
                                 bool faultActive,
                                 const std::array<double,3>& wheelSpeeds,
                                 uint8_t faultMask)
{
    TelemetryData d;
    d.timestamp = timestamp;
    d.position  = {state.position.x(), state.position.y(), state.position.z()};
    d.velocity  = {state.velocity.x(), state.velocity.y(), state.velocity.z()};
    d.attitude  = {state.attitude.w(), state.attitude.x(),
                   state.attitude.y(), state.attitude.z()};
    d.angularVelocity = {state.angularVelocity.x(),
                         state.angularVelocity.y(),
                         state.angularVelocity.z()};
    d.attitudeEst = {ekf.attitude.w(), ekf.attitude.x(),
                     ekf.attitude.y(), ekf.attitude.z()};
    d.gyroBiasEst = {ekf.gyroBias.x(), ekf.gyroBias.y(), ekf.gyroBias.z()};
    d.reactionWheelSpeed = wheelSpeeds;
    d.adcsMode     = static_cast<uint8_t>(mode);
    d.faultActive  = faultActive;
    d.activeFaults = faultMask;

    if (pending() >= RING_SIZE) {
        // Buffer full: the slot we are about to write still holds the oldest
        // unflushed packet.  Drop it rather than emitting corrupted rows.
        ++flushHead_;
        ++dropped_;
    }

    ring_[seqCount_ % RING_SIZE] = TelemetryPacket::create(seqCount_, d);
    ++seqCount_;
}

void TelemetryManager::flush() {
    if (!ofs_) return;

    ofs_ << std::fixed << std::setprecision(6);
    while (flushHead_ != seqCount_) {
        const auto& d = ring_[flushHead_ % RING_SIZE].data;
        ofs_ << d.timestamp << ','
             << d.position[0] << ',' << d.position[1] << ',' << d.position[2] << ','
             << d.velocity[0] << ',' << d.velocity[1] << ',' << d.velocity[2] << ','
             << d.attitude[0] << ',' << d.attitude[1] << ',' << d.attitude[2] << ',' << d.attitude[3] << ','
             << d.angularVelocity[0] << ',' << d.angularVelocity[1] << ',' << d.angularVelocity[2] << ','
             << d.attitudeEst[0] << ',' << d.attitudeEst[1] << ',' << d.attitudeEst[2] << ',' << d.attitudeEst[3] << ','
             << d.gyroBiasEst[0] << ',' << d.gyroBiasEst[1] << ',' << d.gyroBiasEst[2] << ','
             << d.reactionWheelSpeed[0] << ',' << d.reactionWheelSpeed[1] << ',' << d.reactionWheelSpeed[2] << ','
             << static_cast<int>(d.adcsMode) << ','
             << (d.faultActive ? 1 : 0) << ','
             << static_cast<int>(d.activeFaults) << '\n';
        ++flushHead_;
    }
    ofs_.flush();
}

}  // namespace cubesat
