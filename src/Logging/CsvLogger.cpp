#include "CsvLogger.h"
#include <iomanip>

namespace cubesat {

void CsvLogger::ensureOpen() {
    if (ofs_.is_open()) return;
    ofs_.open(path_, std::ios::app);
}

void CsvLogger::capture(const TelemetryData& d) {
    ensureOpen();
    if (!ofs_.is_open()) return;

    if (!headerWritten_) {
        ofs_ << "timestamp,px,py,pz,vx,vy,vz,qw,qx,qy,qz,ox,oy,oz,"
                "qw_est,qx_est,qy_est,qz_est,bx,by,bz,mode,fault\n";
        headerWritten_ = true;
    }

    ofs_ << std::fixed << std::setprecision(8)
         << d.timestamp << ','
         << d.position[0] << ',' << d.position[1] << ',' << d.position[2] << ','
         << d.velocity[0] << ',' << d.velocity[1] << ',' << d.velocity[2] << ','
         << d.attitude[0] << ',' << d.attitude[1] << ',' << d.attitude[2] << ',' << d.attitude[3] << ','
         << d.angularVelocity[0] << ',' << d.angularVelocity[1] << ',' << d.angularVelocity[2] << ','
         << d.attitudeEst[0]     << ',' << d.attitudeEst[1]     << ',' << d.attitudeEst[2] << ',' << d.attitudeEst[3] << ','
         << d.gyroBiasEst[0]     << ',' << d.gyroBiasEst[1]     << ',' << d.gyroBiasEst[2] << ','
         << static_cast<int>(d.adcsMode) << ','
         << (d.faultActive ? 1 : 0) << '\n';
}

}  // namespace cubesat
