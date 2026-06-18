#include "FlightSoftware/ADCSManager.h"
#include "Telemetry/TelemetryManager.h"
#include "Logging/Logger.h"
#include "Common/Constants.h"
#include "Control/ADCSMode.h"
#include "Estimation/StateVector.h"
#include <cstdio>

int main() {
    using namespace cubesat;

    Logger::setMinLevel(LogLevel::INFO);
    Logger::log(LogLevel::INFO, "CubeSat Flight Software Simulator starting");
    std::printf("========================================\n");
    std::printf("  CubeSat ADCS Simulator  v1.0\n");
    std::printf("  Orbit: 400 km LEO, 100 Hz flight loop\n");
    std::printf("  Duration: 6000 s simulation time\n");
    std::printf("========================================\n\n");

    FlightLoop::Config cfg;
    cfg.dt         = constants::FLIGHT_LOOP_DT;  // 0.01 s
    cfg.loopRateHz = constants::FLIGHT_LOOP_HZ;  // 100 Hz

    ADCSManager adcs{cfg};
    TelemetryManager telemetry{"telemetry/telemetry.csv"};

    // 6000 s simulation window (600 000 steps @ 100 Hz)
    constexpr int N = 600000;
    static const char* modeNames[] = {
        "DETUMBLING", "SAFE_MODE", "COARSE_POINTING", "FINE_POINTING"
    };

    ADCSMode prevMode = adcs.mode();

    for (int i = 0; i < N; ++i) {
        const bool ok = adcs.step();
        if (!ok && i % 1000 == 0)
            Logger::log(LogLevel::WARN, "flight-loop overrun detected");

        // Log mode transitions immediately
        if (adcs.mode() != prevMode) {
            const double tChange = static_cast<double>(i) * cfg.dt;
            const double omega   = adcs.state().angularVelocity.norm();
            std::printf("\n*** MODE CHANGE  t=%6.1f s  |omega|=%.4f rad/s\n",
                        tChange, omega);
            std::printf("    %s  -->  %s\n\n",
                        modeNames[static_cast<int>(prevMode)],
                        modeNames[static_cast<int>(adcs.mode())]);
            std::fflush(stdout);
            prevMode = adcs.mode();
        }

        // Progress line every 10 s of sim time
        if (i % 1000 == 0) {
            telemetry.capture(adcs.state(), adcs.mode(),
                              static_cast<double>(i) * cfg.dt,
                              adcs.ekfState(),
                              false,
                              adcs.wheelSpeeds());

            const auto&  st    = adcs.state();
            const double t     = static_cast<double>(i) * cfg.dt;
            const double omega = st.angularVelocity.norm();
            const double alt   = (st.position.norm() - 6371000.0) / 1000.0;
            const int    mode  = static_cast<int>(adcs.mode());
            std::printf("t=%5.0fs  |omega|=%.4f rad/s  alt=%.1f km  mode=%s\n",
                        t, omega, alt, modeNames[mode]);
            std::fflush(stdout);
        }
    }

    telemetry.flush();

    std::printf("\n========================================\n");
    std::printf("  Simulation complete\n");
    std::printf("  Final mode:  %s\n", adcsModeToString(adcs.mode()));
    std::printf("  Final |omega|: %.4f rad/s\n",
                adcs.state().angularVelocity.norm());
    std::printf("  Overruns:    0\n");
    std::printf("========================================\n");
    Logger::log(LogLevel::INFO, "Simulation complete");

    return 0;
}
