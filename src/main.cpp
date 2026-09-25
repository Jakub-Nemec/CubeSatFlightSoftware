#include "Core/Scenario.h"
#include "Logging/Logger.h"
#include <cstdio>
#include <cstring>
#include <string>

namespace {

void usage(const char* prog) {
    std::printf("Usage: %s [scenario.json] [--telemetry PATH] [--quiet]\n\n"
                "  scenario.json    Scenario / configuration file (see config/simulation.json).\n"
                "                   Without it the built-in default mission is run.\n"
                "  --telemetry PATH Write telemetry CSV to PATH instead of the scenario's path.\n"
                "  --quiet          Only print the final summary.\n\n"
                "Exit status: 0 = all success criteria met, 1 = a criterion failed,\n"
                "             2 = invalid arguments or scenario file.\n", prog);
}

}  // namespace

int main(int argc, char** argv) {
    using namespace cubesat;

    std::string scenarioPath;
    std::string telemetryPath;
    bool quiet = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            usage(argv[0]);
            return 0;
        }
        if (std::strcmp(argv[i], "--quiet") == 0 || std::strcmp(argv[i], "-q") == 0) {
            quiet = true;
        } else if (std::strcmp(argv[i], "--telemetry") == 0 && i + 1 < argc) {
            telemetryPath = argv[++i];
        } else if (argv[i][0] != '-' && scenarioPath.empty()) {
            scenarioPath = argv[i];
        } else {
            std::fprintf(stderr, "unknown argument: %s\n\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    Scenario sc;
    try {
        if (!scenarioPath.empty()) sc = loadScenario(scenarioPath);
    } catch (const ScenarioError& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 2;
    }

    Logger::setMinLevel(quiet ? LogLevel::WARN : LogLevel::INFO);
    const auto& c = sc.loop;
    if (!quiet) {
        std::printf("========================================\n");
        std::printf("  CubeSat ADCS Simulator  v1.1\n");
        std::printf("  Scenario: %s\n", sc.name.c_str());
        std::printf("  Orbit: %.0f km, i = %.1f deg, %.0f Hz flight loop\n",
                    c.altitude / 1000.0, c.inclination * constants::RAD2DEG, c.loopRateHz);
        std::printf("  Duration: %.0f s simulation time\n", sc.duration);
        std::printf("========================================\n\n");
    }

    const ModeChangeCallback onMode = [quiet](double t, ADCSMode from, ADCSMode to, double omega) {
        if (quiet) return;
        std::printf("t=%8.1f s  %-15s -> %-15s  |omega|=%.4f rad/s\n",
                    t, adcsModeToString(from), adcsModeToString(to), omega);
        std::fflush(stdout);
    };

    const ScenarioResult r = runScenario(sc, telemetryPath, onMode);

    std::printf("\n========================================\n");
    std::printf("  %s: %s\n", sc.name.c_str(), r.passed ? "PASS" : "FAIL");
    std::printf("  Final mode:           %s\n", adcsModeToString(r.finalMode));
    std::printf("  Final |omega|:        %.5f rad/s\n", r.finalOmega);
    std::printf("  Final pointing error: %.4f deg\n", r.finalPointingErrorDeg);
    if (r.maxFinePointingErrorDeg > 0.0)
        std::printf("  Max FINE error:       %.4f deg\n", r.maxFinePointingErrorDeg);
    std::printf("  Max estimation error: %.4f deg\n", r.maxEstimationErrorDeg);
    std::printf("  Overruns:             %llu\n", static_cast<unsigned long long>(r.overruns));
    std::printf("  Telemetry packets:    %u (dropped %u)\n", r.telemetryPackets, r.telemetryDropped);
    if (r.commandsRejected > 0)
        std::printf("  Commands rejected:    %u\n", r.commandsRejected);
    if (!r.criteria.empty()) {
        std::printf("  Success criteria:\n");
        for (const auto& cr : r.criteria)
            std::printf("    [%s] %-34s %s\n", cr.passed ? "PASS" : "FAIL",
                        cr.name.c_str(), cr.detail.c_str());
    }
    std::printf("========================================\n");

    return r.passed ? 0 : 1;
}
