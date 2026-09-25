#pragma once

#include "Core/FlightLoop.h"
#include "DataModels/CommandData.h"
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace cubesat {

// A complete, reproducible simulation run: configuration, scripted events and
// pass/fail criteria.  Loaded from JSON (see config/simulation.json for the
// full schema with every field and its default).
struct Scenario {
    // Scripted hardware fault (or recovery) at a given time.
    struct FaultInjection {
        enum class Component : uint8_t {
            GYRO, MAGNETOMETER, SUN_SENSOR, STAR_TRACKER,
            WHEEL_X, WHEEL_Y, WHEEL_Z, MAGNETORQUER
        };
        double    time{0.0};   // [s]
        Component component{Component::GYRO};
        bool      failed{true};  // false = recovery (hardware works again)
    };

    // Scripted ground command at a given time.
    struct TimedCommand {
        double    time{0.0};   // [s]
        CommandId id{CommandId::NOOP};
        std::array<double, 8> params{};
    };

    struct Criteria {
        std::optional<double>   finalOmegaMax;          // [rad/s] true |ω| at end
        std::optional<ADCSMode> modeMustReach;          // mode entered at least once
        std::optional<double>   modeReachedBy;          // [s] ... no later than this
        std::optional<ADCSMode> finalMode;              // mode at end of run
        std::optional<double>   finePointingErrorMax;   // [deg] true error while in FINE (after settling)
        std::optional<double>   orbitRadiusDriftMax;    // fraction of initial radius
        std::optional<uint64_t> overrunCountMax;
        bool                    stateMustBeFinite{true};
    };

    std::string name{"Default mission"};
    std::string description;
    double      duration{3600.0};            // [s]
    std::string telemetryPath{"telemetry/telemetry.csv"};
    double      telemetryInterval{1.0};      // [s] between telemetry rows
    double      fineSettleTime{60.0};        // [s] in FINE before pointing error is judged
    FlightLoop::Config loop{};
    std::vector<FaultInjection> faults;
    std::vector<TimedCommand>   commands;
    Criteria    criteria;
};

// Thrown for unreadable files, malformed JSON, unknown keys or bad values.
class ScenarioError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// Parse a scenario from a JSON file / JSON text.  Unspecified fields keep
// their defaults; unknown keys are an error (catches typos).
[[nodiscard]] Scenario loadScenario(const std::string& path);
[[nodiscard]] Scenario parseScenario(const std::string& jsonText);

// Outcome of one criterion check.
struct CriterionResult {
    std::string name;
    bool        passed{false};
    std::string detail;
};

struct ScenarioResult {
    bool     passed{true};
    std::vector<CriterionResult> criteria;
    ADCSMode finalMode{ADCSMode::DETUMBLING};
    double   finalOmega{0.0};             // [rad/s]
    double   finalPointingErrorDeg{0.0};
    double   maxFinePointingErrorDeg{0.0};
    double   maxEstimationErrorDeg{0.0};  // after the estimator first converged
    std::array<double, ADCS_MODE_COUNT> firstEntry{};  // [s] first entry per mode, −1 = never
    uint64_t overruns{0};
    uint32_t telemetryPackets{0};
    uint32_t telemetryDropped{0};
    uint32_t commandsRejected{0};
};

// Called on every mode change: (time, from, to, true |ω|).
using ModeChangeCallback = std::function<void(double, ADCSMode, ADCSMode, double)>;

// Run a scenario to completion, writing telemetry and evaluating criteria.
// An empty telemetryOverride keeps the scenario's telemetry path.
[[nodiscard]] ScenarioResult runScenario(const Scenario& sc,
                                         const std::string& telemetryOverride = {},
                                         const ModeChangeCallback& onModeChange = {});

}  // namespace cubesat
