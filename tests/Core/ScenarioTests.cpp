#include <gtest/gtest.h>
#include "Core/Scenario.h"
#include <filesystem>
#include <string>

using namespace cubesat;

#ifndef CUBESAT_SOURCE_DIR
#error "CUBESAT_SOURCE_DIR must be defined by the build"
#endif

namespace {
std::string src(const char* rel) { return std::string(CUBESAT_SOURCE_DIR) + "/" + rel; }

std::string tmpCsv(const char* name) {
    return (std::filesystem::temp_directory_path() / "cubesat_tests" / name).string();
}
}  // namespace

TEST(Scenario, EmptyObjectGivesDefaults) {
    const Scenario sc = parseScenario("{}");
    const FlightLoop::Config def;
    EXPECT_DOUBLE_EQ(sc.loop.dt, def.dt);
    EXPECT_DOUBLE_EQ(sc.loop.altitude, def.altitude);
    EXPECT_DOUBLE_EQ(sc.loop.inclination, def.inclination);
    EXPECT_EQ(sc.loop.initialMode, def.initialMode);
    EXPECT_TRUE(sc.faults.empty());
}

// config/simulation.json documents the defaults — it must match the code.
TEST(Scenario, DefaultConfigFileMatchesBuiltInDefaults) {
    const Scenario file = loadScenario(src("config/simulation.json"));
    const Scenario def;
    const auto& a = file.loop;
    const auto& b = def.loop;
    EXPECT_DOUBLE_EQ(file.duration, def.duration);
    EXPECT_DOUBLE_EQ(a.dt, b.dt);
    EXPECT_DOUBLE_EQ(a.loopRateHz, b.loopRateHz);
    EXPECT_EQ(a.rngSeed, b.rngSeed);
    EXPECT_DOUBLE_EQ(a.altitude, b.altitude);
    EXPECT_NEAR(a.inclination, b.inclination, 1e-12);
    EXPECT_DOUBLE_EQ(a.Ixx, b.Ixx); EXPECT_DOUBLE_EQ(a.Iyy, b.Iyy); EXPECT_DOUBLE_EQ(a.Izz, b.Izz);
    EXPECT_EQ(a.initialAngularVelocity, b.initialAngularVelocity);
    EXPECT_DOUBLE_EQ(a.gyro.noiseStddev, b.gyro.noiseStddev);
    EXPECT_DOUBLE_EQ(a.magnetometer.noiseStddev, b.magnetometer.noiseStddev);
    EXPECT_DOUBLE_EQ(a.starTracker.updateRateHz, b.starTracker.updateRateHz);
    EXPECT_DOUBLE_EQ(a.rwInertia, b.rwInertia);
    EXPECT_DOUBLE_EQ(a.rwMaxTorque, b.rwMaxTorque);
    EXPECT_DOUBLE_EQ(a.mtqMaxDipole, b.mtqMaxDipole);
    EXPECT_DOUBLE_EQ(a.bdotGain, b.bdotGain);
    EXPECT_DOUBLE_EQ(a.pointingKp, b.pointingKp);
    EXPECT_DOUBLE_EQ(a.pointingKd, b.pointingKd);
    EXPECT_DOUBLE_EQ(a.maxSlewRate, b.maxSlewRate);
    EXPECT_DOUBLE_EQ(a.desatGain, b.desatGain);
    EXPECT_DOUBLE_EQ(a.modes.detumbleExitRate, b.modes.detumbleExitRate);
    EXPECT_DOUBLE_EQ(a.modes.fineEntryDeg, b.modes.fineEntryDeg);
    EXPECT_DOUBLE_EQ(a.modes.minDwellS, b.modes.minDwellS);
    EXPECT_EQ(a.aero.copOffset, b.aero.copOffset);
    EXPECT_EQ(a.checkTiming, b.checkTiming);
    EXPECT_EQ(a.watchdog.maxConsecutiveOverruns, b.watchdog.maxConsecutiveOverruns);
}

TEST(Scenario, AllScenarioFilesLoad) {
    for (const char* f : {"scenarios/detumbling.json", "scenarios/nominal_mission.json",
                          "scenarios/safe_mode.json", "scenarios/wheel_failure.json"}) {
        SCOPED_TRACE(f);
        EXPECT_NO_THROW((void)loadScenario(src(f)));
    }
}

TEST(Scenario, ParsesEventsAndCriteria) {
    const Scenario sc = parseScenario(R"({
        "initial_mode": "FINE_POINTING",
        "orbit": { "altitude_m": 500000, "inclination_deg": 97.4 },
        "fault_injections": [
            { "component": "reaction_wheel_y", "fault_type": "hard_failure", "time_s": 5 },
            { "component": "reaction_wheel_y", "fault_type": "recovery",     "time_s": 9 }
        ],
        "commands": [ { "time_s": 10, "command": "SET_TARGET_ATT", "params": [0, 1, 0, 0] } ],
        "success_criteria": { "mode_must_reach": "SAFE_MODE", "mode_reached_by_s": 6,
                              "final_mode": "FINE_POINTING", "overrun_count_max": 0 }
    })");
    EXPECT_EQ(sc.loop.initialMode, ADCSMode::FINE_POINTING);
    EXPECT_NEAR(sc.loop.inclination * constants::RAD2DEG, 97.4, 1e-12);
    ASSERT_EQ(sc.faults.size(), 2u);
    EXPECT_EQ(sc.faults[0].component, Scenario::FaultInjection::Component::WHEEL_Y);
    EXPECT_FALSE(sc.faults[1].failed);
    ASSERT_EQ(sc.commands.size(), 1u);
    EXPECT_EQ(sc.commands[0].id, CommandId::SET_TARGET_ATT);
    EXPECT_DOUBLE_EQ(sc.commands[0].params[1], 1.0);
    EXPECT_EQ(*sc.criteria.modeMustReach, ADCSMode::SAFE_MODE);
    EXPECT_EQ(*sc.criteria.overrunCountMax, 0u);
}

TEST(Scenario, CommentsAreAllowed) {
    EXPECT_NO_THROW((void)parseScenario("{ // comment\n \"duration_s\": 5 /* inline */ }"));
}

TEST(Scenario, RejectsInvalidInput) {
    const char* bad[] = {
        "{ not json",
        R"({ "duraton_s": 10 })",                                // typo → unknown key
        R"({ "orbit": { "altitude": 400000 } })",               // unknown nested key
        R"({ "duration_s": -1 })",
        R"({ "duration_s": "long" })",
        R"({ "initial_mode": "FINE" })",
        R"({ "orbit": { "type": "elliptic" } })",
        R"({ "spacecraft": { "inertia_kgm2": [0.1, 0, 0.1] } })",
        R"({ "target_attitude_quat_wxyz": [0, 0, 0, 0] })",
        R"({ "initial_state": { "angular_velocity_rad_s": [1, 2] } })",
        R"({ "fault_injections": [ { "component": "flux_capacitor", "time_s": 1 } ] })",
        R"({ "fault_injections": [ { "component": "gyro", "fault_type": "soft", "time_s": 1 } ] })",
        R"({ "commands": [ { "time_s": 1, "command": "SELF_DESTRUCT" } ] })",
        R"({ "control": { "modes": { "fine_entry_deg": 5, "fine_exit_deg": 2 } } })",
        R"({ "success_criteria": { "mode_reached_by_s": 10 } })",
        R"({ "seed": 1.5 })",
    };
    for (const char* j : bad) {
        SCOPED_TRACE(j);
        EXPECT_THROW((void)parseScenario(j), ScenarioError);
    }
}

TEST(Scenario, MissingFileIsReported) {
    EXPECT_THROW((void)loadScenario("/nonexistent/scenario.json"), ScenarioError);
}

TEST(Scenario, RunEvaluatesCriteria) {
    Scenario sc = parseScenario(R"({
        "duration_s": 20,
        "initial_mode": "FINE_POINTING",
        "initial_state": { "angular_velocity_rad_s": [0, 0, 0] },
        "fault_injections": [ { "component": "magnetometer", "time_s": 5 } ],
        "success_criteria": { "mode_must_reach": "SAFE_MODE", "mode_reached_by_s": 6 }
    })");
    const ScenarioResult ok = runScenario(sc, tmpCsv("run_ok.csv"));
    EXPECT_TRUE(ok.passed);
    EXPECT_NEAR(ok.firstEntry[static_cast<std::size_t>(ADCSMode::SAFE_MODE)], 5.0, 0.02);
    EXPECT_EQ(ok.telemetryPackets, 21u);  // t = 0 … 20 s at 1 Hz

    sc.criteria.finalMode = ADCSMode::FINE_POINTING;  // cannot hold: fault is latched
    const ScenarioResult bad = runScenario(sc, tmpCsv("run_bad.csv"));
    EXPECT_FALSE(bad.passed);
}

TEST(Scenario, ScriptedCommandsAreExecuted) {
    const Scenario sc = parseScenario(R"({
        "duration_s": 3,
        "commands": [ { "time_s": 1, "command": "SET_ADCS_MODE", "params": [1] },
                      { "time_s": 2, "command": "SET_RW_SPEED" } ],
        "success_criteria": { "mode_must_reach": "SAFE_MODE" }
    })");
    const ScenarioResult r = runScenario(sc, tmpCsv("run_cmd.csv"));
    EXPECT_TRUE(r.passed);
    EXPECT_EQ(r.commandsRejected, 1u);
}
