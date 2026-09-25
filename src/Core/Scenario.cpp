#include "Scenario.h"
#include "FlightSoftware/ADCSManager.h"
#include "Telemetry/CommandHandler.h"
#include "Telemetry/TelemetryManager.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <sstream>

namespace cubesat {

using nlohmann::json;

namespace {

// ---- parsing helpers --------------------------------------------------------

[[noreturn]] void fail(const std::string& where, const std::string& what) {
    throw ScenarioError(where + ": " + what);
}

// Reject keys that are not in the allowed list (catches typos in scenarios).
void checkKeys(const json& obj, const std::string& where,
               std::initializer_list<const char*> allowed) {
    if (!obj.is_object()) fail(where, "expected an object");
    for (const auto& [key, value] : obj.items()) {
        (void)value;
        const bool known = std::any_of(allowed.begin(), allowed.end(),
                                       [&](const char* a) { return key == a; });
        if (!known) fail(where, "unknown key \"" + key + "\"");
    }
}

double getNumber(const json& obj, const char* key, const std::string& where, double def) {
    if (!obj.contains(key)) return def;
    const json& v = obj.at(key);
    if (!v.is_number()) fail(where + "." + key, "expected a number");
    const double d = v.get<double>();
    if (!std::isfinite(d)) fail(where + "." + key, "must be finite");
    return d;
}

double getPositive(const json& obj, const char* key, const std::string& where, double def) {
    const double d = getNumber(obj, key, where, def);
    if (!(d > 0.0)) fail(where + "." + key, "must be > 0");
    return d;
}

double getNonNegative(const json& obj, const char* key, const std::string& where, double def) {
    const double d = getNumber(obj, key, where, def);
    if (d < 0.0) fail(where + "." + key, "must be >= 0");
    return d;
}

bool getBool(const json& obj, const char* key, const std::string& where, bool def) {
    if (!obj.contains(key)) return def;
    const json& v = obj.at(key);
    if (!v.is_boolean()) fail(where + "." + key, "expected true/false");
    return v.get<bool>();
}

std::string getString(const json& obj, const char* key, const std::string& where,
                      const std::string& def) {
    if (!obj.contains(key)) return def;
    const json& v = obj.at(key);
    if (!v.is_string()) fail(where + "." + key, "expected a string");
    return v.get<std::string>();
}

template <std::size_t N>
std::array<double, N> getArray(const json& v, const std::string& where) {
    if (!v.is_array() || v.size() != N)
        fail(where, "expected an array of " + std::to_string(N) + " numbers");
    std::array<double, N> out{};
    for (std::size_t i = 0; i < N; ++i) {
        if (!v[i].is_number()) fail(where, "expected numbers");
        out[i] = v[i].get<double>();
        if (!std::isfinite(out[i])) fail(where, "values must be finite");
    }
    return out;
}

Vector3<BodyFrame> getVec3(const json& obj, const char* key, const std::string& where,
                           const Vector3<BodyFrame>& def) {
    if (!obj.contains(key)) return def;
    const auto a = getArray<3>(obj.at(key), where + "." + key);
    return {a[0], a[1], a[2]};
}

Quaternion<BodyFrame, InertialFrame> getQuat(const json& obj, const char* key,
                                             const std::string& where,
                                             const Quaternion<BodyFrame, InertialFrame>& def) {
    if (!obj.contains(key)) return def;
    const auto a = getArray<4>(obj.at(key), where + "." + key);
    const Quaternion<BodyFrame, InertialFrame> q{a[0], a[1], a[2], a[3]};
    if (q.norm() < 1e-6) fail(where + "." + key, "quaternion must be non-zero");
    return q.normalized();
}

ADCSMode parseMode(const json& v, const std::string& where) {
    if (!v.is_string()) fail(where, "expected a mode name");
    ADCSMode m{};
    if (!adcsModeFromString(v.get<std::string>().c_str(), m))
        fail(where, "unknown mode \"" + v.get<std::string>() +
                    "\" (DETUMBLING, SAFE_MODE, COARSE_POINTING, FINE_POINTING)");
    return m;
}

Scenario::FaultInjection::Component parseComponent(const std::string& s, const std::string& where) {
    using C = Scenario::FaultInjection::Component;
    if (s == "gyroscope" || s == "gyro")          return C::GYRO;
    if (s == "magnetometer")                      return C::MAGNETOMETER;
    if (s == "sun_sensor")                        return C::SUN_SENSOR;
    if (s == "star_tracker")                      return C::STAR_TRACKER;
    if (s == "reaction_wheel_x")                  return C::WHEEL_X;
    if (s == "reaction_wheel_y")                  return C::WHEEL_Y;
    if (s == "reaction_wheel_z")                  return C::WHEEL_Z;
    if (s == "magnetorquer")                      return C::MAGNETORQUER;
    fail(where, "unknown component \"" + s + "\"");
}

CommandId parseCommandId(const std::string& s, const std::string& where) {
    if (s == "NOOP")             return CommandId::NOOP;
    if (s == "SET_ADCS_MODE")    return CommandId::SET_ADCS_MODE;
    if (s == "SET_TARGET_ATT")   return CommandId::SET_TARGET_ATT;
    if (s == "ENABLE_ACTUATOR")  return CommandId::ENABLE_ACTUATOR;
    if (s == "DISABLE_ACTUATOR") return CommandId::DISABLE_ACTUATOR;
    if (s == "RESET_FAULT")      return CommandId::RESET_FAULT;
    if (s == "SET_RW_SPEED")     return CommandId::SET_RW_SPEED;
    if (s == "SET_MTQ_DIPOLE")   return CommandId::SET_MTQ_DIPOLE;
    fail(where, "unknown command \"" + s + "\"");
}

// ---- section parsers ---------------------------------------------------------

void parseOrbit(const json& o, FlightLoop::Config& c) {
    const std::string w = "orbit";
    checkKeys(o, w, {"type", "altitude_m", "inclination_deg"});
    if (getString(o, "type", w, "circular") != "circular")
        fail(w + ".type", "only \"circular\" is supported");
    c.altitude    = getPositive(o, "altitude_m", w, c.altitude);
    c.inclination = getNumber(o, "inclination_deg", w, c.inclination * constants::RAD2DEG) *
                    constants::DEG2RAD;
}

void parseEnvironment(const json& e, FlightLoop::Config& c) {
    const std::string w = "environment";
    checkKeys(e, w, {"gravity_gradient", "aero_drag", "eclipse", "magnetic_field",
                     "atmospheric_density_kg_m3", "drag_coefficient", "drag_area_m2",
                     "cop_offset_m"});
    c.enableGravGrad = getBool(e, "gravity_gradient", w, c.enableGravGrad);
    c.enableAeroDrag = getBool(e, "aero_drag", w, c.enableAeroDrag);
    c.enableEclipse  = getBool(e, "eclipse", w, c.enableEclipse);
    c.aero.atmoRho   = getNonNegative(e, "atmospheric_density_kg_m3", w, c.aero.atmoRho);
    c.aero.dragCoeff = getNonNegative(e, "drag_coefficient", w, c.aero.dragCoeff);
    c.aero.area_m2   = getNonNegative(e, "drag_area_m2", w, c.aero.area_m2);
    c.aero.copOffset = getVec3(e, "cop_offset_m", w, c.aero.copOffset);
    if (e.contains("magnetic_field")) {
        const json& m = e.at("magnetic_field");
        const std::string wm = w + ".magnetic_field";
        checkKeys(m, wm, {"model", "earth_rotation"});
        const std::string model = getString(m, "model", wm, "tilted_dipole");
        if (model == "axial_dipole")       c.magField = EarthMagneticField::axialDipole();
        else if (model != "tilted_dipole") fail(wm + ".model", "expected tilted_dipole or axial_dipole");
        c.magField.earthRotation = getBool(m, "earth_rotation", wm, c.magField.earthRotation);
    }
}

void parseSpacecraft(const json& s, FlightLoop::Config& c) {
    const std::string w = "spacecraft";
    checkKeys(s, w, {"inertia_kgm2"});
    if (s.contains("inertia_kgm2")) {
        const auto I = getArray<3>(s.at("inertia_kgm2"), w + ".inertia_kgm2");
        if (!(I[0] > 0 && I[1] > 0 && I[2] > 0)) fail(w + ".inertia_kgm2", "must be > 0");
        c.Ixx = I[0]; c.Iyy = I[1]; c.Izz = I[2];
    }
}

void parseSensors(const json& s, FlightLoop::Config& c) {
    const std::string w = "sensors";
    checkKeys(s, w, {"gyro", "magnetometer", "sun_sensor", "star_tracker"});
    if (s.contains("gyro")) {
        const json& g = s.at("gyro"); const std::string wg = w + ".gyro";
        checkKeys(g, wg, {"noise_rad_s", "bias_random_walk", "initial_bias_rad_s"});
        c.gyro.noiseStddev = getNonNegative(g, "noise_rad_s", wg, c.gyro.noiseStddev);
        c.gyro.biasStddev  = getNonNegative(g, "bias_random_walk", wg, c.gyro.biasStddev);
        c.gyro.initialBias = getNumber(g, "initial_bias_rad_s", wg, c.gyro.initialBias);
    }
    if (s.contains("magnetometer")) {
        const json& m = s.at("magnetometer"); const std::string wm = w + ".magnetometer";
        checkKeys(m, wm, {"noise_T"});
        c.magnetometer.noiseStddev = getNonNegative(m, "noise_T", wm, c.magnetometer.noiseStddev);
    }
    if (s.contains("sun_sensor")) {
        const json& m = s.at("sun_sensor"); const std::string wm = w + ".sun_sensor";
        checkKeys(m, wm, {"noise_rad"});
        c.sunSensor.noiseStddev = getNonNegative(m, "noise_rad", wm, c.sunSensor.noiseStddev);
    }
    if (s.contains("star_tracker")) {
        const json& m = s.at("star_tracker"); const std::string wm = w + ".star_tracker";
        checkKeys(m, wm, {"enabled", "noise_rad", "update_rate_hz", "max_rate_rad_s"});
        c.useStarTracker           = getBool(m, "enabled", wm, c.useStarTracker);
        c.starTracker.noiseStddev  = getNonNegative(m, "noise_rad", wm, c.starTracker.noiseStddev);
        c.starTracker.updateRateHz = getPositive(m, "update_rate_hz", wm, c.starTracker.updateRateHz);
        c.starTracker.maxRate      = getPositive(m, "max_rate_rad_s", wm, c.starTracker.maxRate);
    }
}

void parseActuators(const json& a, FlightLoop::Config& c) {
    const std::string w = "actuators";
    checkKeys(a, w, {"reaction_wheel", "magnetorquer"});
    if (a.contains("reaction_wheel")) {
        const json& r = a.at("reaction_wheel"); const std::string wr = w + ".reaction_wheel";
        checkKeys(r, wr, {"inertia_kgm2", "max_speed_rad_s", "max_torque_Nm"});
        c.rwInertia   = getPositive(r, "inertia_kgm2", wr, c.rwInertia);
        c.rwMaxSpeed  = getPositive(r, "max_speed_rad_s", wr, c.rwMaxSpeed);
        c.rwMaxTorque = getPositive(r, "max_torque_Nm", wr, c.rwMaxTorque);
    }
    if (a.contains("magnetorquer")) {
        const json& m = a.at("magnetorquer"); const std::string wm = w + ".magnetorquer";
        checkKeys(m, wm, {"max_dipole_Am2"});
        c.mtqMaxDipole = getPositive(m, "max_dipole_Am2", wm, c.mtqMaxDipole);
    }
}

void parseControl(const json& k, FlightLoop::Config& c) {
    const std::string w = "control";
    checkKeys(k, w, {"bdot_gain", "safe_mode_bdot_scale", "pointing_kp", "pointing_kd",
                     "max_slew_rate_rad_s", "desat_gain", "modes"});
    c.bdotGain          = getNonNegative(k, "bdot_gain", w, c.bdotGain);
    c.safeModeBdotScale = getNonNegative(k, "safe_mode_bdot_scale", w, c.safeModeBdotScale);
    c.pointingKp        = getNonNegative(k, "pointing_kp", w, c.pointingKp);
    c.pointingKd        = getNonNegative(k, "pointing_kd", w, c.pointingKd);
    c.maxSlewRate       = getNonNegative(k, "max_slew_rate_rad_s", w, c.maxSlewRate);
    c.desatGain         = getNonNegative(k, "desat_gain", w, c.desatGain);
    if (k.contains("modes")) {
        const json& m = k.at("modes"); const std::string wm = w + ".modes";
        checkKeys(m, wm, {"detumble_exit_rate_rad_s", "detumble_entry_rate_rad_s",
                          "fine_entry_deg", "fine_exit_deg", "fine_entry_rate_rad_s",
                          "min_dwell_s"});
        auto& t = c.modes;
        t.detumbleExitRate  = getPositive(m, "detumble_exit_rate_rad_s", wm, t.detumbleExitRate);
        t.detumbleEntryRate = getPositive(m, "detumble_entry_rate_rad_s", wm, t.detumbleEntryRate);
        t.fineEntryDeg      = getPositive(m, "fine_entry_deg", wm, t.fineEntryDeg);
        t.fineExitDeg       = getPositive(m, "fine_exit_deg", wm, t.fineExitDeg);
        t.fineEntryRate     = getPositive(m, "fine_entry_rate_rad_s", wm, t.fineEntryRate);
        t.minDwellS         = getNonNegative(m, "min_dwell_s", wm, t.minDwellS);
        if (t.detumbleEntryRate <= t.detumbleExitRate)
            fail(wm, "detumble_entry_rate_rad_s must exceed detumble_exit_rate_rad_s (hysteresis)");
        if (t.fineExitDeg <= t.fineEntryDeg)
            fail(wm, "fine_exit_deg must exceed fine_entry_deg (hysteresis)");
    }
}

void parseCriteria(const json& k, Scenario::Criteria& cr) {
    const std::string w = "success_criteria";
    checkKeys(k, w, {"final_omega_norm_max_rad_s", "mode_must_reach", "mode_reached_by_s",
                     "final_mode", "fine_pointing_error_max_deg",
                     "orbit_radius_drift_max_fraction", "overrun_count_max",
                     "state_must_be_finite"});
    if (k.contains("final_omega_norm_max_rad_s"))
        cr.finalOmegaMax = getNonNegative(k, "final_omega_norm_max_rad_s", w, 0.0);
    if (k.contains("mode_must_reach"))
        cr.modeMustReach = parseMode(k.at("mode_must_reach"), w + ".mode_must_reach");
    if (k.contains("mode_reached_by_s")) {
        if (!cr.modeMustReach) fail(w + ".mode_reached_by_s", "requires mode_must_reach");
        cr.modeReachedBy = getNonNegative(k, "mode_reached_by_s", w, 0.0);
    }
    if (k.contains("final_mode"))
        cr.finalMode = parseMode(k.at("final_mode"), w + ".final_mode");
    if (k.contains("fine_pointing_error_max_deg"))
        cr.finePointingErrorMax = getNonNegative(k, "fine_pointing_error_max_deg", w, 0.0);
    if (k.contains("orbit_radius_drift_max_fraction"))
        cr.orbitRadiusDriftMax = getNonNegative(k, "orbit_radius_drift_max_fraction", w, 0.0);
    if (k.contains("overrun_count_max"))
        cr.overrunCountMax = static_cast<uint64_t>(getNonNegative(k, "overrun_count_max", w, 0.0));
    cr.stateMustBeFinite = getBool(k, "state_must_be_finite", w, cr.stateMustBeFinite);
}

}  // namespace

// ---- public API ---------------------------------------------------------------

Scenario parseScenario(const std::string& jsonText) {
    json j;
    try {
        j = json::parse(jsonText, nullptr, true, /*ignore_comments=*/true);
    } catch (const json::parse_error& e) {
        throw ScenarioError(std::string("invalid JSON: ") + e.what());
    }

    checkKeys(j, "scenario", {"name", "description", "duration_s", "dt_s", "loop_rate_hz",
                              "seed", "orbit", "environment", "spacecraft", "initial_state",
                              "initial_mode", "target_attitude_quat_wxyz", "sensors",
                              "actuators", "control", "timing", "fault_injections",
                              "commands", "success_criteria", "telemetry_output",
                              "telemetry_interval_s", "fine_settle_time_s"});

    Scenario sc;
    auto& c = sc.loop;
    const std::string w = "scenario";
    sc.name        = getString(j, "name", w, sc.name);
    sc.description = getString(j, "description", w, sc.description);
    sc.duration    = getPositive(j, "duration_s", w, sc.duration);
    c.dt           = getPositive(j, "dt_s", w, c.dt);
    c.loopRateHz   = getPositive(j, "loop_rate_hz", w, 1.0 / c.dt);
    if (j.contains("seed")) {
        const double s = getNonNegative(j, "seed", w, 0.0);
        if (s != std::floor(s)) fail("scenario.seed", "must be an integer");
        c.rngSeed = static_cast<uint64_t>(s);
    }
    sc.telemetryPath     = getString(j, "telemetry_output", w, sc.telemetryPath);
    sc.telemetryInterval = getPositive(j, "telemetry_interval_s", w, sc.telemetryInterval);
    sc.fineSettleTime    = getNonNegative(j, "fine_settle_time_s", w, sc.fineSettleTime);

    if (j.contains("orbit"))       parseOrbit(j.at("orbit"), c);
    if (j.contains("environment")) parseEnvironment(j.at("environment"), c);
    if (j.contains("spacecraft"))  parseSpacecraft(j.at("spacecraft"), c);
    if (j.contains("sensors"))     parseSensors(j.at("sensors"), c);
    if (j.contains("actuators"))   parseActuators(j.at("actuators"), c);
    if (j.contains("control"))     parseControl(j.at("control"), c);

    if (j.contains("initial_state")) {
        const json& s = j.at("initial_state");
        const std::string ws = "initial_state";
        checkKeys(s, ws, {"angular_velocity_rad_s", "attitude_quat_wxyz"});
        c.initialAngularVelocity = getVec3(s, "angular_velocity_rad_s", ws, c.initialAngularVelocity);
        c.initialAttitude        = getQuat(s, "attitude_quat_wxyz", ws, c.initialAttitude);
    }
    if (j.contains("initial_mode"))
        c.initialMode = parseMode(j.at("initial_mode"), "scenario.initial_mode");
    c.targetAttitude = getQuat(j, "target_attitude_quat_wxyz", w, c.targetAttitude);

    if (j.contains("timing")) {
        const json& t = j.at("timing");
        checkKeys(t, "timing", {"check_timing", "watchdog_max_overruns"});
        c.checkTiming = getBool(t, "check_timing", "timing", c.checkTiming);
        c.watchdog.maxConsecutiveOverruns = static_cast<uint32_t>(
            getPositive(t, "watchdog_max_overruns", "timing", c.watchdog.maxConsecutiveOverruns));
    }

    if (j.contains("fault_injections")) {
        const json& arr = j.at("fault_injections");
        if (!arr.is_array()) fail("fault_injections", "expected an array");
        for (std::size_t i = 0; i < arr.size(); ++i) {
            const std::string wf = "fault_injections[" + std::to_string(i) + "]";
            const json& f = arr[i];
            checkKeys(f, wf, {"component", "fault_type", "time_s"});
            Scenario::FaultInjection fi;
            fi.time = getNonNegative(f, "time_s", wf, 0.0);
            if (!f.contains("component")) fail(wf, "missing \"component\"");
            fi.component = parseComponent(getString(f, "component", wf, ""), wf + ".component");
            const std::string type = getString(f, "fault_type", wf, "hard_failure");
            if (type == "hard_failure")  fi.failed = true;
            else if (type == "recovery") fi.failed = false;
            else fail(wf + ".fault_type", "expected hard_failure or recovery");
            sc.faults.push_back(fi);
        }
    }

    if (j.contains("commands")) {
        const json& arr = j.at("commands");
        if (!arr.is_array()) fail("commands", "expected an array");
        for (std::size_t i = 0; i < arr.size(); ++i) {
            const std::string wc = "commands[" + std::to_string(i) + "]";
            const json& cj = arr[i];
            checkKeys(cj, wc, {"time_s", "command", "params"});
            Scenario::TimedCommand tc;
            tc.time = getNonNegative(cj, "time_s", wc, 0.0);
            if (!cj.contains("command")) fail(wc, "missing \"command\"");
            tc.id = parseCommandId(getString(cj, "command", wc, ""), wc + ".command");
            if (cj.contains("params")) {
                const json& p = cj.at("params");
                if (!p.is_array() || p.size() > tc.params.size())
                    fail(wc + ".params", "expected an array of at most 8 numbers");
                for (std::size_t k = 0; k < p.size(); ++k) {
                    if (!p[k].is_number()) fail(wc + ".params", "expected numbers");
                    tc.params[k] = p[k].get<double>();
                }
            }
            sc.commands.push_back(tc);
        }
    }

    if (j.contains("success_criteria")) parseCriteria(j.at("success_criteria"), sc.criteria);

    // Build the loop once to validate the physical configuration (e.g. inertia)
    try {
        const FlightLoop probe{c};
        (void)probe;
    } catch (const std::exception& e) {
        throw ScenarioError(std::string("invalid configuration: ") + e.what());
    }
    return sc;
}

Scenario loadScenario(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs) throw ScenarioError("cannot open scenario file: " + path);
    std::stringstream ss;
    ss << ifs.rdbuf();
    try {
        return parseScenario(ss.str());
    } catch (const ScenarioError& e) {
        throw ScenarioError(path + ": " + e.what());
    }
}

// ---- runner -------------------------------------------------------------------

namespace {

void applyFault(ADCSManager& adcs, const Scenario::FaultInjection& f) {
    using C = Scenario::FaultInjection::Component;
    switch (f.component) {
    case C::GYRO:         adcs.injectSensorFault(SensorId::GYRO, f.failed);         break;
    case C::MAGNETOMETER: adcs.injectSensorFault(SensorId::MAGNETOMETER, f.failed); break;
    case C::SUN_SENSOR:   adcs.injectSensorFault(SensorId::SUN_SENSOR, f.failed);   break;
    case C::STAR_TRACKER: adcs.injectSensorFault(SensorId::STAR_TRACKER, f.failed); break;
    case C::WHEEL_X:      adcs.injectWheelFault(0, f.failed);                       break;
    case C::WHEEL_Y:      adcs.injectWheelFault(1, f.failed);                       break;
    case C::WHEEL_Z:      adcs.injectWheelFault(2, f.failed);                       break;
    case C::MAGNETORQUER: adcs.injectMagnetorquerFault(f.failed);                   break;
    }
}

std::string fmt(double v) {
    std::ostringstream os;
    os.precision(4);
    os << v;
    return os.str();
}

}  // namespace

ScenarioResult runScenario(const Scenario& sc, const std::string& telemetryOverride,
                           const ModeChangeCallback& onModeChange)
{
    ADCSManager adcs{sc.loop};
    CommandHandler handler{adcs};
    TelemetryManager telemetry{telemetryOverride.empty() ? sc.telemetryPath : telemetryOverride};

    ScenarioResult res;
    res.firstEntry.fill(-1.0);
    res.firstEntry[static_cast<std::size_t>(adcs.mode())] = 0.0;

    // Events sorted by time; applied at the start of the first step at/after it.
    std::vector<Scenario::FaultInjection> faults = sc.faults;
    std::vector<Scenario::TimedCommand>   cmds   = sc.commands;
    std::stable_sort(faults.begin(), faults.end(), [](auto& a, auto& b) { return a.time < b.time; });
    std::stable_sort(cmds.begin(),   cmds.end(),   [](auto& a, auto& b) { return a.time < b.time; });
    std::size_t nextFault = 0, nextCmd = 0;

    const double dt = sc.loop.dt;
    const auto nSteps = static_cast<long long>(std::llround(sc.duration / dt));
    const auto telemEvery = std::max<long long>(1, std::llround(sc.telemetryInterval / dt));
    const double r0 = adcs.state().position.norm();
    double maxRadiusDrift = 0.0;
    bool finite = true;
    bool estimatorConvergedOnce = false;
    uint32_t seq = 0;

    auto captureTelemetry = [&](double t) {
        telemetry.capture(adcs.state(), adcs.mode(), t, adcs.ekfState(),
                          adcs.faultActive(), adcs.wheelSpeeds(),
                          adcs.faults().activeFaultMask());
        if (telemetry.needsFlush()) telemetry.flush();
    };
    captureTelemetry(0.0);

    auto noteMode = [&](double tNow, ADCSMode from) {
        if (adcs.mode() == from) return;
        auto& first = res.firstEntry[static_cast<std::size_t>(adcs.mode())];
        if (first < 0.0) first = tNow;
        if (onModeChange) onModeChange(tNow, from, adcs.mode(), adcs.state().angularVelocity.norm());
    };

    for (long long i = 0; i < nSteps; ++i) {
        const double t = static_cast<double>(i) * dt;
        const ADCSMode beforeCmds = adcs.mode();
        while (nextFault < faults.size() && faults[nextFault].time <= t + 1e-9)
            applyFault(adcs, faults[nextFault++]);
        while (nextCmd < cmds.size() && cmds[nextCmd].time <= t + 1e-9) {
            CommandPacket pkt;
            pkt.sequenceCount = seq++;
            pkt.command.id = cmds[nextCmd].id;
            pkt.command.params = cmds[nextCmd].params;
            pkt.command.timestamp = t;
            (void)handler.dispatch(pkt);
            ++nextCmd;
        }
        noteMode(t, beforeCmds);  // SET_ADCS_MODE switches modes between steps

        const ADCSMode before = adcs.mode();
        adcs.step();
        const FlightLoop& L = adcs.loop();
        const double tNow = L.time();
        noteMode(tNow, before);

        const auto& s = L.state();
        if (!std::isfinite(s.angularVelocity.norm()) || !std::isfinite(s.attitude.norm()) ||
            !std::isfinite(s.position.norm())) {
            finite = false;
            break;
        }
        maxRadiusDrift = std::max(maxRadiusDrift, std::abs(s.position.norm() - r0) / r0);
        if (L.ekf().isConverged()) estimatorConvergedOnce = true;
        if (estimatorConvergedOnce)
            res.maxEstimationErrorDeg = std::max(res.maxEstimationErrorDeg, L.estimationErrorDeg());
        if (adcs.mode() == ADCSMode::FINE_POINTING && L.timeInMode() >= sc.fineSettleTime)
            res.maxFinePointingErrorDeg = std::max(res.maxFinePointingErrorDeg, L.truePointingErrorDeg());

        if ((i + 1) % telemEvery == 0) captureTelemetry(tNow);
    }
    telemetry.flush();

    const FlightLoop& L = adcs.loop();
    res.finalMode             = adcs.mode();
    res.finalOmega            = L.state().angularVelocity.norm();
    res.finalPointingErrorDeg = L.truePointingErrorDeg();
    res.overruns              = adcs.overruns();
    res.telemetryPackets      = telemetry.packetCount();
    res.telemetryDropped      = telemetry.droppedCount();
    res.commandsRejected      = handler.rejectedCount();

    // ---- evaluate criteria ----
    const auto& cr = sc.criteria;
    auto check = [&](std::string name, bool ok, std::string detail) {
        res.criteria.push_back({std::move(name), ok, std::move(detail)});
        res.passed = res.passed && ok;
    };
    if (cr.stateMustBeFinite)
        check("state_must_be_finite", finite, finite ? "all states finite" : "non-finite state");
    if (!telemetry.isOpen())
        check("telemetry", false, "telemetry file could not be opened");
    if (cr.finalOmegaMax)
        check("final_omega_norm_max_rad_s", res.finalOmega <= *cr.finalOmegaMax,
              "|ω| = " + fmt(res.finalOmega) + " rad/s (max " + fmt(*cr.finalOmegaMax) + ")");
    if (cr.modeMustReach) {
        const double tFirst = res.firstEntry[static_cast<std::size_t>(*cr.modeMustReach)];
        const bool reached = tFirst >= 0.0;
        const bool inTime  = !cr.modeReachedBy || (reached && tFirst <= *cr.modeReachedBy);
        std::string d = std::string(adcsModeToString(*cr.modeMustReach)) +
                        (reached ? " first at t = " + fmt(tFirst) + " s" : " never reached");
        if (cr.modeReachedBy) d += " (deadline " + fmt(*cr.modeReachedBy) + " s)";
        check("mode_must_reach", reached && inTime, d);
    }
    if (cr.finalMode)
        check("final_mode", res.finalMode == *cr.finalMode,
              std::string(adcsModeToString(res.finalMode)) + " (expected " +
              adcsModeToString(*cr.finalMode) + ")");
    if (cr.finePointingErrorMax) {
        const bool wasFine = res.firstEntry[static_cast<std::size_t>(ADCSMode::FINE_POINTING)] >= 0.0;
        check("fine_pointing_error_max_deg",
              wasFine && res.maxFinePointingErrorDeg <= *cr.finePointingErrorMax,
              wasFine ? "max " + fmt(res.maxFinePointingErrorDeg) + "° (limit " +
                        fmt(*cr.finePointingErrorMax) + "°)"
                      : "FINE_POINTING never reached");
    }
    if (cr.orbitRadiusDriftMax)
        check("orbit_radius_drift_max_fraction", maxRadiusDrift <= *cr.orbitRadiusDriftMax,
              "max drift " + fmt(maxRadiusDrift) + " (limit " + fmt(*cr.orbitRadiusDriftMax) + ")");
    if (cr.overrunCountMax)
        check("overrun_count_max", res.overruns <= *cr.overrunCountMax,
              std::to_string(res.overruns) + " overruns (max " +
              std::to_string(*cr.overrunCountMax) + ")");
    return res;
}

}  // namespace cubesat
