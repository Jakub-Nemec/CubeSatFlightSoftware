set(CUBESAT_SOURCES
    # Dynamics
    Dynamics/InertiaTensor.cpp
    Dynamics/RigidBody3D.cpp

    # Environment
    Environment/OrbitModel.cpp
    Environment/EarthMagneticField.cpp
    Environment/GravityGradient.cpp
    Environment/AerodynamicDrag.cpp

    # Actuators
    Actuators/ReactionWheel.cpp
    Actuators/Magnetorquer.cpp

    # Sensors
    Sensors/Gyroscope.cpp
    Sensors/Magnetometer.cpp
    Sensors/SunSensor.cpp
    Sensors/StarTracker.cpp

    # Estimation
    Estimation/TRIAD.cpp
    Estimation/EKF.cpp
    Estimation/StateVector.cpp

    # Control
    Control/PIDController.cpp
    Control/QuaternionController.cpp
    Control/BDotController.cpp
    Control/ADCSMode.cpp
    Control/MomentumDesaturation.cpp

    # Core
    Core/Scheduler.cpp
    Core/FlightLoop.cpp

    # Flight Software
    FlightSoftware/ADCSManager.cpp
    FlightSoftware/FaultManager.cpp
    FlightSoftware/SafeMode.cpp
    FlightSoftware/Watchdog.cpp

    # Telemetry
    Telemetry/TelemetryManager.cpp
    Telemetry/CommandHandler.cpp

    # Logging
    Logging/Logger.cpp
)

add_library(cubesat_core STATIC ${CUBESAT_SOURCES})

target_include_directories(cubesat_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(cubesat_core
    PRIVATE
        ${CUBESAT_WARNINGS}
        $<$<BOOL:${ENABLE_SANITIZERS}>:${CUBESAT_SANITIZER_FLAGS}>
)

if(ENABLE_SANITIZERS)
    target_link_options(cubesat_core PUBLIC ${CUBESAT_SANITIZER_FLAGS})
endif()

# Scenario loading / running (JSON).  Kept out of cubesat_core so the flight
# software itself has no dependency on the parser.
add_library(cubesat_scenario STATIC Core/Scenario.cpp)
target_link_libraries(cubesat_scenario
    PUBLIC  cubesat_core
    PRIVATE nlohmann_json::nlohmann_json
)
target_compile_options(cubesat_scenario
    PRIVATE
        ${CUBESAT_WARNINGS}
        $<$<BOOL:${ENABLE_SANITIZERS}>:${CUBESAT_SANITIZER_FLAGS}>
)
