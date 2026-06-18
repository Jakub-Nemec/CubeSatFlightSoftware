set(CUBESAT_SOURCES
    # Math (implementations are in headers — cpp files are stubs)
    Math/Vector3.cpp
    Math/Matrix3.cpp
    Math/Quaternion.cpp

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
    Core/TimeManager.cpp
    Core/SimConfig.cpp

    # Flight Software
    FlightSoftware/ADCSManager.cpp
    FlightSoftware/FaultManager.cpp
    FlightSoftware/SafeMode.cpp
    FlightSoftware/Watchdog.cpp

    # Telemetry
    Telemetry/TelemetryPacket.cpp
    Telemetry/TelemetryManager.cpp
    Telemetry/CommandHandler.cpp
    Telemetry/CommandPacket.cpp

    # Logging
    Logging/Logger.cpp
    Logging/CsvLogger.cpp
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
