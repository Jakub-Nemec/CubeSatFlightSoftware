include(GoogleTest)
enable_testing()

set(TEST_SOURCES
    Math/Vector3Tests.cpp
    Math/Matrix3Tests.cpp
    Math/QuaternionTests.cpp
    Math/RK4Tests.cpp
    Common/ConstantsTests.cpp
    Dynamics/RigidBody3DTests.cpp
    Environment/OrbitModelTests.cpp
    Environment/EarthMagneticFieldTests.cpp
    Actuators/ReactionWheelTests.cpp
    Actuators/MagnetorquerTests.cpp
    Sensors/GyroscopeTests.cpp
    Sensors/MagnetometerTests.cpp
    Sensors/SunSensorTests.cpp
    Estimation/TRIADTests.cpp
    Estimation/EKFTests.cpp
    Control/PIDControllerTests.cpp
    Control/QuaternionControllerTests.cpp
    Control/BDotControllerTests.cpp
    Core/SchedulerTests.cpp
    Core/FlightLoopTests.cpp
    FlightSoftware/FaultManagerTests.cpp
    FlightSoftware/SafeModeTests.cpp
    Telemetry/TelemetryPacketTests.cpp
    Telemetry/CommandHandlerTests.cpp
    Integration/DetumblingScenarioTests.cpp
    Integration/NominalMissionTests.cpp
    Integration/SafeModeScenarioTests.cpp
    Integration/WheelFailureScenarioTests.cpp
)

add_executable(cubesat_tests ${TEST_SOURCES})

target_link_libraries(cubesat_tests
    PRIVATE
        cubesat_core
        GTest::gtest
        GTest::gtest_main
)

target_compile_options(cubesat_tests
    PRIVATE
        ${CUBESAT_WARNINGS}
        $<$<BOOL:${ENABLE_SANITIZERS}>:${CUBESAT_SANITIZER_FLAGS}>
)

if(ENABLE_SANITIZERS)
    target_link_options(cubesat_tests PUBLIC ${CUBESAT_SANITIZER_FLAGS})
endif()

gtest_discover_tests(cubesat_tests)
