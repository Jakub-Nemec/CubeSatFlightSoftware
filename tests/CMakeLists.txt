include(GoogleTest)
enable_testing()

set(TEST_SOURCES
    Math/Vector3Tests.cpp
    Math/Matrix3Tests.cpp
    Math/QuaternionTests.cpp
    Math/RK4Tests.cpp
    Common/ConstantsTests.cpp
    Common/RandomTests.cpp
    Dynamics/RigidBody3DTests.cpp
    Environment/OrbitModelTests.cpp
    Environment/EarthMagneticFieldTests.cpp
    Actuators/ReactionWheelTests.cpp
    Actuators/MagnetorquerTests.cpp
    Sensors/GyroscopeTests.cpp
    Sensors/MagnetometerTests.cpp
    Sensors/SunSensorTests.cpp
    Sensors/StarTrackerTests.cpp
    Estimation/TRIADTests.cpp
    Estimation/EKFTests.cpp
    Control/PIDControllerTests.cpp
    Control/QuaternionControllerTests.cpp
    Control/BDotControllerTests.cpp
    Control/ADCSModeTests.cpp
    Core/SchedulerTests.cpp
    Core/FlightLoopTests.cpp
    Core/ScenarioTests.cpp
    FlightSoftware/FaultManagerTests.cpp
    FlightSoftware/SafeModeTests.cpp
    FlightSoftware/WatchdogTests.cpp
    Telemetry/TelemetryPacketTests.cpp
    Telemetry/CommandHandlerTests.cpp
    Integration/DetumblingScenarioTests.cpp
    Integration/NominalMissionTests.cpp
    Integration/SafeModeScenarioTests.cpp
    Integration/WheelFailureScenarioTests.cpp
    Integration/FullMissionTests.cpp
)

add_executable(cubesat_tests ${TEST_SOURCES})

target_link_libraries(cubesat_tests
    PRIVATE
        cubesat_scenario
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

target_compile_definitions(cubesat_tests PRIVATE CUBESAT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

gtest_discover_tests(cubesat_tests DISCOVERY_TIMEOUT 60)

# End-to-end: run every scenario through the simulator executable.  The exit
# status reflects the scenario's success criteria (0 = all passed).
foreach(scenario detumbling nominal_mission safe_mode wheel_failure)
    add_test(NAME scenario.${scenario}
             COMMAND $<TARGET_FILE:cubesat_sim>
                     ${CMAKE_SOURCE_DIR}/scenarios/${scenario}.json
                     --quiet
                     --telemetry ${CMAKE_BINARY_DIR}/telemetry/${scenario}.csv)
    set_tests_properties(scenario.${scenario} PROPERTIES LABELS "scenario")
endforeach()
add_test(NAME scenario.default_config
         COMMAND $<TARGET_FILE:cubesat_sim> ${CMAKE_SOURCE_DIR}/config/simulation.json
                 --quiet --telemetry ${CMAKE_BINARY_DIR}/telemetry/default.csv)
set_tests_properties(scenario.default_config PROPERTIES LABELS "scenario")
