cmake_minimum_required(VERSION 3.20)
project(CubeSatFlightSoftware VERSION 1.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Extracted archive timestamps = extraction time (CMake ≥ 3.24; older versions
# such as Ubuntu 22.04's 3.22 simply keep the old behaviour).
if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()

# Export compile_commands.json for IDE integration (CLion, clangd, clang-tidy).
# Must be set before any target is created to apply to all of them.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Compiler warnings (treated as errors unless CUBESAT_WERROR=OFF)
option(CUBESAT_WERROR "Treat compiler warnings as errors" ON)
set(CUBESAT_WARNINGS
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wnon-virtual-dtor
    -Wcast-align
    -Woverloaded-virtual
    -Wno-unused-parameter
)
if(CUBESAT_WERROR)
    list(APPEND CUBESAT_WARNINGS -Werror)
endif()

# Sanitizers for test builds
option(ENABLE_SANITIZERS "Enable ASan + UBSan" OFF)
if(ENABLE_SANITIZERS)
    set(CUBESAT_SANITIZER_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer)
endif()

# Fetch Google Test
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)

# JSON parser for scenario / configuration files
FetchContent_Declare(
    nlohmann_json
    URL      https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d
)
set(JSON_BuildTests OFF CACHE INTERNAL "")
FetchContent_MakeAvailable(googletest nlohmann_json)

add_subdirectory(src)
add_subdirectory(tests)

# Main executable
add_executable(cubesat_sim src/main.cpp)
target_link_libraries(cubesat_sim PRIVATE cubesat_scenario)
target_include_directories(cubesat_sim PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_compile_options(cubesat_sim PRIVATE
    ${CUBESAT_WARNINGS}
    $<$<BOOL:${ENABLE_SANITIZERS}>:${CUBESAT_SANITIZER_FLAGS}>
)
if(ENABLE_SANITIZERS)
    target_link_options(cubesat_sim PRIVATE ${CUBESAT_SANITIZER_FLAGS})
endif()

# ── Code coverage ────────────────────────────────────────────────────────────
# Usage:
#   cmake -B cmake-build-coverage -DCMAKE_BUILD_TYPE=Debug -DENABLE_COVERAGE=ON
#   cmake --build cmake-build-coverage --parallel
#   ctest --test-dir cmake-build-coverage/tests
#   cmake --build cmake-build-coverage --target coverage
#   open cmake-build-coverage/coverage_html/index.html
option(ENABLE_COVERAGE "Build with gcov coverage instrumentation" OFF)
if(ENABLE_COVERAGE)
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        message(WARNING "Coverage requires GCC or Clang")
    else()
        add_compile_options(--coverage -O0 -g)
        add_link_options(--coverage)

        find_program(LCOV_PATH    lcov)
        find_program(GENHTML_PATH genhtml)

        if(LCOV_PATH AND GENHTML_PATH)
            add_custom_target(coverage
                COMMAND ${LCOV_PATH}
                        --capture
                        --directory .
                        --output-file coverage.info
                        --rc branch_coverage=1
                COMMAND ${LCOV_PATH}
                        --remove coverage.info
                        '/usr/*' '*/googletest/*' '*/tests/*'
                        --output-file coverage_filtered.info
                        --rc branch_coverage=1
                COMMAND ${GENHTML_PATH}
                        coverage_filtered.info
                        --output-directory coverage_html
                        --branch-coverage
                        --title "CubeSat Flight Software"
                COMMAND ${CMAKE_COMMAND} -E echo
                        "Coverage report: ${CMAKE_BINARY_DIR}/coverage_html/index.html"
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Generating HTML coverage report"
            )
        else()
            message(STATUS "lcov/genhtml not found — coverage target unavailable")
        endif()
    endif()
endif()
