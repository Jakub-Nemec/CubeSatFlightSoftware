cmake_minimum_required(VERSION 3.20)
project(CubeSatFlightSoftware VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Compiler warnings — treat as errors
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
FetchContent_MakeAvailable(googletest)

add_subdirectory(src)
add_subdirectory(tests)

# Export compile_commands.json for IDE integration (CLion, clangd, etc.)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Main executable
add_executable(cubesat_sim src/main.cpp)
target_link_libraries(cubesat_sim PRIVATE cubesat_core)
target_include_directories(cubesat_sim PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_compile_options(cubesat_sim PRIVATE ${CUBESAT_WARNINGS})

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
