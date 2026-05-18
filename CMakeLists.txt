cmake_minimum_required(VERSION 3.25)
project(flight-stack LANGUAGES CXX)

# --------------------------------------------------------------------------- #
# Options
# --------------------------------------------------------------------------- #
option(FLIGHT_ENABLE_COVERAGE "Enable gcov line coverage instrumentation" OFF)
option(FLIGHT_ENABLE_ASAN     "Enable AddressSanitizer + UBSan (host only)" OFF)
option(FLIGHT_BUILD_TESTS     "Build the GoogleTest suite" ON)
option(FLIGHT_BUILD_SIM       "Build the SITL simulator" ON)
set(FLIGHT_TARGET "host" CACHE STRING "Build target: host or rp2040")

# --------------------------------------------------------------------------- #
# CMake modules
# --------------------------------------------------------------------------- #
include(cmake/warnings.cmake)
include(cmake/sanitizers.cmake)
include(cmake/coverage.cmake)
include(cmake/codegen.cmake)

# --------------------------------------------------------------------------- #
# GoogleTest
# --------------------------------------------------------------------------- #
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
    GIT_SHALLOW    TRUE
)
# Prevent GoogleTest from overriding our compiler/linker settings on Windows
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# --------------------------------------------------------------------------- #
# flight_core — target-agnostic flight logic (grows with each build step)
# --------------------------------------------------------------------------- #
add_library(flight_core STATIC
    src/flight/flight_main.cpp
)
target_include_directories(flight_core PUBLIC include)
target_compile_features(flight_core PUBLIC cxx_std_20)
target_compile_options(flight_core PRIVATE ${FLIGHT_WARNINGS})

# --------------------------------------------------------------------------- #
# flight_fc — host executable
# --------------------------------------------------------------------------- #
add_executable(flight_fc
    platforms/host/main.cpp
)
target_link_libraries(flight_fc PRIVATE flight_core)
target_compile_options(flight_fc PRIVATE ${FLIGHT_WARNINGS})

# --------------------------------------------------------------------------- #
# Test suite
# --------------------------------------------------------------------------- #
if(FLIGHT_BUILD_TESTS)
    enable_testing()
    add_executable(flight_tests
        tests/unit/test_stub.cpp
    )
    target_link_libraries(flight_tests PRIVATE flight_core GTest::gtest_main)
    target_compile_options(flight_tests PRIVATE ${FLIGHT_WARNINGS})
    include(GoogleTest)
    gtest_discover_tests(flight_tests)
endif()
