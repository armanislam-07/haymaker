cmake_minimum_required(VERSION 3.22)
project(haymaker_robot VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ROBOT_SANITIZERS "Enable Clang address and undefined behavior sanitizers" OFF)
set(ROBOT_GOOGLETEST_ARCHIVE
    "https://codeload.github.com/google/googletest/tar.gz/refs/tags/v1.17.0"
    CACHE STRING "GoogleTest archive URL or verified local archive")

function(robot_enable_checks target)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    if(ROBOT_SANITIZERS)
        if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
            message(FATAL_ERROR "ROBOT_SANITIZERS requires Clang")
        endif()
        target_compile_options(${target} PRIVATE
            -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer)
        target_link_options(${target} PUBLIC -fsanitize=address,undefined)
    endif()
endfunction()

add_library(robot_core STATIC src/core/mission_manager.cpp src/core/grid_planner.cpp
    src/core/trajectory.cpp src/core/motion_controller.cpp src/sensors/lidar_navigation.cpp)
target_include_directories(robot_core PUBLIC include)
target_compile_features(robot_core PUBLIC cxx_std_17)
robot_enable_checks(robot_core)

add_library(robot_sim STATIC src/sim/vehicle.cpp)
target_include_directories(robot_sim PUBLIC include)
target_compile_features(robot_sim PUBLIC cxx_std_17)
robot_enable_checks(robot_sim)

find_package(Threads REQUIRED)
add_library(robot_services STATIC src/services/scan_handoff.cpp src/services/diagnostics.cpp)
target_include_directories(robot_services PUBLIC include)
target_compile_features(robot_services PUBLIC cxx_std_17)
target_link_libraries(robot_services PUBLIC Threads::Threads)
robot_enable_checks(robot_services)

add_library(robot_scenario STATIC src/sim/inspection_scenario.cpp)
target_link_libraries(robot_scenario PUBLIC robot_core robot_services robot_sim)
robot_enable_checks(robot_scenario)

add_executable(robot_inspection_sim apps/inspection_sim.cpp)
target_link_libraries(robot_inspection_sim PRIVATE robot_scenario)
robot_enable_checks(robot_inspection_sim)

option(ROBOT_PX4_SITL "Build the MAVLink loopback adapter and SITL fixture" OFF)
option(ROBOT_PX4_LIVE_TEST "Register live firmware SITL tests" OFF)
set(ROBOT_PX4_BINARY "" CACHE FILEPATH "Optional pinned Linux PX4 SITL executable")
if(ROBOT_PX4_LIVE_TEST AND NOT ROBOT_PX4_SITL)
    message(FATAL_ERROR "ROBOT_PX4_LIVE_TEST requires ROBOT_PX4_SITL")
endif()
if(ROBOT_PX4_SITL)
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    set(ROBOT_MAVLINK_ARCHIVE
        "https://codeload.github.com/mavlink/c_library_v2/tar.gz/c8ced729211dfb304db1bcdedc3a4dee2a482f3e"
        CACHE STRING "Pinned MAVLink archive URL or local archive")
    FetchContent_Declare(mavlink_headers URL "${ROBOT_MAVLINK_ARCHIVE}"
        URL_HASH SHA256=a56e77f03aebf5139871b46311e4a8bc7febc02bcbb912a2fc0aba3a87bafeac)
    FetchContent_MakeAvailable(mavlink_headers)
    add_library(robot_px4_sitl STATIC src/adapters/px4_sitl.cpp)
    target_include_directories(robot_px4_sitl PUBLIC include)
    target_include_directories(robot_px4_sitl SYSTEM PRIVATE "${mavlink_headers_SOURCE_DIR}")
    robot_enable_checks(robot_px4_sitl)

    add_executable(robot_px4_fixture apps/px4_sitl_fixture.cpp)
    target_link_libraries(robot_px4_fixture PRIVATE robot_px4_sitl Threads::Threads)
    robot_enable_checks(robot_px4_fixture)
endif()

include(CTest)
if(BUILD_TESTING)
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    FetchContent_Declare(googletest
        URL "${ROBOT_GOOGLETEST_ARCHIVE}"
        URL_HASH SHA256=65fab701d9829d38cb77c14acdc431d2108bfdbf8979e40eb8ae567edf10b27c)
    set(INSTALL_GTEST OFF)
    FetchContent_MakeAvailable(googletest)

    add_executable(robot_smoke_tests tests/smoke_test.cpp)
    target_link_libraries(robot_smoke_tests PRIVATE GTest::gtest_main)
    robot_enable_checks(robot_smoke_tests)

    add_executable(robot_mission_tests
        tests/mission_manager_test.cpp
        tests/mission_integration_test.cpp
        tests/mock_flight_control_test.cpp)
    target_link_libraries(robot_mission_tests PRIVATE robot_core GTest::gtest_main)
    robot_enable_checks(robot_mission_tests)
    add_executable(robot_dynamics_tests tests/dynamics_test.cpp)
    target_link_libraries(robot_dynamics_tests PRIVATE robot_sim GTest::gtest_main)
    robot_enable_checks(robot_dynamics_tests)

    add_executable(robot_planning_tests tests/grid_planner_test.cpp)
    target_link_libraries(robot_planning_tests PRIVATE robot_core GTest::gtest_main)
    robot_enable_checks(robot_planning_tests)

    add_executable(robot_control_tests tests/control_test.cpp)
    target_link_libraries(robot_control_tests PRIVATE robot_core robot_sim GTest::gtest_main)
    robot_enable_checks(robot_control_tests)

    add_executable(robot_lidar_tests tests/lidar_navigation_test.cpp)
    target_link_libraries(robot_lidar_tests PRIVATE robot_core robot_sim GTest::gtest_main)
    robot_enable_checks(robot_lidar_tests)

    add_executable(robot_handoff_tests tests/handoff_test.cpp)
    target_link_libraries(robot_handoff_tests PRIVATE robot_services GTest::gtest_main)
    robot_enable_checks(robot_handoff_tests)

    add_executable(robot_scenario_tests tests/inspection_scenario_test.cpp)
    target_link_libraries(robot_scenario_tests PRIVATE robot_scenario GTest::gtest_main)
    robot_enable_checks(robot_scenario_tests)

    include(GoogleTest)
    if(ROBOT_PX4_SITL)
        add_executable(robot_px4_transport_tests tests/px4_transport_test.cpp)
        target_link_libraries(robot_px4_transport_tests PRIVATE robot_px4_sitl GTest::gtest_main)
        target_include_directories(robot_px4_transport_tests SYSTEM PRIVATE "${mavlink_headers_SOURCE_DIR}")
        robot_enable_checks(robot_px4_transport_tests)
        gtest_discover_tests(robot_px4_transport_tests PROPERTIES LABELS "px4_transport" TIMEOUT 10)
    endif()
    if(ROBOT_PX4_LIVE_TEST)
        if(ROBOT_PX4_BINARY)
            find_package(Python3 REQUIRED COMPONENTS Interpreter)
            foreach(case probe land loss override)
                add_test(NAME Px4Sitl.${case} COMMAND Python3::Interpreter
                    "${CMAKE_CURRENT_SOURCE_DIR}/tests/run_px4_sitl.py"
                    "${ROBOT_PX4_BINARY}" $<TARGET_FILE:robot_px4_fixture> ${case})
                set_tests_properties(Px4Sitl.${case} PROPERTIES LABELS "sitl" TIMEOUT 60 RUN_SERIAL TRUE)
            endforeach()
        else()
            add_test(NAME Px4Sitl.Telemetry COMMAND robot_px4_fixture probe)
            set_tests_properties(Px4Sitl.Telemetry PROPERTIES LABELS "sitl" TIMEOUT 45 RUN_SERIAL TRUE)
        endif()
    endif()
    gtest_discover_tests(robot_smoke_tests PROPERTIES LABELS "smoke" TIMEOUT 10)
    gtest_discover_tests(robot_mission_tests PROPERTIES LABELS "mission" TIMEOUT 10)
    gtest_discover_tests(robot_dynamics_tests PROPERTIES LABELS "dynamics" TIMEOUT 10)
    gtest_discover_tests(robot_planning_tests PROPERTIES LABELS "planning" TIMEOUT 10)
    gtest_discover_tests(robot_control_tests PROPERTIES LABELS "control" TIMEOUT 10)
    gtest_discover_tests(robot_lidar_tests PROPERTIES LABELS "lidar" TIMEOUT 10)
    gtest_discover_tests(robot_handoff_tests PROPERTIES LABELS "handoff" TIMEOUT 10)
    gtest_discover_tests(robot_scenario_tests PROPERTIES LABELS "scenario" TIMEOUT 10)
endif()
