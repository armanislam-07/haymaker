cmake_minimum_required(VERSION 3.22)
project(haymaker_robot VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ROBOT_SANITIZERS "Enable Clang address and undefined behavior sanitizers" OFF)
set(ROBOT_GOOGLETEST_ARCHIVE
    "https://codeload.github.com/google/googletest/tar.gz/refs/tags/v1.17.0"
    CACHE STRING "GoogleTest archive URL or verified local archive")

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
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(robot_smoke_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    if(ROBOT_SANITIZERS)
        if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
            message(FATAL_ERROR "ROBOT_SANITIZERS requires Clang")
        endif()
        target_compile_options(robot_smoke_tests PRIVATE
            -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer)
        target_link_options(robot_smoke_tests PRIVATE -fsanitize=address,undefined)
    endif()
    include(GoogleTest)
    gtest_discover_tests(robot_smoke_tests PROPERTIES LABELS "smoke" TIMEOUT 10)
endif()
