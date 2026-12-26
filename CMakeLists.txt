cmake_minimum_required(VERSION 3.20)
project(nav2reader LANGUAGES CXX VERSION 0.1.0)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_subdirectory(core)

option(BUILD_DESKTOP_APP "Build desktop map application" ON)
option(BUILD_TESTS "Build tests" ON)

if (BUILD_DESKTOP_APP)
    add_subdirectory(apps/desktop)
endif()

if (BUILD_TESTS)
    enable_testing()
    add_executable(nav2_tests
        tests/nav2_tests.cpp
    )
    target_link_libraries(nav2_tests PRIVATE core)
    add_test(NAME nav2_tests COMMAND nav2_tests)
endif()
