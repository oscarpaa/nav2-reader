cmake_minimum_required(VERSION 3.20)

if (NOT TARGET core)
    project(map_desktop LANGUAGES CXX)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../core ${CMAKE_BINARY_DIR}/core)
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(GLFW3 REQUIRED glfw3)

add_executable(map_desktop
    src/main.cpp
)

target_include_directories(map_desktop PRIVATE ${GLFW3_INCLUDE_DIRS})
target_link_directories(map_desktop PRIVATE ${GLFW3_LIBRARY_DIRS})
target_link_libraries(map_desktop PRIVATE core ${GLFW3_LIBRARIES})

if (UNIX AND NOT APPLE)
    target_link_libraries(map_desktop PRIVATE dl pthread)
endif()
