cmake_minimum_required(VERSION 3.20)
project(quat3d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(quat3d INTERFACE)
target_include_directories(quat3d INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(quat3d_tests tests/quat_tests.cpp)
target_link_libraries(quat3d_tests PRIVATE quat3d)

enable_testing()
add_test(NAME quat3d_tests COMMAND quat3d_tests)
