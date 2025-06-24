cmake_minimum_required(VERSION 3.14...3.22)

project(MotionPlannerTests LANGUAGES CXX)

# ---- Options ----

option(ENABLE_TEST_COVERAGE "Enable test coverage" OFF)
option(TEST_INSTALLED_VERSION "Test the version found by find_package" OFF)

# --- Import tools ----

include(../cmake/tools.cmake)

# ---- Dependencies ----

include(../cmake/CPM.cmake)

CPMAddPackage("gh:google/googletest@1.17.0")
CPMAddPackage(
  NAME benchmark
  GITHUB_REPOSITORY google/benchmark
  GIT_TAG v1.8.4
  OPTIONS
    "BENCHMARK_ENABLE_TESTING Off"
)

if(TEST_INSTALLED_VERSION)
  find_package(MotionPlanner REQUIRED)
else()
  CPMAddPackage(NAME MotionPlanner SOURCE_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
endif()

# ---- Create binary ----

file(GLOB sources CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/unit/*.cpp)
add_executable(${PROJECT_NAME} ${sources})
target_link_libraries(${PROJECT_NAME} MotionPlanner::MotionPlanner gtest_main)
set_target_properties(${PROJECT_NAME} PROPERTIES CXX_STANDARD 20)

# enable compiler warnings
if(NOT TEST_INSTALLED_VERSION)
  target_compile_options(MotionPlanner PUBLIC -Wall -Wpedantic -Wextra -Werror -std=c++23 -O3)
endif()

# ---- Unit tests ----

enable_testing()
include(GoogleTest)
gtest_discover_tests(${PROJECT_NAME})

# ---- Benchmarks ----

file(GLOB BENCHMARK_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/benchmark/*.cpp)
message(STATUS "Benchmark sources: ${BENCHMARK_SOURCES}")
add_executable(Benchmarks ${BENCHMARK_SOURCES})
target_link_libraries(Benchmarks PRIVATE MotionPlanner::MotionPlanner benchmark::benchmark)
set_target_properties(Benchmarks PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED YES)

# ---- Code coverage ----

if(ENABLE_TEST_COVERAGE)
  target_compile_options(MotionPlanner PUBLIC -O0 -g -fprofile-arcs -ftest-coverage)
  target_link_options(MotionPlanner PUBLIC -fprofile-arcs -ftest-coverage)
endif()
