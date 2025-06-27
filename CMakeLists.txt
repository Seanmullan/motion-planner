cmake_minimum_required(VERSION 3.14...3.22)

project(MotionPlanner VERSION 1.0 LANGUAGES CXX)

# --- In-source build guard ---
if(PROJECT_SOURCE_DIR STREQUAL PROJECT_BINARY_DIR)
  message(FATAL_ERROR "In-source builds not allowed. Use a separate build directory.")
endif()

# --- Dependencies ---
include(cmake/CPM.cmake)
CPMAddPackage("gh:TheLartians/PackageProject.cmake@1.8.0")
CPMAddPackage("gh:google/googletest@1.17.0")
CPMAddPackage(
  NAME benchmark
  GITHUB_REPOSITORY google/benchmark
  GIT_TAG v1.8.4
  OPTIONS "BENCHMARK_ENABLE_TESTING Off"
)

# --- Boost (optional if you're using it elsewhere) ---
find_package(Boost 1.83 REQUIRED)

# --- Source Files ---
file(GLOB_RECURSE HEADERS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp")
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

# --- Compiler settings ---
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(MOTION_PLANNER_COMPILE_OPTIONS
  -Wall
  -Wextra
  -Wpedantic
  -Werror
  -O3
)
# --- Core Library Target ---
add_library(MotionPlanner ${SOURCES})
target_include_directories(MotionPlanner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}-${PROJECT_VERSION}>
  ${Boost_INCLUDE_DIRS}
)
target_compile_options(MotionPlanner PRIVATE ${MOTION_PLANNER_COMPILE_OPTIONS})

# --- Unit Tests ---
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/unit/*.cpp)
add_executable(MotionPlannerTests ${TEST_SOURCES})
target_link_libraries(MotionPlannerTests PRIVATE MotionPlanner gtest_main)
target_compile_options(MotionPlannerTests PRIVATE ${MOTION_PLANNER_COMPILE_OPTIONS})

# --- Register tests ---
enable_testing()
include(GoogleTest)
gtest_discover_tests(MotionPlannerTests)

# --- Benchmarks ---
file(GLOB BENCHMARK_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/benchmark/*.cpp)
add_executable(MotionPlannerBenchmarks ${BENCHMARK_SOURCES})
target_link_libraries(MotionPlannerBenchmarks PRIVATE MotionPlanner benchmark::benchmark)
target_compile_options(MotionPlannerBenchmarks PRIVATE ${MOTION_PLANNER_COMPILE_OPTIONS})

# --- Scripts ---
add_executable(GenerateSplineLatticeData scripts/generate_spline_lattice_data.cpp)
target_link_libraries(GenerateSplineLatticeData PRIVATE MotionPlanner)
target_compile_options(GenerateSplineLatticeData PRIVATE ${MOTION_PLANNER_COMPILE_OPTIONS})

add_executable(GenerateMotionProfileData scripts/generate_motion_profile_data.cpp)
target_link_libraries(GenerateMotionProfileData PRIVATE MotionPlanner)
target_compile_options(GenerateMotionProfileData PRIVATE ${MOTION_PLANNER_COMPILE_OPTIONS})

add_executable(GenerateTrajectoryData scripts/generate_trajectory_data.cpp)
target_link_libraries(GenerateTrajectoryData PRIVATE MotionPlanner)
target_compile_options(GenerateTrajectoryData PRIVATE ${MOTION_PLANNER_COMPILE_OPTIONS})

# --- Package Info (optional install logic) ---
string(TOLOWER ${PROJECT_NAME}/version.h VERSION_HEADER_LOCATION)
packageProject(
  NAME ${PROJECT_NAME}
  VERSION ${PROJECT_VERSION}
  NAMESPACE ${PROJECT_NAME}
  BINARY_DIR ${PROJECT_BINARY_DIR}
  INCLUDE_DIR ${PROJECT_SOURCE_DIR}/include
  INCLUDE_DESTINATION include/${PROJECT_NAME}-${PROJECT_VERSION}
  VERSION_HEADER "${VERSION_HEADER_LOCATION}"
  COMPATIBILITY SameMajorVersion
)
