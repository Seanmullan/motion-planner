#include <motion_planner/motion_planner.h>
#include <motion_planner/version.h>

#include <cxxopts.hpp>
#include <iostream>
#include <string>

auto main(int argc, char** argv) -> int {
  cxxopts::Options options(*argv, "Standalone motion planner");

  std::string language;
  std::string name;

  // clang-format off
  options.add_options()
    ("h,help", "Show help")
    ("v,version", "Print the current version number")
  ;
  // clang-format on

  auto result = options.parse(argc, argv);

  if (result["help"].as<bool>()) {
    std::cout << options.help() << std::endl;
    return 0;
  }

  if (result["version"].as<bool>()) {
    std::cout << "MotionPlanner, version " << VERSION << std::endl;
    return 0;
  }

  motion_planner::MotionPlanner motion_planner{};
  motion_planner.plan();

  return 0;
}
