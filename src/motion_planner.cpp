#include <motion_planner/motion_planner.h>

#include <iostream>

namespace motion_planner {

MotionPlanner::MotionPlanner() {}

void MotionPlanner::plan() const { std::cout << "planning" << std::endl; }

}  // namespace motion_planner
