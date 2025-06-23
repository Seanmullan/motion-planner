#include <iostream>
#include <motion_planner/motion_planner.h>

namespace motion_planner {

MotionPlanner::MotionPlanner() {}

void MotionPlanner::plan() const {
  std::cout << "planning" << std::endl;
}
}
