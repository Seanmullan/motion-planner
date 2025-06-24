#include <gtest/gtest.h>
#include <motion_planner/motion_planner.h>
#include <motion_planner/trajectory_generator/spline.h>

TEST(MotionPlannerTest, CanConstruct) {
  motion_planner::MotionPlanner motion_planner{};
  motion_planner.plan();
  f();
}
