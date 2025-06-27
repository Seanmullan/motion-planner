#include <gtest/gtest.h>
#include <motion_planner/geometry/spline.h>
#include <motion_planner/motion_planner.h>

TEST(MotionPlannerTest, CanConstruct) {
  motion_planner::MotionPlanner motion_planner{};
  motion_planner.plan();
}
