#include <gtest/gtest.h>

#include <motion_planner/geometry/spline.hpp>
#include <motion_planner/motion_planner.hpp>

TEST(MotionPlannerTest, CanConstruct) {
  motion_planner::MotionPlanner motion_planner{};
  motion_planner.plan();
}
