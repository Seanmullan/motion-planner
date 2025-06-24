// #include "trajectory_generator/spline_lattice.h"

// #include <gtest/gtest.h>

// #include <fstream>
// #include <iomanip>

// #include "trajectory_generator/motion_profile.h"

// using geometry::Point;
// using geometry::Spline;
// using motion_planner::ComputeSplineLattice;
// using motion_planner::MotionProfile;
// using motion_planner::MotionProfileConfig;
// using motion_planner::MotionProfileMode;
// using motion_planner::MotionProfileNode;

// TEST(SplineTest, SingleSplineTest) {
//   std::vector<std::vector<Point>> layers = {
//       {Point(0, 0)},
//       {Point(0, 1)},
//       {Point(0, 2)},
//       {Point(0, 3)},
//   };

//   // Compute splines
//   std::vector<Spline> splines = ComputeSplineLattice(layers);
//   EXPECT_EQ(splines.size(), 1);

//   const auto spline = splines.front();
//   std::cout << spline(0) << std::endl;
//   std::cout << spline(1) << std::endl;
//   std::cout << spline(2) << std::endl;
//   std::cout << spline(2.5) << std::endl;
// }

// TEST(SplineLatticeTest, GeneratesExpectedNumberOfSplines) {
//   // Define layers of control points
//   std::vector<std::vector<Point>> layers = {
//       {Point(0, 0)},
//       {Point(-1, 1), Point(0, 1), Point(1, 1)},
//       {Point(-1, 2), Point(0, 2), Point(1, 2)},
//       {Point(-1, 3), Point(0, 3), Point(1, 3)},
//   };

//   // Compute splines
//   std::vector<Spline> splines = ComputeSplineLattice(layers);
//   EXPECT_EQ(splines.size(), 27);
// }

// // TEST(SplineLatticeTest, SplineEvaluationProducesPoints) {
// //   std::vector<std::vector<Point>> layers = {
// //       {Point(0, 0)},
// //       {Point(-1, 1), Point(0, 1)},
// //       {Point(0, 2)},
// //       {Point(-1, 3), Point(0, 3), Point(1, 3)},
// //   };

// //   std::vector<Spline> splines = ComputeSplineLattice(layers);
// //   ASSERT_EQ(splines.size(), 2);  // 1 * 2 * 1 = 2 splines

// //   for (const auto& spline : splines) {
// //     Point p = spline(0.5);  // Evaluate midpoint
// //     EXPECT_TRUE(std::isfinite(p.x));
// //     EXPECT_TRUE(std::isfinite(p.y));
// //   }
// // }

// TEST(VizTest, Viz) {
//   std::vector<std::vector<Point>> layers = {
//       {Point(-1, -1)},
//       {Point(1, 1)},
//       {Point(-2, 10), Point(-1, 10), Point(0, 10), Point(1, 10), Point(2, 10)},
//       {Point(-2, 20), Point(-1, 20), Point(0, 20), Point(1, 20), Point(2, 20)},
//       {Point(-2, 30), Point(-1, 30), Point(0, 30), Point(1, 30), Point(2, 30)},
//   };
//   const auto splines = ComputeSplineLattice(layers);

//   std::ofstream file("splines.csv");
//   for (const auto& spline : splines) {
//     for (double s = 0; s <= spline.max_parameter(); s += 0.1) {
//       auto p = spline(s);
//       file << p.x << "," << p.y << "\n";
//     }
//     file << "\n";
//   }
// }
