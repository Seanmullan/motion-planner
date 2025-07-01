#include <gtest/gtest.h>

#include <cmath>
#include <motion_planner/geometry/spline_lattice.hpp>

using namespace motion_planner;
using namespace motion_planner::geometry;

namespace {
std::vector<Points> generateLayers(size_t layers, size_t points_per_layer) {
  std::vector<Points> result;
  for (size_t i = 0; i < layers; ++i) {
    Points layer;
    for (size_t j = 0; j < points_per_layer; ++j) {
      layer.emplace_back(static_cast<double>(j), static_cast<double>(i));
    }
    result.push_back(layer);
  }
  return result;
}
}  // namespace

// TEST(SplineLatticeTest, SingleSpline) {
//   std::vector<Points> layers = {
//       {Point(0, 0)},
//       {Point(0, 1)},
//       {Point(0, 2)},
//       {Point(0, 3)},
//   };
//   std::vector<Spline> splines = ComputeSplineLattice(layers);
//   EXPECT_EQ(splines.size(), 1);

//   const auto& spline = splines.front();
//   const auto point = spline(0);
//   ASSERT_DOUBLE_EQ(point.x, 0.0);
//   ASSERT_DOUBLE_EQ(point.y, 0.0);
// }

// TEST(SplineLatticeTest, GeneratesExpectedNumberOfSplines) {
//   std::vector<Points> layers = {
//       {Point(0, 0)},
//       {Point(-1, 1), Point(0, 1), Point(1, 1)},
//       {Point(-1, 2), Point(0, 2), Point(1, 2)},
//       {Point(-1, 3), Point(0, 3), Point(1, 3)},
//   };
//   std::vector<Spline> splines = ComputeSplineLattice(layers);
//   EXPECT_EQ(splines.size(), 27);
// }

// TEST(SplineLatticeTest, SplineEvaluationProducesPoints) {
//   std::vector<std::vector<Point>> layers = {
//       {Point(0, 0)},
//       {Point(-1, 1), Point(0, 1)},
//       {Point(0, 2)},
//       {Point(-1, 3), Point(0, 3), Point(1, 3)},
//   };

//   std::vector<Spline> splines = ComputeSplineLattice(layers);
//   ASSERT_EQ(splines.size(), 6);

//   for (const auto& spline : splines) {
//     Point p = spline(0.5);
//     EXPECT_TRUE(std::isfinite(p.x));
//     EXPECT_TRUE(std::isfinite(p.y));
//   }
// }

TEST(SplineLatticeTest, SplineTest) {
  const auto control_layers = generateLayers(4, 8);
  const auto splines = ComputeSplineLattice(control_layers);
  std::cout << "num splines: " << splines.size() << std::endl;
}
