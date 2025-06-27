#pragma once

#include "point.hpp"

namespace motion_planner {
namespace geometry {

inline Points DistributePoints(const Point& p1, const Point& p2, int segments) {
  Points points;
  for (int i = 0; i <= segments; ++i) {
    double t = static_cast<double>(i) / segments;
    double x = p1.x + t * (p2.x - p1.x);
    double y = p1.y + t * (p2.y - p1.y);
    points.emplace_back(x, y);
  }
  return points;
}
}  // namespace geometry
}  // namespace motion_planner