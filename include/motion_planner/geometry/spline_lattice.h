#pragma once

#include <vector>

#include "point.h"
#include "spline.h"

namespace motion_planner {
namespace geometry {

void SplineCartesianProduct(const std::vector<Points>& layers, size_t index, Points& control_points,
                            std::vector<Spline>& out_splines) {
  if (index == layers.size()) {
    out_splines.emplace_back(control_points);
    return;
  }

  for (const auto& point : layers[index]) {
    control_points.push_back(point);
    SplineCartesianProduct(layers, index + 1, control_points, out_splines);
    control_points.pop_back();
  }
}

std::vector<Spline> ComputeSplineLattice(const std::vector<Points>& layers) {
  std::vector<Spline> splines;
  if (layers.empty()) {
    return splines;
  }

  Points control_points;
  SplineCartesianProduct(layers, 0, control_points, splines);
  return splines;
}

}  // namespace geometry
}  // namespace motion_planner