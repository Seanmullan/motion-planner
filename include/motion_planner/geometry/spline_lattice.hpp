#pragma once

#include <vector>

#include "point.hpp"
#include "spline.hpp"

namespace motion_planner {
namespace geometry {

struct LatticeConfig {
  int min_segments = 3;
  double min_spacing = 5.0;  // [m]
};

/**
 * @brief Computes the full set of splines formed by the cartesian product of control point layers.
 */
std::vector<SplinePtr> ComputeSplineLattice(const std::vector<Points>& layers);

std::vector<double> ComputeLatticePositions(const LatticeConfig& config, double max_distance, int segments);

}  // namespace geometry
}  // namespace motion_planner
