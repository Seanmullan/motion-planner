#pragma once

#include <vector>

#include "point.hpp"
#include "spline.hpp"

namespace motion_planner {
namespace geometry {

/**
 * @brief Computes the full set of splines formed by the cartesian product of control point layers.
 */
std::vector<Spline> ComputeSplineLattice(const std::vector<Points>& layers);

}  // namespace geometry
}  // namespace motion_planner
