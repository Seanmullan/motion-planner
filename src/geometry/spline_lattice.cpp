#include <cmath>
#include <motion_planner/geometry/spline_lattice.hpp>

namespace motion_planner {
namespace geometry {

namespace {
void splineCartesianProduct(const std::vector<Points>& layers, size_t index, Points& control_points,
                            std::vector<Spline>& out_splines) {
  if (index == layers.size()) {
    out_splines.emplace_back(control_points);
    return;
  }

  for (const auto& point : layers[index]) {
    control_points.push_back(point);
    splineCartesianProduct(layers, index + 1, control_points, out_splines);
    control_points.pop_back();
  }
}
}  // namespace

std::vector<Spline> ComputeSplineLattice(const std::vector<Points>& layers) {
  std::vector<Spline> splines;
  if (layers.empty()) {
    return splines;
  }

  Points control_points;
  splineCartesianProduct(layers, 0, control_points, splines);
  return splines;
}

std::vector<double> ComputeLatticePositions(const LatticeConfig& config, double max_distance, int segments) {
  if (segments < config.min_segments) {
    segments = config.min_segments;
  }

  double step = max_distance / segments;
  if (step < config.min_spacing) {
    segments = static_cast<int>(std::floor(max_distance / config.min_spacing));
    segments = std::max(segments, config.min_segments);
    step = max_distance / segments;
  }

  std::vector<double> positions;
  for (int i = 0; i <= segments; ++i) {
    positions.push_back(i * step);
  }

  return positions;
}

}  // namespace geometry
}  // namespace motion_planner
