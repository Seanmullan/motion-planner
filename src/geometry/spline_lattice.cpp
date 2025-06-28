#include <cmath>
#include <future>
#include <motion_planner/geometry/spline_lattice.hpp>
#include <vector>

namespace motion_planner {
namespace geometry {

namespace {
// void splineCartesianProduct(const std::vector<Points>& layers, size_t index, Points& control_points,
//                             std::vector<Spline>& out_splines) {
//   if (index == layers.size()) {
//     out_splines.emplace_back(control_points);
//     return;
//   }

//   for (const auto& point : layers[index]) {
//     control_points.push_back(point);
//     splineCartesianProduct(layers, index + 1, control_points, out_splines);
//     control_points.pop_back();
//   }
// }

std::vector<Points> GenerateControlPointCombinations(const std::vector<Points>& layers) {
  std::vector<Points> combinations;
  if (layers.empty()) return combinations;

  std::vector<size_t> indices(layers.size(), 0);  // start at [0, 0, ..., 0]
  const size_t num_layers = layers.size();

  while (true) {
    // Build one combination from current indices
    Points current;
    for (size_t i = 0; i < num_layers; ++i) {
      current.push_back(layers[i][indices[i]]);
    }
    combinations.push_back(std::move(current));

    // Increment indices like a mixed-base counter
    size_t level = num_layers;
    while (level > 0) {
      --level;
      ++indices[level];  // "carry" step
      if (indices[level] < layers[level].size()) {
        break;  // Done incrementing
      } else {
        indices[level] = 0;  // Reset this digit and carry to the left
      }
    }

    // If we've wrapped around the first digit, we're done
    if (level == 0 && indices[0] == 0) {
      break;
    }
  }

  return combinations;
}

std::vector<Spline> BuildSplinesFromControlPoints(const std::vector<Points>& combinations) {
  std::vector<std::future<Spline>> futures;
  for (const auto& cp : combinations) {
    futures.emplace_back(std::async(std::launch::async, [cp]() {
      Spline spline(cp);
      return spline;
    }));
  }

  std::vector<Spline> splines;
  splines.reserve(combinations.size());
  for (auto& f : futures) {
    splines.push_back(f.get());
  }

  return splines;
}
}  // namespace

std::vector<Spline> ComputeSplineLattice(const std::vector<Points>& layers) {
  // std::vector<Spline> splines;
  // if (layers.empty()) {
  //   return splines;
  // }

  // Points control_points;
  // splineCartesianProduct(layers, 0, control_points, splines);
  // return splines;

  const auto control_point_sets = GenerateControlPointCombinations(layers);
  return BuildSplinesFromControlPoints(control_point_sets);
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
