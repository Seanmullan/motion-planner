#include <chrono>
#include <cmath>
#include <future>
#include <iostream>
#include <memory>
#include <motion_planner/geometry/spline_lattice.hpp>
#include <vector>

namespace motion_planner {
namespace geometry {

namespace {
std::vector<Points> generateControlPointCombinations(const std::vector<Points>& layers) {
  std::vector<Points> combinations;
  if (layers.empty()) {
    return combinations;
  }

  std::vector<size_t> indices(layers.size(), 0);
  const size_t num_layers = layers.size();

  while (true) {
    Points current;
    for (size_t i = 0; i < num_layers; ++i) {
      current.push_back(layers[i][indices[i]]);
    }
    combinations.push_back(std::move(current));

    size_t level = num_layers;
    while (level > 0) {
      --level;
      ++indices[level];
      if (indices[level] < layers[level].size()) {
        break;
      } else {
        indices[level] = 0;
      }
    }

    if (level == 0 && indices[0] == 0) {
      break;
    }
  }

  return combinations;
}

std::vector<SplinePtr> buildSplinesFromControlPoints(const std::vector<Points>& combinations) {
  const size_t num_threads
      = std::min(std::thread::hardware_concurrency(), static_cast<unsigned int>(combinations.size()));
  const size_t chunk_size = (combinations.size() + num_threads - 1) / num_threads;

  std::vector<SplinePtr> splines(combinations.size());
  std::vector<std::future<void>> futures;

  for (size_t t = 0; t < num_threads; ++t) {
    size_t start = t * chunk_size;
    size_t end = std::min(start + chunk_size, combinations.size());

    futures.emplace_back(std::async(std::launch::async, [start, end, &combinations, &splines]() {
      for (size_t i = start; i < end; ++i) {
        splines[i] = std::make_unique<Spline>(combinations[i]);
      }
    }));
  }

  for (auto& f : futures) {
    f.get();
  }
  return splines;
}
}  // namespace

std::vector<SplinePtr> ComputeSplineLattice(const std::vector<Points>& layers) {
  const auto control_point_sets = generateControlPointCombinations(layers);
  return buildSplinesFromControlPoints(control_point_sets);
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
