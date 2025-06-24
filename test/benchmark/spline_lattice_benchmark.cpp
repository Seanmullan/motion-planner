#include <benchmark/benchmark.h>
#include <motion_planner/geometry/point.h>
#include <motion_planner/geometry/spline_lattice.h>

using namespace motion_planner;
using namespace motion_planner::geometry;

static std::vector<Points> GenerateLayers(size_t layers, size_t points_per_layer) {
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

static void BM_ComputeSplineLattice(benchmark::State& state) {
  const auto control_layers = GenerateLayers(state.range(0), state.range(1));
  for (auto _ : state) {
    auto splines = ComputeSplineLattice(control_layers);
    benchmark::DoNotOptimize(splines);
  }
}

// Arguments: layers, points_per_layer
BENCHMARK(BM_ComputeSplineLattice)
    ->Unit(benchmark::TimeUnit::kMillisecond)
    ->Args({4, 1})
    ->Args({4, 2})
    ->Args({4, 4})
    ->Args({4, 8});