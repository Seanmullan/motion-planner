#include <benchmark/benchmark.h>

#include <iostream>
#include <motion_planner/geometry/point.hpp>
#include <motion_planner/geometry/spline_lattice.hpp>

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
  // Total number of splines will be points_per_layer ^ layers
  const auto layers = state.range(0);
  const auto points_per_layer = state.range(1);
  const auto control_layers = GenerateLayers(layers, points_per_layer);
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