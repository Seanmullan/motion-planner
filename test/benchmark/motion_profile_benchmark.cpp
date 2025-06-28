#include <benchmark/benchmark.h>

#include <motion_planner/motion_profile.hpp>

using namespace motion_planner;

MotionProfileConfig GetDefaultConfig() {
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 30.0;
  config.min_acceleration = -3.0;
  config.max_acceleration = 3.0;
  config.min_jerk = -1.0;
  config.max_jerk = 1.0;
  return config;
}

// Benchmark ComputeMotionProfileNodes with N steps
static void BM_ComputeMotionProfileNodes(benchmark::State& state) {
  size_t steps = state.range(0);
  MotionProfileConfig config = GetDefaultConfig();

  double v0 = 15.0;
  double a0 = 0.0;
  double dt = 0.1;

  std::vector<double> jerk_profile(steps, 0.5);

  for (auto _ : state) {
    auto profile = ComputeMotionProfileNodes(config, v0, a0, dt, jerk_profile);
    benchmark::DoNotOptimize(profile);
  }

  state.SetItemsProcessed(state.iterations() * steps);
}

BENCHMARK(BM_ComputeMotionProfileNodes)->Range(100, 5000)->Unit(benchmark::kMicrosecond);

// Benchmark ComputeMotionProfiles for full modes (Accelerate/Decelerate)
static void BM_ComputeMotionProfiles(benchmark::State& state) {
  int num_profiles = state.range(0);
  MotionProfileConfig config = GetDefaultConfig();

  double v0 = 15.0;
  double a0 = 0.0;
  double dt = 0.1;
  double duration = 3.0;

  for (auto _ : state) {
    auto profiles = ComputeMotionProfiles(config, MotionProfileMode::Accelerate, v0, a0, dt, duration, num_profiles);
    benchmark::DoNotOptimize(profiles);
  }

  state.SetItemsProcessed(state.iterations() * num_profiles);
}

BENCHMARK(BM_ComputeMotionProfiles)->RangeMultiplier(2)->Range(1, 64)->Unit(benchmark::kMillisecond);
