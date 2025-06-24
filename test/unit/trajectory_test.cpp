#include <gtest/gtest.h>
#include <motion_planner/geometry/spline_lattice.h>
#include <motion_planner/motion_profile.h>

#include <chrono>
#include <fstream>
#include <iomanip>

using namespace motion_planner;
using namespace motion_planner::geometry;

// TEST(MotionProfileTest, AccelerateProfileWithinLimits) {
//   MotionProfileConfig config;
//   config.min_velocity = 0.0;
//   config.max_velocity = 30.0;
//   config.min_acceleration = -3.0;
//   config.max_acceleration = 3.0;
//   config.min_jerk = -1.0;
//   config.max_jerk = 1.0;

//   double v0 = 10.0;
//   double a0 = 0.0;
//   double dt = 0.1;
//   size_t steps = 30;  // 3 seconds total

//   // jerk profile: ramp up jerk, hold zero, ramp down jerk
//   std::vector<double> jerk_profile(steps);
//   size_t phase = steps / 3;
//   for (size_t i = 0; i < phase; ++i) jerk_profile[i] = 1.0;           // positive jerk
//   for (size_t i = phase; i < 2 * phase; ++i) jerk_profile[i] = 0.0;   // zero jerk
//   for (size_t i = 2 * phase; i < steps; ++i) jerk_profile[i] = -1.0;  // negative jerk

//   auto result = ComputeMotionProfile(config, v0, a0, dt, jerk_profile);
//   ASSERT_TRUE(result.has_value());

//   const MotionProfile& profile = result.value();

//   // Check all nodes comply with limits
//   for (const auto& node : profile) {
//     EXPECT_GE(node.velocity, config.min_velocity);
//     EXPECT_LE(node.velocity, config.max_velocity);
//     EXPECT_GE(node.acceleration, config.min_acceleration);
//     EXPECT_LE(node.acceleration, config.max_acceleration);
//     EXPECT_GE(node.jerk, config.min_jerk);
//     EXPECT_LE(node.jerk, config.max_jerk);
//   }

//   // Optional: Check initial conditions preserved
//   EXPECT_DOUBLE_EQ(profile.front().velocity, v0);
//   EXPECT_DOUBLE_EQ(profile.front().acceleration, a0);
// }

#include <chrono>
#include <iostream>

TEST(TrajTest, TrajTest) {
  using Clock = std::chrono::steady_clock;

  std::vector<std::vector<Point>> layers = {
      {Point(-1, -1)},
      {Point(1, 1)},
      {Point(-2, 20), Point(-1, 20), Point(0, 20), Point(1, 20), Point(2, 20)},
      {Point(-2, 40), Point(-1, 40), Point(0, 40), Point(1, 40), Point(2, 40)},
      {Point(-2, 500), Point(-1, 500), Point(0, 500), Point(1, 500), Point(2, 500)},
  };

  auto t0 = Clock::now();
  const auto splines = ComputeSplineLattice(layers);
  auto t1 = Clock::now();

  MotionProfileConfig config = {0.0, 30.0, -3.0, 3.0, -1.0, 1.0};

  auto t2 = Clock::now();
  const auto accel = ComputeMotionProfilesForMode(config, 0.0, 0.0, 0.1, 8.0, 10, MotionProfileMode::Accelerate);
  const auto decel = ComputeMotionProfilesForMode(config, 0.0, 0.0, 0.1, 8.0, 10, MotionProfileMode::Decelerate);
  const auto constant = ComputeMotionProfilesForMode(config, 0.0, 0.0, 0.1, 8.0, 0, MotionProfileMode::Constant);
  const auto profiles = CombineMotionProfiles({accel, decel, constant});
  auto t3 = Clock::now();

  std::vector<Points> trajectories;
  auto t4 = Clock::now();

  for (const auto& spline : splines) {
    for (const auto& profile : profiles) {
      Points t;
      for (const auto node : profile) {
        const auto p = spline(node.position);
        t.push_back(p);
      }
      trajectories.push_back(t);
    }
  }
  auto t5 = Clock::now();

  std::cout << "num splines: " << splines.size() << std::endl;
  std::cout << "num profiles: " << profiles.size() << std::endl;
  std::cout << "num trajectories: " << trajectories.size() << std::endl;

  std::cout << "Time for spline lattice: " << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count()
            << " ms\n";
  std::cout << "Time for profile generation: " << std::chrono::duration_cast<std::chrono::milliseconds>(t3 - t2).count()
            << " ms\n";
  std::cout << "Time for trajectory generation: "
            << std::chrono::duration_cast<std::chrono::milliseconds>(t5 - t4).count() << " ms\n";
}
