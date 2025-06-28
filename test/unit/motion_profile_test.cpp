#include <gtest/gtest.h>

#include <motion_planner/motion_profile.hpp>

using namespace motion_planner;

TEST(MotionProfileTest, ComputeMotionProfileNodes_ValidJerkProfile) {
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 30.0;
  config.min_acceleration = -3.0;
  config.max_acceleration = 3.0;
  config.min_jerk = -1.0;
  config.max_jerk = 1.0;

  double v0 = 15.0;
  double a0 = 0.0;
  double dt = 0.1;

  std::vector<double> jerk_profile(30, 0.5);  // valid constant jerk
  auto nodes = ComputeMotionProfileNodes(config, v0, a0, dt, jerk_profile);

  ASSERT_FALSE(nodes.empty());
  ASSERT_EQ(nodes.size(), jerk_profile.size() + 1);
  EXPECT_NEAR(nodes[0].velocity, v0, 1e-6);
  EXPECT_NEAR(nodes[0].acceleration, a0, 1e-6);
}

TEST(MotionProfileTest, ComputeMotionProfileNodes_ExceedsAccelerationLimits) {
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 30.0;
  config.min_acceleration = -1.0;
  config.max_acceleration = 1.0;
  config.min_jerk = -10.0;
  config.max_jerk = 10.0;

  double v0 = 10.0;
  double a0 = 0.0;
  double dt = 0.1;

  std::vector<double> jerk_profile(20, 5.0);  // too high, will exceed acceleration limit
  auto nodes = ComputeMotionProfileNodes(config, v0, a0, dt, jerk_profile);

  EXPECT_TRUE(nodes.empty());  // should be rejected
}

TEST(MotionProfileTest, ComputeMotionProfiles_AllModesGenerate) {
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 30.0;
  config.min_acceleration = -3.0;
  config.max_acceleration = 3.0;
  config.min_jerk = -1.0;
  config.max_jerk = 1.0;

  double v0 = 15.0;
  double a0 = 0.0;
  double dt = 0.1;
  double duration = 3.0;
  int num_profiles = 5;

  auto accel_profiles
      = ComputeMotionProfiles(config, MotionProfileMode::Accelerate, v0, a0, dt, duration, num_profiles);
  auto decel_profiles
      = ComputeMotionProfiles(config, MotionProfileMode::Decelerate, v0, a0, dt, duration, num_profiles);
  auto const_profiles = ComputeMotionProfiles(config, MotionProfileMode::Constant, v0, a0, dt, duration, 1);

  ASSERT_EQ(accel_profiles.size(), num_profiles);
  ASSERT_EQ(decel_profiles.size(), num_profiles);
  ASSERT_EQ(const_profiles.size(), 1);

  for (const auto& profile : accel_profiles) {
    EXPECT_EQ(profile.mode, MotionProfileMode::Accelerate);
    EXPECT_FALSE(profile.profile.empty());
  }

  for (const auto& profile : decel_profiles) {
    EXPECT_EQ(profile.mode, MotionProfileMode::Decelerate);
    EXPECT_FALSE(profile.profile.empty());
  }

  EXPECT_EQ(const_profiles[0].mode, MotionProfileMode::Constant);
}

TEST(MotionProfileTest, CombineMotionProfiles_GroupsCombinedCorrectly) {
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 30.0;
  config.min_acceleration = -3.0;
  config.max_acceleration = 3.0;
  config.min_jerk = -1.0;
  config.max_jerk = 1.0;

  double v0 = 15.0;
  double a0 = 0.0;
  double dt = 0.1;
  double duration = 2.0;

  auto acc = ComputeMotionProfiles(config, MotionProfileMode::Accelerate, v0, a0, dt, duration, 3);
  auto dec = ComputeMotionProfiles(config, MotionProfileMode::Decelerate, v0, a0, dt, duration, 3);

  auto combined = CombineMotionProfiles({acc, dec});

  EXPECT_EQ(combined.size(), acc.size() + dec.size());
}
