#pragma once

#include <optional>
#include <stdexcept>
#include <vector>

namespace motion_planner {

struct MotionProfileConfig {
  double min_velocity;
  double max_velocity;
  double min_acceleration;
  double max_acceleration;
  double min_jerk;
  double max_jerk;
};

struct MotionProfileNode {
  double t;
  double position;
  double velocity;
  double acceleration;
  double jerk;
};
enum class MotionProfileMode { Accelerate, Decelerate, Constant };

struct MotionProfile {
  std::vector<MotionProfileNode> profile;
  MotionProfileMode mode;
};

/**
 * @brief Compute a single motion profile based on jerk inputs
 */
std::vector<MotionProfileNode> ComputeMotionProfileNodes(const MotionProfileConfig& config, double v0, double a0,
                                                         double dt, const std::vector<double>& jerk_profile);

/**
 * @brief Generate multiple profiles with different jerk magnitudes based on mode
 */
std::vector<MotionProfile> ComputeMotionProfiles(const MotionProfileConfig& config, MotionProfileMode mode, double v0,
                                                 double a0, double dt, double duration, int num_profiles);

/**
 * @brief Combine multiple groups of profiles into one flat list
 */
std::vector<MotionProfile> CombineMotionProfiles(const std::vector<std::vector<MotionProfile>>& profile_groups);

}  // namespace motion_planner
