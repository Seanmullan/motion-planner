#pragma once

#include <algorithm>
#include <cmath>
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
  double position;
  double velocity;
  double acceleration;
  double jerk;
};

enum class MotionProfileMode { Accelerate, Decelerate, Constant };

using MotionProfile = std::vector<MotionProfileNode>;

// Compute motion profile from given jerk sequence
std::optional<MotionProfile> ComputeMotionProfile(const MotionProfileConfig& config, double v0, double a0, double dt,
                                                  const std::vector<double>& jerk_profile) {
  size_t steps = jerk_profile.size();
  MotionProfile profile(steps + 1);

  // Initialize first node
  profile[0] = {0.0, v0, a0, jerk_profile[0]};

  for (size_t i = 0; i < steps; ++i) {
    double j = jerk_profile[i];
    double a_next = profile[i].acceleration + j * dt;

    if (a_next < config.min_acceleration || a_next > config.max_acceleration) {
      return std::nullopt;
    }

    double v_next = profile[i].velocity + profile[i].acceleration * dt + 0.5 * j * dt * dt;
    if (v_next < config.min_velocity || v_next > config.max_velocity) {
      return std::nullopt;
    }

    double x_next = profile[i].position + profile[i].velocity * dt + 0.5 * profile[i].acceleration * dt * dt
                    + (1.0 / 6.0) * j * dt * dt * dt;

    profile[i + 1] = {x_next, v_next, a_next, j};
  }

  // Hold last jerk value constant
  profile.back().jerk = profile[steps - 1].jerk;

  return profile;
}

// Generate multiple motion profiles based on mode and jerk magnitudes
std::vector<MotionProfile> ComputeMotionProfilesForMode(const MotionProfileConfig& config, double v0, double a0,
                                                        double dt, double duration, int num_profiles,
                                                        MotionProfileMode mode) {
  size_t steps = static_cast<size_t>(duration / dt);
  size_t phase = steps / 3;

  std::vector<MotionProfile> results;

  for (int i = 0; i < num_profiles; ++i) {
    double factor = (num_profiles > 1) ? static_cast<double>(i) / (num_profiles - 1) : 0.0;
    double j_mag = config.min_jerk + factor * (config.max_jerk - config.min_jerk);

    std::vector<double> jerk(steps);

    switch (mode) {
      case MotionProfileMode::Accelerate:
        std::fill(jerk.begin(), jerk.begin() + phase, std::abs(j_mag));
        std::fill(jerk.begin() + phase, jerk.begin() + 2 * phase, 0.0);
        std::fill(jerk.begin() + 2 * phase, jerk.end(), -std::abs(j_mag));
        break;

      case MotionProfileMode::Decelerate:
        std::fill(jerk.begin(), jerk.begin() + phase, -std::abs(j_mag));
        std::fill(jerk.begin() + phase, jerk.begin() + 2 * phase, 0.0);
        std::fill(jerk.begin() + 2 * phase, jerk.end(), std::abs(j_mag));
        break;

      case MotionProfileMode::Constant:
        std::fill(jerk.begin(), jerk.end(), 0.0);
        break;

      default:
        throw std::invalid_argument("Invalid mode");
    }

    auto profile = ComputeMotionProfile(config, v0, a0, dt, jerk);
    if (profile) {
      results.push_back(std::move(*profile));
    }
  }

  return results;
}

std::vector<MotionProfile> CombineMotionProfiles(const std::vector<std::vector<MotionProfile>>& profile_groups) {
  std::vector<MotionProfile> combined;
  for (const auto& group : profile_groups) {
    combined.insert(combined.end(), group.begin(), group.end());
  }
  return combined;
}

}  // namespace motion_planner
