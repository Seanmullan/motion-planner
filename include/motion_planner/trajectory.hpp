#pragma once

#include <optional>
#include <stdexcept>
#include <vector>

#include "geometry/point.hpp"
#include "geometry/spline.hpp"
#include "motion_profile.hpp"

namespace motion_planner {

struct TrajectoryConfig {
  double dt;
  double duration;
};

struct TrajectoryNode {
  double t;
  geometry::Point position;
  double velocity;
  double acceleration;
  double jerk;
  double yaw;
};

struct Trajectory {
  std::vector<TrajectoryNode> trajectory;
  MotionProfileMode mode;
};

Trajectory ComputeTrajectory(const MotionProfile& motion_profile, const geometry::Spline& spline) {
  if (motion_profile.profile.empty()) {
    return Trajectory{};
  }
  if (motion_profile.profile.back().position > spline.MaxParameter()) {
    throw std::invalid_argument("Motion profile position " + std::to_string(motion_profile.profile.back().position)
                                + " exceeds spline max parameter " + std::to_string(spline.MaxParameter()));
  }

  std::vector<TrajectoryNode> trajectory_nodes;
  trajectory_nodes.reserve(motion_profile.profile.size());

  for (const auto& profile_node : motion_profile.profile) {
    const auto position = spline(profile_node.position);
    const auto yaw = spline.Prime(profile_node.position).normalize();
    trajectory_nodes.emplace_back(profile_node.t, position, profile_node.velocity, profile_node.acceleration,
                                  profile_node.jerk, yaw);
  }

  return {trajectory_nodes, motion_profile.mode};
}

std::vector<Trajectory> ComputeTrajectories(const std::vector<MotionProfile>& motion_profiles,
                                            const std::vector<geometry::Spline>& splines) {
  std::vector<Trajectory> trajectories;
  trajectories.reserve(motion_profiles.size() * splines.size());

  for (const auto& motion_profile : motion_profiles) {
    for (const auto& spline : splines) {
      if (motion_profile.profile.empty()) {
        continue;
      }
      if (motion_profile.profile.back().position > spline.MaxParameter()) {
        continue;
      }

      const auto trajectory = ComputeTrajectory(motion_profile, spline);
      trajectories.push_back(trajectory);
    }
  }

  return trajectories;
}

}  // namespace motion_planner
