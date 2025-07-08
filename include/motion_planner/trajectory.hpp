#pragma once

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

  TrajectoryNode(double t, const geometry::Point& position, double velocity, double acceleration, double jerk,
                 double yaw);
};

struct Trajectory {
  const std::vector<TrajectoryNode>& trajectory;
  MotionProfileMode mode;

  Trajectory(const std::vector<TrajectoryNode>& traj, MotionProfileMode m) : trajectory(traj), mode(m) {
  }
};

using TrajectoryPtr = std::unique_ptr<Trajectory>;

TrajectoryPtr ComputeTrajectory(const MotionProfile& motion_profile, const geometry::SplinePtr& spline);

std::vector<TrajectoryPtr> ComputeTrajectories(const std::vector<MotionProfile>& motion_profiles,
                                               const std::vector<geometry::SplinePtr>& splines);

}  // namespace motion_planner
