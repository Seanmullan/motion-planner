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

  TrajectoryNode() = default;
  TrajectoryNode(double t, const geometry::Point& position, double velocity, double acceleration, double jerk,
                 double yaw);
};

struct Trajectory {
  std::vector<TrajectoryNode> trajectory;
  MotionProfileMode mode;

  Trajectory() = default;
  Trajectory(std::vector<TrajectoryNode> traj, MotionProfileMode m);
};
using Trajectories = std::vector<Trajectory>;

Trajectory ComputeTrajectory(const MotionProfile& motion_profile, const geometry::Spline& spline);

Trajectories ComputeTrajectories(const std::vector<MotionProfile>& motion_profiles,
                                 const std::vector<geometry::Spline>& splines);

}  // namespace motion_planner
