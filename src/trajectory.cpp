#include <future>
#include <iostream>
#include <motion_planner/trajectory.hpp>
#include <optional>
#include <stdexcept>

namespace motion_planner {

TrajectoryNode::TrajectoryNode(double t, const geometry::Point& position, double velocity, double acceleration,
                               double jerk, double yaw)
    : t(t), position(position), velocity(velocity), acceleration(acceleration), jerk(jerk), yaw(yaw) {
}

Trajectory ComputeTrajectory(const MotionProfile& motion_profile, const geometry::Spline& spline) {
  if (motion_profile.profile.empty()) {
    return Trajectory{};
  }
  if (motion_profile.profile.back().position > spline.ArcLength()) {
    throw std::invalid_argument("Motion profile position " + std::to_string(motion_profile.profile.back().position)
                                + " exceeds spline arc length " + std::to_string(spline.ArcLength()));
  }

  std::vector<TrajectoryNode> trajectory_nodes;
  trajectory_nodes.reserve(motion_profile.profile.size());

  for (const auto& profile_node : motion_profile.profile) {
    const auto s = spline.Interpolate(profile_node.position);
    const auto position = spline(s);
    const auto yaw = spline.Prime(s).normalize();
    trajectory_nodes.emplace_back(profile_node.t, position, profile_node.velocity, profile_node.acceleration,
                                  profile_node.jerk, yaw);
  }

  return {trajectory_nodes, motion_profile.mode};
}

std::vector<Trajectory> ComputeTrajectories(const std::vector<MotionProfile>& motion_profiles,
                                            const std::vector<geometry::Spline>& splines) {
  std::vector<std::future<std::vector<Trajectory>>> futures;

  for (const auto& motion_profile : motion_profiles) {
    futures.emplace_back(std::async(std::launch::async, [&motion_profile, &splines]() {
      std::vector<Trajectory> results;
      if (motion_profile.profile.empty()) return results;

      for (const auto& spline : splines) {
        if (motion_profile.profile.back().position > spline.ArcLength()) continue;

        results.push_back(ComputeTrajectory(motion_profile, spline));
      }
      return results;
    }));
  }

  std::vector<Trajectory> trajectories;
  for (auto& f : futures) {
    auto local_results = f.get();
    trajectories.insert(trajectories.end(), std::make_move_iterator(local_results.begin()),
                        std::make_move_iterator(local_results.end()));
  }

  return trajectories;
}

}  // namespace motion_planner
