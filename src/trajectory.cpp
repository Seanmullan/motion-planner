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

Trajectory::Trajectory(std::vector<TrajectoryNode> traj, MotionProfileMode m) : trajectory(std::move(traj)), mode(m) {
}

Trajectory ComputeTrajectory(const MotionProfile& motion_profile, const geometry::Spline& spline) {
  if (motion_profile.profile.empty()) {
    return Trajectory({}, motion_profile.mode);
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

  return Trajectory(std::move(trajectory_nodes), motion_profile.mode);
}

Trajectories ComputeTrajectories(const std::vector<MotionProfile>& motion_profiles,
                                 const std::vector<geometry::Spline>& splines) {
  const size_t num_motion_profiles = motion_profiles.size();
  const size_t num_splines = splines.size();
  const size_t total_count = num_motion_profiles * num_splines;
  if (total_count == 0) {
    return Trajectories();
  }

  Trajectories trajectories(total_count);
  const size_t num_threads = std::min(std::thread::hardware_concurrency(), static_cast<unsigned int>(num_splines));
  const size_t chunk_size = (num_splines + num_threads - 1) / num_threads;
  std::vector<std::future<void>> futures;

  for (size_t t = 0; t < num_threads; ++t) {
    const size_t start = t * chunk_size;
    const size_t end = std::min(start + chunk_size, num_splines);

    futures.emplace_back(
        std::async(std::launch::async, [start, end, &motion_profiles, &splines, &trajectories, num_motion_profiles]() {
          for (size_t j = start; j < end; ++j) {
            for (size_t i = 0; i < num_motion_profiles; ++i) {
              const size_t idx = i + j * num_motion_profiles;
              trajectories[idx] = ComputeTrajectory(motion_profiles[i], splines[j]);
            }
          }
        }));
  }
  for (auto& f : futures) {
    f.get();
  }
  return trajectories;
}

}  // namespace motion_planner
