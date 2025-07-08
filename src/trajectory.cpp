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

Trajectory ComputeTrajectory(const MotionProfile& motion_profile, const geometry::SplinePtr& spline) {
  // if (motion_profile.profile.empty()) {
  //   return Trajectory({}, motion_profile.mode);
  // }
  // if (motion_profile.profile.back().position > spline->ArcLength()) {
  //   throw std::invalid_argument("Motion profile position " + std::to_string(motion_profile.profile.back().position)
  //                               + " exceeds spline arc length " + std::to_string(spline->ArcLength()));
  // }

  // std::vector<TrajectoryNode> trajectory_nodes;
  // trajectory_nodes.reserve(motion_profile.profile.size());

  // for (const auto& profile_node : motion_profile.profile) {
  //   const auto s = spline->Interpolate(profile_node.position);
  //   const auto position = spline->operator()(s);
  //   const auto yaw = spline->Prime(s).normalize();
  //   trajectory_nodes.emplace_back(profile_node.t, position, profile_node.velocity, profile_node.acceleration,
  //                                 profile_node.jerk, yaw);
  // }

  // return Trajectory(trajectory_nodes, motion_profile.mode);

  if (motion_profile.profile.empty()) {
    return Trajectory({}, motion_profile.mode);
  }

  if (motion_profile.profile.back().position > spline->ArcLength()) {
    throw std::invalid_argument("Motion profile position " + std::to_string(motion_profile.profile.back().position)
                                + " exceeds spline arc length " + std::to_string(spline->ArcLength()));
  }

  const size_t n = motion_profile.profile.size();
  std::vector<TrajectoryNode> trajectory_nodes(n);

  const size_t num_threads = std::min(static_cast<size_t>(std::thread::hardware_concurrency()), n);
  const size_t chunk_size = (n + num_threads - 1) / num_threads;

  std::vector<std::thread> threads;
  for (size_t t = 0; t < num_threads; ++t) {
    size_t start = t * chunk_size;
    size_t end = std::min(start + chunk_size, n);

    threads.emplace_back([start, end, &motion_profile, &spline, &trajectory_nodes]() {
      for (size_t i = start; i < end; ++i) {
        const auto& profile_node = motion_profile.profile[i];
        double s = spline->Interpolate(profile_node.position);
        const auto position = spline->operator()(s);
        double yaw = spline->Prime(s).normalize();
        trajectory_nodes[i] = TrajectoryNode(profile_node.t, position, profile_node.velocity, profile_node.acceleration,
                                             profile_node.jerk, yaw);
      }
    });
  }

  for (auto& thread : threads) {
    thread.join();
  }

  return Trajectory(std::move(trajectory_nodes), motion_profile.mode);
}

std::vector<Trajectory> ComputeTrajectories(const std::vector<MotionProfile>& motion_profiles,
                                            const std::vector<geometry::SplinePtr>& splines) {
  const auto start_time = std::chrono::high_resolution_clock::now();

  size_t num_motion_profiles = motion_profiles.size();
  size_t num_splines = splines.size();
  size_t total_count = num_motion_profiles * num_splines;
  if (total_count == 0) {
    return {};
  }

  const size_t num_threads = std::min(std::thread::hardware_concurrency(), static_cast<unsigned int>(num_splines));
  const size_t chunk_size = (num_splines + num_threads - 1) / num_threads;

  std::vector<Trajectory> trajectories(total_count);
  // std::vector<std::future<void>> futures;

  // for (size_t t = 0; t < num_threads; ++t) {
  //   size_t start = t * chunk_size;
  //   size_t end = std::min(start + chunk_size, num_splines);

  //   futures.emplace_back(
  //       std::async(std::launch::async, [start, end, &motion_profiles, &splines, &trajectories, num_motion_profiles]()
  //       {
  //         for (size_t j = start; j < end; ++j) {
  //           for (size_t i = 0; i < num_motion_profiles; ++i) {
  //             size_t idx = i + j * num_motion_profiles;
  //             trajectories[idx] = ComputeTrajectory(motion_profiles[i], splines[j]);
  //           }
  //         }
  //       }));
  // }

  // for (auto& f : futures) {
  //   f.get();
  // }

  std::vector<std::thread> threads;

  for (size_t t = 0; t < num_threads; ++t) {
    size_t chunk_start = t * chunk_size;
    size_t chunk_end = std::min(chunk_start + chunk_size, num_splines);

    threads.emplace_back([=, &motion_profiles, &splines, &trajectories]() {
      for (size_t j = chunk_start; j < chunk_end; ++j) {
        for (size_t i = 0; i < num_motion_profiles; ++i) {
          size_t idx = i + j * num_motion_profiles;
          trajectories[idx] = ComputeTrajectory(motion_profiles[i], splines[j]);
        }
      }
    });
  }

  for (auto& thread : threads) {
    thread.join();
  }

  const auto end_time = std::chrono::high_resolution_clock::now();
  const auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

  std::cout << "Computed " << trajectories.size() << " trajectories in " << duration_ms.count() << " ms\n";

  return trajectories;
}

}  // namespace motion_planner
