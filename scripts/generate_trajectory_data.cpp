#include <chrono>
#include <fstream>
#include <iostream>
#include <motion_planner/geometry/algorithm.hpp>
#include <motion_planner/geometry/point.hpp>
#include <motion_planner/geometry/spline_lattice.hpp>
#include <motion_planner/motion_profile.hpp>
#include <motion_planner/trajectory.hpp>
#include <string>

using namespace motion_planner::geometry;
using namespace motion_planner;

void WriteTrajectoryToCSV(const std::string& filename, const TrajectoryPtr& traj, int trajectory_id) {
  std::cout << "Writing trajectory " << trajectory_id << " with mode " << static_cast<int>(traj->mode) << " to "
            << filename << std::endl;
  std::string mode_name;
  switch (traj->mode) {
    case MotionProfileMode::Accelerate:
      mode_name = "accelerate";
      break;
    case MotionProfileMode::Decelerate:
      mode_name = "decelerate";
      break;
    default:
      mode_name = "constant";
  };
  std::ofstream out(filename, std::ios::app);
  for (const auto& node : traj->trajectory) {
    out << mode_name << ',' << trajectory_id << ',' << node.t << ',' << node.position.x << ',' << node.position.y << ','
        << node.velocity << ',' << node.acceleration << ',' << node.jerk << ',' << node.yaw << '\n';
  }
}

const MotionProfile* FindProfileWithMaxFinalPosition(const std::vector<MotionProfile>& profiles) {
  if (profiles.empty()) return nullptr;

  const MotionProfile* max_profile = nullptr;
  double max_position = -std::numeric_limits<double>::infinity();

  for (const auto& p : profiles) {
    if (p.profile.empty()) continue;  // skip if profile is empty

    double pos = p.profile.back().position;
    if (pos > max_position) {
      max_position = pos;
      max_profile = &p;
    }
  }

  return max_profile;
}

int main() {
  // 2. Motion profile config
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 13.4;
  config.min_acceleration = -4.0;
  config.max_acceleration = 4.0;
  config.min_jerk = -0.5;
  config.max_jerk = 0.5;

  double v0 = 8.0;
  double a0 = 0.0;
  double dt = 0.1;
  double duration = 8.0;
  int num_profiles = 10;

  // 3. Output file setup
  const std::string filename = "trajectories.csv";
  std::ofstream out(filename);
  out << "mode,trajectory_id,time,x,y,velocity,acceleration,jerk,yaw\n";
  out.close();

  const auto start = std::chrono::high_resolution_clock::now();

  const auto profiles = CombineMotionProfiles(
      {ComputeMotionProfiles(config, MotionProfileMode::Accelerate, v0, a0, dt, duration, num_profiles),
       ComputeMotionProfiles(config, MotionProfileMode::Decelerate, v0, a0, dt, duration, num_profiles),
       ComputeMotionProfiles(config, MotionProfileMode::Constant, v0, a0, dt, duration, 1)});

  // const auto profiles
  //     = ComputeMotionProfiles(config, MotionProfileMode::Decelerate, v0, a0, dt, duration, num_profiles);

  const auto max_distance = FindProfileWithMaxFinalPosition(profiles)->profile.back().position;
  const auto lattice_positions = ComputeLatticePositions(LatticeConfig(), max_distance + 1.0, 3);

  std::vector<Points> layers = {
      {Point(0, 0)},
      {Point(0, 2)},
      DistributePoints(Point(-2, lattice_positions[1]), Point(2, lattice_positions[1]), 4),
      DistributePoints(Point(-2, lattice_positions[2]), Point(2, lattice_positions[2]), 4),
      DistributePoints(Point(-2, lattice_positions[3]), Point(2, lattice_positions[3]), 4),
  };

  const auto splines = ComputeSplineLattice(layers);
  const auto trajectories = ComputeTrajectories(profiles, splines);

  const auto end = std::chrono::high_resolution_clock::now();
  const auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  std::cout << "Num profiles: " << profiles.size() << std::endl;
  std::cout << "Num splines: " << splines.size() << std::endl;
  std::cout << "Num trajectories: " << trajectories.size() << std::endl;
  std::cout << "Elapsed time: " << duration_ms.count() << " ms\n";

  for (size_t i = 0; i < trajectories.size(); ++i) {
    const auto& trajectory = trajectories[i];
    WriteTrajectoryToCSV(filename, trajectory, i);
  }

  std::cout << "Trajectory generation complete. Data saved to: " << filename << std::endl;
  return 0;
}
