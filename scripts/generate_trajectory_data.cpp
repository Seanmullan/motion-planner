#include <chrono>
#include <fstream>
#include <iostream>
#include <motion_planner/geometry/point.hpp>
#include <motion_planner/geometry/spline_lattice.hpp>
#include <motion_planner/motion_profile.hpp>
#include <motion_planner/trajectory.hpp>
#include <string>

using namespace motion_planner::geometry;
using namespace motion_planner;

void WriteTrajectoryToCSV(const std::string& filename, const Trajectory& traj, int trajectory_id) {
  std::string mode_name;
  switch (traj.mode) {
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
  for (const auto& node : traj.trajectory) {
    out << mode_name << ',' << trajectory_id << ',' << node.t << ',' << node.position.x << ',' << node.position.y << ','
        << node.velocity << ',' << node.acceleration << ',' << node.jerk << ',' << node.yaw << '\n';
  }
}

int main() {
  // 2. Motion profile config
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 10.0;
  config.min_acceleration = -3.0;
  config.max_acceleration = 3.0;
  config.min_jerk = -1.0;
  config.max_jerk = 1.0;

  double v0 = 0.0;
  double a0 = 0.0;
  double dt = 0.1;
  double duration = 8.0;
  int num_profiles = 20;

  // 3. Output file setup
  const std::string filename = "trajectories.csv";
  std::ofstream out(filename);
  out << "mode,trajectory_id,time,x,y,velocity,acceleration,jerk,yaw\n";
  out.close();

  const auto start = std::chrono::high_resolution_clock::now();

  const auto profiles = CombineMotionProfiles(
      {ComputeMotionProfiles(config, MotionProfileMode::Accelerate, v0, a0, dt, duration, num_profiles),
       ComputeMotionProfiles(config, MotionProfileMode::Decelerate, v0, a0, dt, duration, num_profiles),
       ComputeMotionProfiles(config, MotionProfileMode::Constant, v0, a0, dt, duration, num_profiles)});

  std::vector<Points> layers = {
      {Point(0, 0)},
      {Point(0, 2)},
      {Point(-2, 10), Point(-1, 10), Point(0, 10), Point(1, 10), Point(2, 10)},
      {Point(-2, 20), Point(-1, 20), Point(0, 20), Point(1, 20), Point(2, 20)},
      {Point(-2, 30), Point(-1, 30), Point(0, 30), Point(1, 30), Point(2, 30)},
      // {Point(-2, 50), Point(-1, 50), Point(0, 50), Point(1, 50), Point(2, 50)},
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
