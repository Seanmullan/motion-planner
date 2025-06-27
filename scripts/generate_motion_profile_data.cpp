#include <fstream>
#include <iostream>
#include <motion_planner/motion_profile.hpp>
#include <string>
#include <vector>

using namespace motion_planner;

void WriteProfilesToCSV(const std::string& filename, const MotionProfile& profile, double dt, const std::string& mode,
                        int profile_id) {
  std::ofstream file(filename, std::ios::app);

  for (size_t i = 0; i < profile.profile.size(); ++i) {
    const auto& p = profile.profile[i];
    double time = i * dt;
    file << mode << "," << profile_id << "," << time << "," << p.position << "," << p.velocity << "," << p.acceleration
         << "," << p.jerk << "\n";
  }
}

int main() {
  MotionProfileConfig config;
  config.min_velocity = 0.0;
  config.max_velocity = 13.4;
  config.min_acceleration = -3.0;
  config.max_acceleration = 3.0;
  config.min_jerk = -0.5;
  config.max_jerk = 0.5;

  double v0 = 5.0;
  double a0 = 0.0;
  double dt = 0.1;
  double duration = 8.0;
  int num_profiles = 10;

  const std::string filename = "motion_profile_data.csv";
  std::ofstream out(filename);
  out << "mode,profile_id,time,position,velocity,acceleration,jerk\n";
  out.close();

  struct {
    MotionProfileMode mode;
    std::string name;
  } modes[] = {//{MotionProfileMode::Accelerate, "accelerate"},
               {MotionProfileMode::Decelerate, "decelerate"}};
  //         {MotionProfileMode::Constant, "constant"}};

  for (const auto& m : modes) {
    auto profiles = ComputeMotionProfiles(config, m.mode, v0, a0, dt, duration, num_profiles);
    for (size_t i = 0; i < profiles.size(); ++i) {
      WriteProfilesToCSV(filename, profiles[i], dt, m.name, static_cast<int>(i));
    }
  }

  std::cout << "Saved profiles to " << filename << "\n";
  return 0;
}
