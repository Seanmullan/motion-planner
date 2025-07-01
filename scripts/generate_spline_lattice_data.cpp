#include <fstream>
#include <iostream>
#include <motion_planner/geometry/spline_lattice.hpp>
#include <vector>

using namespace motion_planner::geometry;

void GenerateSplineLatticeData() {
  std::vector<Points> layers = {
      {Point(0, 0)},
      {Point(0, 2)},
      {Point(-2, 10), Point(-1, 10), Point(0, 10), Point(1, 10), Point(2, 10)},
      {Point(-2, 20), Point(-1, 20), Point(0, 20), Point(1, 20), Point(2, 20)},
      {Point(-2, 30), Point(-1, 30), Point(0, 30), Point(1, 30), Point(2, 30)},
  };
  const auto splines = ComputeSplineLattice(layers);

  std::ofstream file("spline_lattice_data.csv");
  for (const auto& spline : splines) {
    for (double s = 0; s <= spline->MaxParameter(); s += 0.1) {
      auto p = spline->operator()(s);
      file << p.x << "," << p.y << "\n";
    }
    file << "\n";
  }
}

int main() {
  GenerateSplineLatticeData();
  return 0;
}