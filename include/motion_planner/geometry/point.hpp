#pragma once

#include <cstddef>
#include <iosfwd>
#include <vector>

namespace motion_planner {
namespace geometry {

struct Point {
  double x;
  double y;

  Point();
  Point(double x_, double y_);

  Point operator*(double scalar) const;
  Point operator+(const Point& other) const;
  Point operator-(const Point& other) const;

  double& operator[](std::size_t i);
  const double& operator[](std::size_t i) const;

  double normalize() const;

  std::size_t size() const;

  using value_type = double;
};

std::ostream& operator<<(std::ostream& os, const Point& p);

using Points = std::vector<Point>;

}  // namespace geometry
}  // namespace motion_planner
