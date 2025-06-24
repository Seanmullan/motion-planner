#pragma once

#include <cstddef>
#include <ostream>
#include <stdexcept>
#include <vector>

namespace motion_planner {
namespace geometry {

struct Point {
  double x;
  double y;

  Point() : x(0.0), y(0.0) {}
  Point(double x_, double y_) : x(x_), y(y_) {}

  Point operator*(double scalar) const { return {x * scalar, y * scalar}; }

  Point operator+(const Point& other) const { return {x + other.x, y + other.y}; }

  Point operator-(const Point& other) const { return {x - other.x, y - other.y}; }

  double& operator[](std::size_t i) {
    if (i == 0) return x;
    if (i == 1) return y;
    throw std::out_of_range("Point index out of range");
  }

  const double& operator[](std::size_t i) const {
    if (i == 0) return x;
    if (i == 1) return y;
    throw std::out_of_range("Point index out of range");
  }

  std::size_t size() const { return 2; }

  using value_type = double;
};

inline std::ostream& operator<<(std::ostream& os, const Point& p) {
  return os << "Point(" << p.x << ", " << p.y << ")";
}

using Points = std::vector<Point>;

}  // namespace geometry
}  // namespace motion_planner