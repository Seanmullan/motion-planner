#include <cmath>
#include <motion_planner/geometry/point.hpp>
#include <ostream>
#include <stdexcept>

namespace motion_planner {
namespace geometry {

Point::Point() : x(0.0), y(0.0) {
}

Point::Point(double x_, double y_) : x(x_), y(y_) {
}

Point Point::operator*(double scalar) const {
  return {x * scalar, y * scalar};
}

Point Point::operator+(const Point& other) const {
  return {x + other.x, y + other.y};
}

Point Point::operator-(const Point& other) const {
  return {x - other.x, y - other.y};
}

double& Point::operator[](std::size_t i) {
  if (i == 0) return x;
  if (i == 1) return y;
  throw std::out_of_range("Point index out of range");
}

const double& Point::operator[](std::size_t i) const {
  if (i == 0) return x;
  if (i == 1) return y;
  throw std::out_of_range("Point index out of range");
}

double Point::normalize() const {
  return std::atan2(y, x);
}

std::size_t Point::size() const {
  return 2;
}

std::ostream& operator<<(std::ostream& os, const Point& p) {
  return os << "Point(" << p.x << ", " << p.y << ")";
}

}  // namespace geometry
}  // namespace motion_planner
