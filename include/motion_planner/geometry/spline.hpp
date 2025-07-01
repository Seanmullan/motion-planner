#pragma once

#include <memory>
#include <vector>

#include "point.hpp"

namespace motion_planner {
namespace geometry {

/**
 * @brief Constructs a Catmull-Rom spline for the given control points.
 */
class Spline {
public:
  explicit Spline(Points pts);
  ~Spline();
  Spline(const Spline&) = delete;
  Spline& operator=(const Spline&) = delete;
  Spline(Spline&&) noexcept;
  Spline& operator=(Spline&&) noexcept;

  Point operator()(double s) const;

  double MaxParameter() const;

  Point Prime(double s) const;

  double Interpolate(double distance) const;

  double ArcLength() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

using SplinePtr = std::unique_ptr<Spline>;

}  // namespace geometry
}  // namespace motion_planner
