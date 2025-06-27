#pragma once

#include <boost/math/interpolators/catmull_rom.hpp>

#include "point.h"

namespace motion_planner {
namespace geometry {

class Spline {
public:
  explicit Spline(Points pts) : spline_(std::move(pts), false, 0.75) {}

  Point operator()(double s) const { return spline_(s); }

  double max_parameter() const { return spline_.max_parameter(); }

private:
  boost::math::catmull_rom<Point, Points> spline_;
};

}  // namespace geometry
}  // namespace motion_planner