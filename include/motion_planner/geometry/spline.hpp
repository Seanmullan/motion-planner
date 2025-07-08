// #pragma once

// #include <memory>
// #include <vector>

// #include "point.hpp"

// namespace motion_planner {
// namespace geometry {

// /**
//  * @brief Constructs a Catmull-Rom spline for the given control points.
//  */
// class Spline {
// public:
//   explicit Spline(Points pts);
//   ~Spline();
//   Spline(const Spline&) = delete;
//   Spline& operator=(const Spline&) = delete;
//   Spline(Spline&&) noexcept;
//   Spline& operator=(Spline&&) noexcept;

//   Point operator()(double s) const;

//   double MaxParameter() const;

//   Point Prime(double s) const;

//   double Interpolate(double distance) const;

//   double ArcLength() const;

// private:
//   class Impl;
//   std::unique_ptr<Impl> impl_;
// };

// using SplinePtr = std::unique_ptr<Spline>;

// }  // namespace geometry
// }  // namespace motion_planner

#pragma once

#include <algorithm>
#include <boost/math/interpolators/catmull_rom.hpp>
#include <cmath>
#include <vector>

#include "point.hpp"

namespace motion_planner {
namespace geometry {

using Points = std::vector<Point>;

class Spline {
public:
  explicit Spline(Points pts) : spline_(std::move(pts), CLOSED, ALPHA) {
    ComputeArcLengthTable(ARC_DELTA);
  }

  Spline(const Spline&) = delete;
  Spline& operator=(const Spline&) = delete;

  Spline(Spline&&) noexcept = default;
  Spline& operator=(Spline&&) noexcept = default;

  inline Point operator()(double s) const {
    return spline_(s);
  }

  inline double MaxParameter() const {
    return spline_.max_parameter();
  }

  inline Point Prime(double s) const {
    return spline_.prime(s);
  }

  inline double Interpolate(double distance) const {
    if (arc_length_table_.empty()) return 0.0;
    if (distance <= 0.0) return 0.0;
    if (distance >= total_length_) return MaxParameter();

    const auto it = std::lower_bound(arc_length_table_.begin(), arc_length_table_.end(), distance,
                                     [](const auto& pair, double d) { return pair.second < d; });

    if (it == arc_length_table_.begin()) {
      return it->first;
    }

    auto next = it;
    auto prev = std::prev(it);

    double t0 = prev->first;
    double t1 = next->first;
    double d0 = prev->second;
    double d1 = next->second;

    double ratio = (distance - d0) / (d1 - d0);
    return t0 + ratio * (t1 - t0);
  }

  inline double ArcLength() const {
    return arc_length_table_.back().second;
  }

private:
  static constexpr double ALPHA = 0.75;
  static constexpr bool CLOSED = false;
  static constexpr double ARC_DELTA = 0.1;

  boost::math::catmull_rom<Point, Points> spline_;
  std::vector<std::pair<double, double>> arc_length_table_;
  double total_length_ = 0.0;

  void ComputeArcLengthTable(double step) {
    size_t num_steps = static_cast<size_t>(std::ceil(spline_.max_parameter() / step)) + 1;
    arc_length_table_.clear();
    arc_length_table_.reserve(num_steps);
    arc_length_table_.emplace_back(0.0, 0.0);

    Point prev = spline_(0.0);
    double accumulated = 0.0;

    for (double t = step; t <= spline_.max_parameter(); t += step) {
      Point curr = spline_(t);
      double dx = curr[0] - prev[0];
      double dy = curr[1] - prev[1];
      accumulated += std::hypot(dx, dy);
      arc_length_table_.emplace_back(t, accumulated);
      prev = curr;
    }

    total_length_ = accumulated;
  }
};

using SplinePtr = std::unique_ptr<Spline>;

}  // namespace geometry
}  // namespace motion_planner
