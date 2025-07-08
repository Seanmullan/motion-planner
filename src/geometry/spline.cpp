#include <boost/math/interpolators/catmull_rom.hpp>
#include <memory>
#include <motion_planner/geometry/spline.hpp>

namespace motion_planner {
namespace geometry {
namespace {
static constexpr double ALPHA = 0.75;
static constexpr bool CLOSED = false;
static constexpr double ARC_DELTA = 0.1;
}  // namespace

class Spline::Impl {
public:
  explicit Impl(Points pts) : spline_(std::move(pts), CLOSED, ALPHA) {
    ComputeArcLengthTable(ARC_DELTA);
  }

  Point operator()(double s) const {
    return spline_(s);
  }

  double MaxParameter() const {
    return spline_.max_parameter();
  }

  Point Prime(double s) const {
    return spline_.prime(s);
  }

  double Interpolate(double distance) const {
    if (arc_length_table_.empty()) {
      return 0.0;
    }
    if (distance <= 0.0) {
      return 0.0;
    }
    if (distance >= total_length_) {
      return MaxParameter();
    }

    const auto it = std::lower_bound(arc_length_table_.begin(), arc_length_table_.end(), distance,
                                     [](const auto& pair, double d) { return pair.second < d; });

    if (it == arc_length_table_.begin()) {
      return it->first;
    }

    const auto next = it;
    const auto prev = std::prev(it);

    const double t0 = prev->first;
    const double t1 = next->first;
    const double d0 = prev->second;
    const double d1 = next->second;

    const double ratio = (distance - d0) / (d1 - d0);
    const double t = t0 + ratio * (t1 - t0);

    return t;
  }

  double ArcLength() const {
    return arc_length_table_.back().second;
  }

private:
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

Spline::Spline() : impl_(nullptr) {
}

Spline::Spline(Points pts) : impl_(std::make_unique<Impl>(std::move(pts))) {
}

Spline::~Spline() = default;

Spline::Spline(Spline&&) noexcept = default;

Spline& Spline::operator=(Spline&&) noexcept = default;

Point Spline::operator()(double s) const {
  return (*impl_)(s);
}

double Spline::MaxParameter() const {
  return impl_->MaxParameter();
}

Point Spline::Prime(double s) const {
  return impl_->Prime(s);
}

double Spline::Interpolate(double distance) const {
  return impl_->Interpolate(distance);
}

double Spline::ArcLength() const {
  return impl_->ArcLength();
}

}  // namespace geometry
}  // namespace motion_planner
