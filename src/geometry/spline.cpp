#include <boost/math/interpolators/catmull_rom.hpp>
#include <memory>
#include <motion_planner/geometry/spline.hpp>

namespace motion_planner {
namespace geometry {
namespace {
static constexpr double ALPHA = 0.75;
static constexpr bool CLOSED = false;
}  // namespace

class Spline::Impl {
public:
  explicit Impl(Points pts) : spline_(std::move(pts), CLOSED, ALPHA) {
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

private:
  boost::math::catmull_rom<Point, Points> spline_;
};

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

}  // namespace geometry
}  // namespace motion_planner
