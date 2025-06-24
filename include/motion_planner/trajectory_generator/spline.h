#include <boost/math/interpolators/cardinal_cubic_b_spline.hpp>

using namespace boost::math;

void f() {
  std::vector<double> y = {0, 1, 0, -1, 0};
  auto spline = interpolators::cardinal_cubic_b_spline<double>(y.data(), y.size(), 0.0, 1.0);
  double value = spline(2.5);
  std::cout << "spline(2.5) = " << value << std::endl;
}