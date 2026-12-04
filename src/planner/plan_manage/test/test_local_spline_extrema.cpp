#include "ego_planner/local_spline_extrema.h"
// Keep assertions active in the package's Release build as well.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <limits>

int main()
{
  using ego_planner::cubicSpanVelocityPeak;
  const auto close = [](double actual, double expected) {
    assert(std::abs(actual - expected) < 1e-12);
  };
  // Uniform quadratic velocity CPs [0.23,0.33,0.23].
  // Endpoints 0.28, interior 0.305: conservative bound 0.33 fails.
  close(cubicSpanVelocityPeak(0.28, 0.28, 0.10, -0.10, 1.0), 0.305);
  // Negative-direction interior extremum.
  close(cubicSpanVelocityPeak(-0.28, -0.28, -0.10, 0.10, 1.0), 0.305);
  // Genuine overspeed, not a conservative false positive.
  close(cubicSpanVelocityPeak(0.28, 0.28, 0.20, -0.20, 1.0), 0.33);
  // Nonuniform span length, interior acceleration zero at u=1/3.
  close(cubicSpanVelocityPeak(0.2, 0.1, 0.1, -0.2, 2.0), 0.2 + 0.1/3.0);
  // Monotonic, constant and invalid cases.
  close(cubicSpanVelocityPeak(0.1, 0.3, 0.2, 0.2, 1.0), 0.3);
  close(cubicSpanVelocityPeak(-0.2, -0.2, 0.0, 0.0, 1.0), 0.2);
  assert(std::isnan(cubicSpanVelocityPeak(0, 0, 0, 0, 0)));
  assert(std::isnan(cubicSpanVelocityPeak(0, 0, std::numeric_limits<double>::infinity(), 0, 1)));
}
