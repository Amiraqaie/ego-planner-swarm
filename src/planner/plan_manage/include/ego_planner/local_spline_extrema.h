#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace ego_planner
{
// On a cubic position span, velocity is quadratic and acceleration is
// linear. Endpoints and the unique interior acceleration zero are the
// complete set of candidates for the maximum absolute velocity.
inline double cubicSpanVelocityPeak(double v0, double v1,
                                    double a0, double a1, double dt)
{
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  if (!std::isfinite(v0) || !std::isfinite(v1) ||
      !std::isfinite(a0) || !std::isfinite(a1) ||
      !std::isfinite(dt) || dt <= 0.0)
    return invalid;
  double peak = std::max(std::abs(v0), std::abs(v1));
  if ((a0 < 0.0 && a1 > 0.0) || (a0 > 0.0 && a1 < 0.0))
  {
    // Scale before division to avoid overflowing a1-a0.
    const double scale = std::max(std::abs(a0), std::abs(a1));
    const double u = (std::abs(a0) / scale) /
        (std::abs(a0) / scale + std::abs(a1) / scale);
    // Integral of linear acceleration at its zero: a0 * t / 2.
    const double v = v0 + (0.5 * u * dt) * a0;
    if (!std::isfinite(v))
      return invalid;
    peak = std::max(peak, std::abs(v));
  }
  return peak;
}
} // namespace ego_planner
