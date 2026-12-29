#pragma once

#include <Eigen/Core>
#include <octomap/OcTree.h>
#include <algorithm>
#include <cmath>
#include <optional>

namespace ego_planner {
struct EscapeLimits {
  double radius = 1.0, speed = 0.2, acceleration = 0.3, extra = 0.10;
  double timeout = 5.0, body = 0.18;
  double tracking_error_radius = 0.12, arrival_tolerance = 0.07, settled_velocity = 0.08;
  double odom_timeout = 0.2, map_timeout = 2.0, settling_timeout = 5.0;
};

// A straight cubic with three repeated controls at either end starts and
// ends at rest. First/second control differences bound speed/acceleration.
inline double escapeKnot(double distance, double speed, double acceleration) {
  return std::max(distance / speed, std::sqrt(distance / acceleration));
}

class EscapeSpace {
  using Point = Eigen::Vector3d;
  const octomap::OcTree &tree;
  double threshold, body, step;

  // Distance to solid voxel boxes, with a separate hard veto for unobserved
  // or uncertain cells intersecting the swept body. Never use odom-carved free cells.
  double clearance(const Point &p) const {
    const double r = tree.getResolution();
    const double padded = body + step/2;
    // Allow one voxel of overlap with mapped obstacles during recovery only.
    // Unknown and uncertain space still require the full padded body radius.
    const double minimum = std::max(0.0, padded - r);
    const double extent = padded + 1.5*r;
    double best = extent;
    const auto lo = ((p.array()-extent)/r).floor().cast<int>().eval();
    const auto hi = ((p.array()+extent)/r).floor().cast<int>().eval();
    for (int x=lo.x(); x<=hi.x(); ++x)
      for (int y=lo.y(); y<=hi.y(); ++y)
        for (int z=lo.z(); z<=hi.z(); ++z) {
          const Point center = (Point(x,y,z).array()+0.5)*r;
          const double d2 = ((p-center).cwiseAbs().array()-0.5*r).max(0.).square().sum();
          if (d2 > best*best) continue;
          const auto *cell = tree.search(center.x(),center.y(),center.z());
          if (!cell || cell->getOccupancy() > threshold) {
            const bool occupied = cell && tree.isNodeOccupied(cell);
            const double required = occupied ? minimum : padded;
            if (d2 <= required*required) return -1;
            if (occupied) best = std::sqrt(d2);
          }
        }
    return best;
  }

public:
  EscapeSpace(const octomap::OcTree &map, double free_probability, double radius)
      : tree(map), threshold(free_probability), body(radius),
        step(std::min(0.02, map.getResolution()/2)) {}

  template<class Allowed>
  bool valid(const Point &from, const Point &to, Allowed allowed) const {
    if (!from.allFinite() || !to.allFinite() || step < 0.005) return false;
    const int n = std::max(1, int(std::ceil((to-from).norm()/step)));
    double previous = 0;
    for (int i=0; i<=n; ++i) {
      const Point p = from + (to-from)*(double(i)/n);
      if (!allowed(p)) return false;
      const double d = clearance(p);
      // Half-step padding covers the continuous segment between samples.
      if (d + 1e-8 < previous) return false;
      previous = d;
    }
    return true;
  }

  template<class Allowed, class Free>
  std::optional<Point> find(const Point &start, const EscapeLimits &limits,
                            Allowed allowed, Free free) const {
    if (!valid(start,start,allowed)) return {};
    std::optional<Point> result;
    double shortest = limits.radius, best_clearance = 0;
    for (int x=-1; x<=1; ++x)
      for (int y=-1; y<=1; ++y)
        for (int z=-1; z<=1; ++z) {
          if (!x && !y && !z) continue;
          const Point dir = Point(x,y,z).normalized();
          double exit = -1;
          for (int i=1; i*step <= shortest + 1e-8; ++i) {
            const Point p = start + dir*(i*step);
            if (!allowed(p)) break;
            if (!free(p)) {
              if (exit >= 0) break;
              continue;
            }
            if (exit < 0) exit = i*step;
            if (i*step+1e-8 < exit+limits.extra) continue;
            const double end_clearance = clearance(p);
            if ((!result || i*step < shortest || end_clearance > best_clearance + 1e-8) &&
                valid(start,p,allowed)) {
              best_clearance = end_clearance;
              shortest = i*step;
              result = p;
            }
            break;
          }
        }
    return result;
  }
};
} // namespace ego_planner
