#pragma once

#include <Eigen/Core>
#include <octomap/OcTree.h>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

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

public:
  // Snapshot of contacts in the starting body. Never expand this as
  // odometry moves, or carve the planning map. Keys use the native grid.
  struct Overlap {
    Point origin;
    double resolution;
    struct Contact { Eigen::Vector3i id; bool occupied; };
    std::vector<Contact> cells;
  };
  Overlap contacts(const Point &start) const {
    const double r = tree.getResolution();
    Overlap mask{start,r,{}};
    const auto *here = tree.search(start.x(),start.y(),start.z());
    if (!here || (!tree.isNodeOccupied(here) && here->getOccupancy()>threshold)) return mask;
    const int n = int(std::ceil(body/r))+1;
    const Eigen::Vector3i base = (start.array()/r).floor().cast<int>();
    for (int x=-n;x<=n;++x) for (int y=-n;y<=n;++y) for (int z=-n;z<=n;++z) {
      const Eigen::Vector3i id = base+Eigen::Vector3i(x,y,z);
      const Point c = (id.cast<double>().array()+.5)*r;
      const double d2 = ((c-start).cwiseAbs().array()-.5*r).max(0.).square().sum();
      if (d2>body*body) continue;
      const auto *cell = tree.search(c.x(),c.y(),c.z());
      const bool occupied = cell && tree.isNodeOccupied(cell);
      // An existing unknown contact can only be shed, never entered.
      if ((occupied && (c-start).squaredNorm()<=body*body) ||
          (!occupied && d2>0 && (!cell || cell->getOccupancy()>threshold)))
        mask.cells.push_back({id,occupied});
    }
    return mask;
  }

private:
  // Distance to solid voxel boxes, with a separate hard veto for unobserved
  // or uncertain cells intersecting the swept body. Never use odom-carved free cells.
  double clearance(const Point &p, const Overlap *mask=nullptr) const {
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
            if (mask && mask->resolution == r && std::any_of(mask->cells.begin(),mask->cells.end(),
                [&](const auto &contact){ return contact.occupied==occupied &&
                    contact.id==Eigen::Vector3i(x,y,z); })) continue;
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

  // Check only the current footprint against unmasked hazards. SLAM jitter
  // is not a request to fly a new line from the measured pose to the exit.
  bool footprintClear(const Point &p, const Overlap &mask) const {
    return p.allFinite() && mask.resolution == tree.getResolution() && clearance(p,&mask)>=0;
  }

  template<class Allowed>
  bool valid(const Point &from, const Point &to, Allowed allowed, const Overlap *mask=nullptr) const {
    if (!from.allFinite() || !to.allFinite() || step < 0.005) return false;
    if (mask) {
      // Only retreat from contacts. A segment cannot cut deeper into a
      // wall or end inside the mask, even after tracking deviations.
      if (mask->resolution != tree.getResolution() || clearance(to) < 0) return false;
      for (const auto &contact : mask->cells) {
        const Point c = (contact.id.cast<double>().array()+.5)*mask->resolution;
        const Point delta = from-c;
        const Point outward = delta-delta.cwiseMax(-.5*mask->resolution).cwiseMin(.5*mask->resolution);
        if (outward.dot(to-from) < -1e-8) return false;
        if (!contact.occupied) {
          const auto *cell = tree.search(c.x(),c.y(),c.z());
          if (cell && tree.isNodeOccupied(cell)) return false;
          const double initial = ((mask->origin-c).cwiseAbs().array()-.5*mask->resolution).max(0.).square().sum();
          if (outward.squaredNorm()+1e-8 < initial) return false;
        }
      }
    }
    const int n = std::max(1, int(std::ceil((to-from).norm()/step)));
    double previous = 0;
    for (int i=0; i<=n; ++i) {
      const Point p = from + (to-from)*(double(i)/n);
      if (!allowed(p)) return false;
      const double d = clearance(p,mask);
      // Half-step padding covers the continuous segment between samples.
      if (d + 1e-8 < previous) return false;
      previous = d;
    }
    return true;
  }

  template<class Allowed, class Free>
  std::optional<Point> find(const Point &start, const EscapeLimits &limits,
                            Allowed allowed, Free free, const Overlap *mask=nullptr) const {
    if (!start.allFinite() || !allowed(start) || clearance(start,mask)<0) return {};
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
                valid(start,p,allowed,mask)) {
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
