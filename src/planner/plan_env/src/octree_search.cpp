#include "plan_env/grid_map.h"

#include <array>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace
{
using Clock = std::chrono::steady_clock;
using Point = Eigen::Vector3d;
using Key = Eigen::Vector3i;
constexpr float blocked = std::numeric_limits<float>::infinity();

struct Cell
{
  Key low;
  int depth;

  bool operator==(const Cell &other) const { return depth == other.depth && low == other.low; }
};

size_t mix(size_t a, size_t b)
{
  return a ^ (b + 0x9e3779b9U + (a << 6) + (a >> 2));
}

struct CellHash
{
  size_t operator()(const Cell &cell) const
  {
    return mix(mix(mix(cell.depth, cell.low.x()), cell.low.y()), cell.low.z());
  }
};

struct Edge
{
  Cell from, to;

  bool operator==(const Edge &other) const
  {
    return (from == other.from && to == other.to) || (from == other.to && to == other.from);
  }
};

struct EdgeHash
{
  size_t operator()(const Edge &edge) const
  {
    const size_t a = CellHash{}(edge.from), b = CellHash{}(edge.to);
    return mix(std::min(a, b), std::max(a, b));
  }
};

// Supercover traversal. At a simultaneous plane crossing, check every touched
// side voxel. A segment on a voxel face checks both incident voxel columns.
template <typename Allowed>
bool traverse(const Point &a, const Point &b, double resolution, const Point &origin, Allowed allowed)
{
  constexpr double epsilon = 1e-9;
  Point from = (a - origin) / resolution, to = (b - origin) / resolution;
  for (int axis = 0; axis < 3; ++axis)
  {
    if (std::abs(from[axis] - std::round(from[axis])) < epsilon)
      from[axis] = std::round(from[axis]);
    if (std::abs(to[axis] - std::round(to[axis])) < epsilon)
      to[axis] = std::round(to[axis]);
  }
  const Point direction = to - from;
  Key voxel = from.array().floor().cast<int>();
  Key step = Key::Zero();
  Point next, stride;
  unsigned on_face = 0;
  for (int axis = 0; axis < 3; ++axis)
  {
    if (direction[axis] == 0.0)
    {
      next[axis] = stride[axis] = std::numeric_limits<double>::infinity();
      if (from[axis] == voxel[axis])
        on_face |= 1U << axis;
      continue;
    }
    step[axis] = direction[axis] > 0 ? 1 : -1;
    stride[axis] = 1.0 / std::abs(direction[axis]);
    next[axis] = (voxel[axis] + (step[axis] > 0) - from[axis]) / direction[axis];
  }
  const auto check = [&](const Key &base) {
    for (unsigned mask = on_face;; mask = (mask - 1) & on_face)
    {
      Key touched = base;
      for (int axis = 0; axis < 3; ++axis)
        if (mask & (1U << axis))
          --touched[axis];
      if (!allowed(touched))
        return false;
      if (!mask)
        return true;
    }
  };
  if (!check(voxel))
    return false;
  while (true)
  {
    const double t = next.minCoeff();
    if (t > 1.0 + epsilon)
      return true;
    unsigned crossing = 0;
    for (int axis = 0; axis < 3; ++axis)
      if (next[axis] <= t + epsilon)
        crossing |= 1U << axis;
    for (unsigned mask = crossing; mask; mask = (mask - 1) & crossing)
    {
      Key touched = voxel;
      for (int axis = 0; axis < 3; ++axis)
        if (mask & (1U << axis))
          touched[axis] += step[axis];
      if (!check(touched))
        return false;
    }
    for (int axis = 0; axis < 3; ++axis)
      if (crossing & (1U << axis))
      {
        voxel[axis] += step[axis];
        next[axis] += stride[axis];
      }
  }
}

geometry_msgs::msg::Point pointMessage(const Point &p)
{
  geometry_msgs::msg::Point result;
  result.x = p.x();
  result.y = p.y();
  result.z = p.z();
  return result;
}
}  // namespace

class GridMap::OctreeSearch
{
public:
  OctreeSearch(GridMap &map, std::shared_ptr<const octomap::OcTree> tree, const Point &start,
               const Point &goal, Clock::time_point deadline, bool exact, SearchAltitude altitude = {})
      : altitude_(altitude), map_(map), tree_(std::move(tree)), start_(start), goal_(goal), deadline_(deadline),
        tree_depth_(tree_->getTreeDepth()), size_(1 << tree_depth_), resolution_(tree_->getResolution()),
        origin_(Point::Constant(-0.5 * size_ * resolution_)),
        preferred_(map_.global_octree_depth_),
        deepest_(map_.global_octree_adaptive_ ? map_.global_octree_max_depth_ : preferred_),
        threshold_(map_.global_octree_free_probability_), start_key_(key(start)), goal_key_(key(goal))
  {
    map_.posToIndex(start_, dense_start_);
    escape_ = exact && confidence(start_key_) == Unknown && !inflated(dense_start_);
  }

  bool admissibleEndpoints(bool exact)
  {
    const auto start_confidence = confidence(start_key_);
    if (inflated(dense_start_) || (start_confidence != Free && !escape_))
      return false;
    return !exact || (confidence(goal_key_) == Free && map_.isKnownFreePosition(goal_) &&
        std::isfinite(segment(goal_, goal_)));
  }

  bool blockedGoalBoundary(std::vector<Point> *centers)
  {
    std::vector<Point> incident_centers;
    const auto collect = [&](double resolution, const Point &origin) {
      size_t count = 0;
      traverse(goal_, goal_, resolution, origin, [&](const Key &cell) {
        ++count;
        incident_centers.push_back(origin + resolution * (cell.cast<double>().array() + 0.5).matrix());
        return true;
      });
      return count > 1;
    };
    const bool octomap_boundary = collect(resolution_, origin_);
    const bool grid_boundary = collect(map_.getResolution(), map_.getOrigin());
    if ((!octomap_boundary && !grid_boundary) || std::isfinite(segment(goal_, goal_)))
      return false;
    if (!centers)
      return true;

    std::sort(incident_centers.begin(), incident_centers.end(), [&](const Point &a, const Point &b) {
      const double da = (a - goal_).squaredNorm(), db = (b - goal_).squaredNorm();
      if (da != db)
        return da < db;
      return std::make_tuple(a.x(), a.y(), a.z()) < std::make_tuple(b.x(), b.y(), b.z());
    });
    for (const auto &point : incident_centers)
      if ((point - goal_).squaredNorm() > 1e-12 && std::isfinite(segment(point, point)) &&
          std::none_of(centers->begin(), centers->end(), [&](const Point &other) {
            return (point - other).squaredNorm() <= 1e-12;
          }))
        centers->push_back(point);
    return true;
  }

  bool run(std::vector<Point> &raw, bool exact, bool &limited)
  {
    const Cell start_region = containing(start_key_, preferred_);
    if (validKey(goal_key_) && start_region == containing(goal_key_, preferred_) &&
        (goal_ - start_).norm() <= map_.mp_.free_astar_max_seg_ && accepted(start_region))
    {
      const float direct = cost(start_vertex_, goal_vertex_);
      if (std::isfinite(direct) &&
          direct <= (goal_ - start_).norm() * map_.mp_.resolution_inv_ + 1e-5)
      {
        raw = {start_, goal_};
        return true;
      }
    }

    struct QueueEntry { Cell cell; double score, estimate, distance; };
    const auto after = [](const QueueEntry &a, const QueueEntry &b) {
      return a.score == b.score ? a.estimate > b.estimate : a.score > b.score;
    };
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, decltype(after)> open(after);
    std::unordered_map<Cell, double, CellHash> best_cost{{start_vertex_, 0.0}};
    std::unordered_map<Cell, Cell, CellHash> parents;
    Cell best = start_vertex_;
    double closest = heuristic(best);
    open.push({best, closest, closest, 0.0});
    bool reached = false;
    if (std::isfinite(costIfCached(start_vertex_, goal_vertex_)))
    {
      const double direct = costIfCached(start_vertex_, goal_vertex_);
      best_cost.emplace(goal_vertex_, direct);
      parents.emplace(goal_vertex_, start_vertex_);
      open.push({goal_vertex_, direct, 0.0, direct});
    }

    while (!open.empty() && !expired() && expanded_ < map_.mp_.free_astar_max_nodes_)
    {
      const auto current = open.top();
      open.pop();
      if (current.distance != best_cost.at(current.cell))
        continue;
      if (current.cell == goal_vertex_)
      {
        reached = true;
        best = goal_vertex_;
        break;
      }
      ++expanded_;
      if (markersEnabled() && current.cell.depth > 0 && expanded_markers_.size() < marker_limit_)
        expanded_markers_.push_back(current.cell);
      if (current.estimate < closest)
      {
        best = current.cell;
        closest = current.estimate;
      }

      for (const auto &neighbor : neighbors(current.cell))
      {
        const double distance = current.distance + cost(current.cell, neighbor);
        const auto old = best_cost.find(neighbor);
        if (old != best_cost.end() && old->second <= distance)
          continue;
        best_cost.insert_or_assign(neighbor, distance);
        parents.insert_or_assign(neighbor, current.cell);
        const double estimate = heuristic(neighbor);
        open.push({neighbor, distance + estimate, estimate, distance});
      }
    }
    limited = !reached && (expired() || (!open.empty() && expanded_ >= map_.mp_.free_astar_max_nodes_));
    if (!reached && best_cost.find(goal_vertex_) != best_cost.end())
    {
      best = goal_vertex_;
      reached = true;
    }
    if ((exact && !reached) || best == start_vertex_)
      return false;
    for (Cell cell = best;; cell = parents.at(cell))
    {
      raw.push_back(position(cell));
      if (cell == start_vertex_)
        break;
    }
    std::reverse(raw.begin(), raw.end());
    return reached;
  }

  int expanded() const { return expanded_; }

  float segment(const Point &a, const Point &b)
  {
    ++edge_checks_;
    if (expired() || !map_.isInMap(a) || !map_.isInMap(b))
      return blocked;
    const bool can_escape = escape_ && (a == start_ || b == start_);
    const auto dense_free = [&](const Key &voxel) {
      return !expired() && !inflated(voxel) &&
          (map_.md_.free_buffer_[map_.toAddress(voxel)] == 1 ||
           (can_escape && voxel == dense_start_));
    };
    const auto confident = [&](const Key &voxel) {
      if (expired())
        return false;
      const auto value = confidence(voxel);
      return value == Free || (value == Unknown && can_escape && voxel == start_key_);
    };
    if (!confident(key(a)) || !confident(key(b)) ||
        !traverse(a, b, map_.getResolution(), map_.getOrigin(), dense_free) ||
        !traverse(a, b, resolution_, origin_, confident))
      return blocked;
    return map_.segmentCost(a, b, true, can_escape ? &dense_start_ : nullptr);
  }

  void report(const std::vector<Point> &raw, const std::vector<Point> &path, bool fallback,
              bool reached, bool limited, Clock::time_point started)
  {
    const auto elapsed = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    double length = 0.0, cost_sum = 0.0;
    double clearance = std::numeric_limits<double>::quiet_NaN();
    for (size_t i = 1; i < path.size(); ++i)
    {
      const auto &a = path[i - 1], &b = path[i];
      const double distance = (b - a).norm();
      length += distance;
      cost_sum += map_.segmentCost(a, b, true, escape_ ? &dense_start_ : nullptr);
      const int samples = std::max(1, static_cast<int>(std::ceil(distance / map_.getResolution())));
      for (int j = 0; j <= samples; ++j)
      {
        const double value = map_.cappedObstacleClearance(a + (b - a) * (static_cast<double>(j) / samples));
        if (std::isfinite(value))
          clearance = std::isfinite(clearance) ? std::min(clearance, value) : value;
      }
    }
    RCLCPP_INFO(map_.node_->get_logger(),
        "Octree A* resolution=%.3fm depth=%d..%d cells=%.3f..%.3fm expanded=%d edge_checks=%zu "
        "classify=%.3fms search=%.3fms path=%.3fm cost=%.3f clearance_penalty=%.3f "
        "min_clearance_capped=%.3fm fallback=%d reached=%d limited=%d",
        resolution_, preferred_, deepest_, width(preferred_) * resolution_, width(deepest_) * resolution_,
        expanded_, edge_checks_, classification_ms_, elapsed, length, cost_sum,
        cost_sum - length * map_.mp_.resolution_inv_, clearance, fallback, reached, limited);
    publishMarkers(raw, path);
  }

private:
  enum Confidence { Unknown, Blocked, Free };
  static constexpr size_t marker_limit_ = 3000;

  bool expired() const { return map_.searchCanceled() || Clock::now() >= deadline_; }
  int width(int depth) const { return 1 << (tree_depth_ - depth); }
  bool validKey(const Key &k) const { return (k.array() >= 0).all() && (k.array() < size_).all(); }

  Key key(const Point &position) const
  {
    octomap::OcTreeKey voxel;
    if (!position.allFinite() ||
        !tree_->coordToKeyChecked(position.x(), position.y(), position.z(), voxel))
      return Key::Constant(-1);
    return Key(voxel[0], voxel[1], voxel[2]);
  }

  static octomap::OcTreeKey octomapKey(const Key &k)
  {
    return octomap::OcTreeKey(k.x(), k.y(), k.z());
  }

  Cell containing(Key voxel, int depth) const
  {
    const int extent = width(depth);
    return {(voxel / extent) * extent, depth};
  }

  Point position(const Cell &cell) const
  {
    if (cell == start_vertex_)
      return start_;
    if (cell == goal_vertex_)
      return goal_;
    return origin_ + (cell.low.cast<double>().array() + 0.5 * width(cell.depth)).matrix() * resolution_;
  }

  double heuristic(const Cell &cell) const { return (position(cell) - goal_).norm() * map_.mp_.resolution_inv_; }

  bool inflated(const Key &k) const
  {
    return !map_.isInMap(k) || map_.md_.occupancy_buffer_inflate_[map_.toAddress(k)] != 0;
  }

  Confidence confidence(const Key &voxel)
  {
    if (!validKey(voxel))
      return Blocked;
    const auto id = octomapKey(voxel);
    const auto found = voxel_confidence_.find(id);
    if (found != voxel_confidence_.end())
      return found->second;
    const auto *node = tree_->search(id);
    const auto value = !node ? Unknown : confidentlyFree(*node) ? Free : Blocked;
    voxel_confidence_.emplace(id, value);
    return value;
  }

  bool confidentlyFree(const octomap::OcTreeNode &node) const
  {
    return !tree_->isNodeOccupied(node) && node.getOccupancy() <= threshold_;
  }

  bool covered(const octomap::OcTreeNode *node)
  {
    if (!node || expired())
      return false;
    const auto found = coverage_.find(node);
    if (found != coverage_.end())
      return found->second;
    bool free = true;
    if (!tree_->nodeHasChildren(node))
      free = confidentlyFree(*node);
    else
      for (unsigned i = 0; i < 8; ++i)
        if (!tree_->nodeChildExists(node, i) || !covered(tree_->getNodeChild(node, i)))
        {
          free = false;
          break;
        }
    coverage_.emplace(node, free);
    return free;
  }

  bool accepted(const Cell &cell)
  {
    const auto found = classification_.find(cell);
    if (found != classification_.end())
      return found->second;
    const auto started = Clock::now();
    const Point center = position(cell);
    const double half = width(cell.depth) * resolution_ / 2.0;
    const Point lo = center.array() - half, hi = center.array() + half;
    const bool valid = altitude_.contains(center.z()) && (lo.array() >= map_.mp_.map_min_boundary_.array() - 1e-8).all() &&
        (hi.array() <= map_.mp_.map_max_boundary_.array() + 1e-8).all() &&
        map_.isKnownFreePosition(center) &&
        covered(tree_->search(octomapKey(cell.low), cell.depth));
    classification_.emplace(cell, valid);
    classification_ms_ += std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    return valid;
  }

  float cost(const Cell &a, const Cell &b)
  {
    const Edge edge{a, b};
    const auto found = edges_.find(edge);
    if (found != edges_.end())
      return found->second;
    const float value = segment(position(a), position(b));
    edges_.emplace(edge, value);
    return value;
  }

  float costIfCached(const Cell &a, const Cell &b) const
  {
    const auto found = edges_.find({a, b});
    return found == edges_.end() ? blocked : found->second;
  }

  template <typename Visitor>
  void children(const Cell &parent, const Visitor &visit)
  {
    if (parent.depth >= deepest_ || expired())
      return;
    if (markersEnabled() && subdivided_.size() < marker_limit_)
      subdivided_.insert(parent);
    const int half = width(parent.depth + 1);
    for (int i = 0; i < 8 && !expired(); ++i)
      visit(Cell{parent.low + Key(i & 1, (i >> 1) & 1, (i >> 2) & 1) * half, parent.depth + 1});
  }

  // Keep partially overlapping parents so legal children remain reachable.
  bool outsideAltitude(const Cell &cell) const
  {
    if (!altitude_.enabled) return false;
    const double low = origin_.z() + cell.low.z() * resolution_;
    return low > altitude_.high || low + width(cell.depth) * resolution_ < altitude_.low;
  }

  void faceCandidates(const Cell &source, const Cell &current, const Cell &candidate, int axis,
                      int across, std::unordered_set<Cell, CellHash> &result)
  {
    const int extent = width(candidate.depth);
    const int source_extent = width(source.depth);
    for (int i = 0; i < 3; ++i)
      if (i == axis ? (across < candidate.low[i] || across >= candidate.low[i] + extent)
                    : (candidate.low[i] >= source.low[i] + source_extent ||
                       source.low[i] >= candidate.low[i] + extent))
        return;
    // An absent subtree cannot contain a navigable cell at a finer depth.
    if (outsideAltitude(candidate) || expired() || !tree_->search(octomapKey(candidate.low), candidate.depth))
      return;
    if (!(candidate == current) && accepted(candidate) && std::isfinite(cost(current, candidate)))
    {
      result.insert(candidate);
      return;
    }
    children(candidate, [&](const Cell &child) { faceCandidates(source, current, child, axis, across, result); });
  }

  void addFaces(const Cell &source, const Cell &current, std::unordered_set<Cell, CellHash> &result)
  {
    const int extent = width(source.depth);
    for (int axis = 0; axis < 3 && !expired(); ++axis)
      for (int side : {-1, 1})
      {
        Key across = source.low;
        across[axis] += side > 0 ? extent : -1;
        if (validKey(across))
          faceCandidates(source, current, containing(across, preferred_), axis, across[axis], result);
      }
  }

  void internalCandidates(const Cell &current, const Cell &candidate, std::unordered_set<Cell, CellHash> &result)
  {
    if (outsideAltitude(candidate) || expired() || !tree_->search(octomapKey(candidate.low), candidate.depth))
      return;
    if (accepted(candidate) && std::isfinite(cost(current, candidate)))
    {
      result.insert(candidate);
      return;
    }
    children(candidate, [&](const Cell &child) { internalCandidates(current, child, result); });
  }

  const std::vector<Cell> &neighbors(const Cell &cell)
  {
    const auto found = neighbors_.find(cell);
    if (found != neighbors_.end())
      return found->second;
    std::unordered_set<Cell, CellHash> result;
    if (cell == start_vertex_)
    {
      if (validKey(start_key_))
      {
        for (int depth = preferred_; depth <= deepest_ && !expired(); ++depth)
        {
          const Cell region = containing(start_key_, depth);
          if (accepted(region) && std::isfinite(cost(cell, region)))
            result.insert(region);
          addFaces(region, cell, result);
          if (!result.empty())
            break;
        }
      }
    }
    else
    {
      addFaces(cell, cell, result);
      const double extent = width(cell.depth) * resolution_;
      const bool near_goal = (position(cell) - goal_).lpNorm<Eigen::Infinity>() <= 1.5 * extent;
      if (near_goal && std::isfinite(cost(cell, goal_vertex_)))
        result.insert(goal_vertex_);
      // An otherwise free cell can have a poor center-to-center connection
      // across a boundary. Offer smaller representatives inside that cell.
      if (result.empty() || (near_goal && !result.count(goal_vertex_)))
        children(cell, [&](const Cell &child) { internalCandidates(cell, child, result); });
    }
    return neighbors_.emplace(cell, std::vector<Cell>(result.begin(), result.end())).first->second;
  }

  bool markersEnabled() const
  {
    return map_.global_octree_markers_ && map_.global_octree_markers_->get_subscription_count() > 0;
  }

  void publishMarkers(const std::vector<Point> &raw, const std::vector<Point> &path)
  {
    if (!markersEnabled())
      return;
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray output;
    Marker clear;
    clear.action = Marker::DELETEALL;
    output.markers.push_back(clear);
    const auto marker = [&](const char *ns, int type, int id, float r, float g, float b, float alpha) {
      Marker m;
      m.header.frame_id = map_.mp_.frame_id_;
      m.header.stamp = map_.node_->now();
      m.ns = ns;
      m.type = type;
      m.id = id;
      m.pose.orientation.w = 1.0;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = alpha;
      return m;
    };
    for (int depth = preferred_; depth <= deepest_; ++depth)
    {
      auto free = marker("free_cells", Marker::CUBE_LIST, depth, .1, .7, .2, .12);
      auto split = marker("subdivided_cells", Marker::CUBE_LIST, depth, 1., .5, .1, .08);
      auto expanded = marker("expanded_nodes", Marker::CUBE_LIST, depth, .2, .4, 1., .32);
      const double scale = width(depth) * resolution_;
      free.scale.x = free.scale.y = free.scale.z = scale * .98;
      split.scale = free.scale;
      expanded.scale.x = expanded.scale.y = expanded.scale.z = scale * .35;
      for (const auto &[cell, accepted_cell] : classification_)
        if (accepted_cell && cell.depth == depth && free.points.size() < marker_limit_)
          free.points.push_back(pointMessage(position(cell)));
      for (const auto &cell : subdivided_)
        if (cell.depth == depth)
          split.points.push_back(pointMessage(position(cell)));
      for (const auto &cell : expanded_markers_)
        if (cell.depth == depth)
          expanded.points.push_back(pointMessage(position(cell)));
      output.markers.push_back(std::move(free));
      output.markers.push_back(std::move(split));
      output.markers.push_back(std::move(expanded));
    }
    auto line = [&](const std::vector<Point> &points, const char *ns, float r, float g) {
      auto m = marker(ns, Marker::LINE_STRIP, 0, r, g, 1., 1.);
      m.scale.x = 0.035;
      for (const auto &p : points)
        m.points.push_back(pointMessage(p));
      output.markers.push_back(std::move(m));
    };
    line(raw, "raw_route", .6, .2);
    line(path, "shortcut_route", .1, .8);
    map_.global_octree_markers_->publish(output);
  }

  const SearchAltitude altitude_;
  GridMap &map_;
  std::shared_ptr<const octomap::OcTree> tree_;
  Point start_, goal_;
  Clock::time_point deadline_;
  int tree_depth_, size_;
  double resolution_;
  Point origin_;
  int preferred_, deepest_;
  double threshold_;
  Key start_key_, goal_key_, dense_start_;
  bool escape_;
  int expanded_ = 0;
  size_t edge_checks_ = 0;
  double classification_ms_ = 0.0;
  const Cell start_vertex_{Key(0, 0, 0), 0}, goal_vertex_{Key(1, 0, 0), 0};
  std::unordered_map<const octomap::OcTreeNode *, bool> coverage_;
  std::unordered_map<octomap::OcTreeKey, Confidence, octomap::OcTreeKey::KeyHash> voxel_confidence_;
  std::unordered_map<Cell, bool, CellHash> classification_;
  std::unordered_map<Cell, std::vector<Cell>, CellHash> neighbors_;
  std::unordered_map<Edge, float, EdgeHash> edges_;
  std::unordered_set<Cell, CellHash> subdivided_;
  std::vector<Cell> expanded_markers_;
};

bool GridMap::blockedGlobalGoalBoundary(const Point &goal, std::vector<Point> *centers)
{
  const auto tree = std::atomic_load(&octree_snapshot_);
  if (!tree || !goal.allFinite() || !isInMap(goal))
    return false;
  OctreeSearch search(*this, tree, goal, goal, Clock::time_point::max(), false);
  return search.blockedGoalBoundary(centers);
}

bool GridMap::searchOctreePath(const Point &start, const Point &goal, std::vector<Point> &path,
                              bool exact, Clock::time_point deadline, bool *search_limit_hit,
                              std::vector<Point> *raw_path, SearchAltitude altitude)
{
  const auto started = Clock::now();
  path.clear();
  if (raw_path)
    raw_path->clear();
  if (search_limit_hit)
    *search_limit_hit = false;
  const auto tree = std::atomic_load(&octree_snapshot_);
  if (!tree || !start.allFinite() || !goal.allFinite() || !isInMap(start) || !isInMap(goal))
  {
    RCLCPP_WARN(node_->get_logger(), "Global octree search requires a current OcTree and in-bounds endpoints");
    return false;
  }

  OctreeSearch search(*this, tree, start, goal, deadline, exact, altitude);
  std::vector<Point> raw;
  bool limited = false;
  const bool admissible = search.admissibleEndpoints(exact);
  bool reached = admissible && search.run(raw, exact, limited);
  bool fallback = false;
  const auto edge_cost = [&](const Point &a, const Point &b) { return search.segment(a, b); };
  const int remaining_nodes = mp_.free_astar_max_nodes_ - search.expanded();
  if (admissible && !reached && global_octree_fallback_ && remaining_nodes > 0 && !searchCanceled() && Clock::now() < deadline)
  {
    fallback = true;
    std::vector<Point> fallback_raw, fallback_path;
    bool fallback_limited = false;
    const bool fallback_reached = searchPath(start, goal, fallback_path, exact, deadline,
                                             &fallback_limited, &fallback_raw, false, edge_cost, remaining_nodes, altitude);
    limited = limited || fallback_limited;
    if (fallback_reached || (!fallback_path.empty() &&
        (raw.empty() || (fallback_path.back() - goal).norm() < (raw.back() - goal).norm())))
    {
      reached = fallback_reached;
      raw = std::move(fallback_raw);
      path = std::move(fallback_path);
    }
  }
  if (path.empty() && raw.size() >= 2)
    shortcutGlobalPath(raw, path, edge_cost, deadline);
  if (searchCanceled() || std::atomic_load(&octree_snapshot_) != tree)
  {
    path.clear();
    return false;
  }
  search.report(raw, path, fallback, reached, limited, started);
  if (search_limit_hit)
    *search_limit_hit = limited && !reached;
  if (raw_path)
    *raw_path = std::move(raw);
  return reached;
}
