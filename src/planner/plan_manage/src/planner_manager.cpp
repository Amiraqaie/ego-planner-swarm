// #include <fstream>
#include <ego_planner/planner_manager.h>
#include <ego_planner/local_spline_extrema.h>
#include <ego_planner/local_qp_repair.h>
#include <array>
#include <iomanip>
#include <sstream>
#include <thread>
#include "visualization_msgs/msg/marker.hpp" // zx-todo

namespace ego_planner
{
  namespace
  {
  // Use the same derivative-control-point, componentwise limits as
  // UniformBspline::checkFeasibility. These are conservative bounds,
  // not measured vehicle speeds or sampled curve extrema.
  std::string feasibilityDetails(UniformBspline &spline, double max_vel,
                                 double max_acc, double tolerance)
  {
    std::ostringstream out;
    out << std::fixed << std::setprecision(6);
    const auto q = spline.getControlPoint();
    const double dt = spline.getInterval();
    out << "dt=" << dt << " s, duration=" << spline.getTimeSum() << " s";
    if (q.rows() != 3 || q.cols() < 4 || !q.allFinite() ||
        !std::isfinite(dt) || dt <= 0.0 ||
        !std::isfinite(max_vel) || max_vel <= 0.0 ||
        !std::isfinite(max_acc) || max_acc <= 0.0 || !std::isfinite(tolerance))
      return out.str() + "; invalid spline/limit data";
    const auto v = spline.getDerivative().getControlPoint();
    const auto a = spline.getDerivative().getDerivative().getControlPoint();
    if (!v.allFinite() || !a.allFinite())
      return out.str() + "; nonfinite derivative control points";
    const double v_limit = max_vel * (1.0 + tolerance) + 1e-4;
    const double a_limit = max_acc * (1.0 + tolerance) + 1e-4;
    const auto describe = [&](const Eigen::MatrixXd &points, double nominal,
                              double effective, const char *label, const char *unit) {
      Eigen::Index axis = 0, index = 0;
      const double peak = points.cwiseAbs().maxCoeff(&axis, &index);
      const Eigen::Vector3d peaks = points.cwiseAbs().rowwise().maxCoeff();
      out << "; " << label << " |component| peaks XYZ=("
          << peaks.x() << ", " << peaks.y() << ", " << peaks.z() << ") " << unit
          << ", nominal limit=" << nominal << ", effective limit=" << effective
          << ", worst=" << points(axis, index) << " at " << "XYZ"[axis]
          << " derivative CP[" << index << "]";
      if (peak > effective)
        out << " VIOLATION (+" << peak - effective << " " << unit << ")";
      else
        out << " PASS";
    };
    describe(v, max_vel, v_limit, "velocity", "m/s");
    describe(a, max_acc, a_limit, "acceleration", "m/s^2");
    const double vp = v.cwiseAbs().maxCoeff(), ap = a.cwiseAbs().maxCoeff();
    const double required_scale = std::max({1.0, vp / max_vel, std::sqrt(ap / max_acc)});
    out << "; nominal uniform-retiming estimate=" << required_scale
        << "; componentwise feasibility=" << (vp <= v_limit && ap <= a_limit ? "PASS" : "FAIL");
    return out.str();
  }

  void fixBoundary(Eigen::MatrixXd &q, double dt, const Eigen::Vector3d &position,
                   const Eigen::Vector3d &velocity, const Eigen::Vector3d &acceleration, bool end);

  std::optional<double> closestWaypointTime(UniformBspline &spline, const Eigen::Vector3d &point)
  {
    const double duration = spline.getTimeSum();
    const double speed = spline.getDerivative().getMaxControlPointNorm();
    const double count = std::ceil(duration * std::max(speed, 0.1) / 0.05);
    if (!std::isfinite(duration) || duration <= 0.0 || !std::isfinite(count) || count < 0.0)
      return std::nullopt;
    const int intervals = static_cast<int>(std::clamp(count, 1.0, 8192.0));
    double best_distance = std::numeric_limits<double>::infinity();
    double best_time = 0.0;
    for (int i = 0; i <= intervals; ++i)
    {
      const double t = duration * i / intervals;
      const double distance = (spline.evaluateDeBoorT(t) - point).norm();
      if (distance < best_distance)
      {
        best_distance = distance;
        best_time = t;
      }
    }
    return std::isfinite(best_distance) ? std::optional<double>(best_time) : std::nullopt;
  }
  }

  EGOPlannerManager::EGOPlannerManager() {}

  EGOPlannerManager::~EGOPlannerManager() {}

  void EGOPlannerManager::initPlanModules(rclcpp::Node::SharedPtr &node, PlanningVisualization::Ptr vis)
  {
    node->declare_parameter("manager/max_vel", -1.0);
    node->declare_parameter("manager/max_acc", -1.0);
    node->declare_parameter("manager/max_jerk", -1.0);
    node->declare_parameter("manager/feasibility_tolerance", 0.0);
    node->declare_parameter("manager/control_points_distance", -1.0);
    node->declare_parameter("manager/planning_horizon", 5.0);
    node->declare_parameter("manager/use_distinctive_trajs", false);
    node->declare_parameter("manager/drone_id", -1);

    node->get_parameter("manager/max_vel", pp_.max_vel_);
    node->get_parameter("manager/max_acc", pp_.max_acc_);
    node->get_parameter("manager/max_jerk", pp_.max_jerk_);
    node->get_parameter("manager/feasibility_tolerance", pp_.feasibility_tolerance_);
    node->get_parameter("manager/control_points_distance", pp_.ctrl_pt_dist);
    node->get_parameter("manager/planning_horizon", pp_.planning_horizen_);
    node->get_parameter("manager/use_distinctive_trajs", pp_.use_distinctive_trajs);
    node->get_parameter("manager/drone_id", pp_.drone_id);

    global_spline_adaptive_enabled_ = node->declare_parameter("manager/global_spline_adaptive_enabled", true);
    global_spline_sample_spacing_ = node->declare_parameter("manager/global_spline_sample_spacing", 0.25);
    global_spline_max_samples_ = node->declare_parameter("manager/global_spline_max_samples", 128);
    global_spline_turn_weight_ = node->declare_parameter("manager/global_spline_turn_weight", 1.0);
    global_spline_retime_retries_ = node->declare_parameter("manager/global_spline_retime_retries", 2);
    global_spline_budget_ms_ = node->declare_parameter("manager/global_spline_budget_ms", 15);
    local_progress_cost_enabled_ = node->declare_parameter("manager/local_progress_cost_enabled", true);
    local_progress_horizon_ = node->declare_parameter("manager/local_progress_horizon", 2.0);
    local_progress_weight_ = node->declare_parameter("manager/local_progress_weight", 1.0);
    local_progress_fraction_ = node->declare_parameter("manager/local_progress_fraction", 0.6);
    if (!std::isfinite(local_progress_horizon_) || local_progress_horizon_<=0 || local_progress_horizon_>5 ||
        !std::isfinite(local_progress_weight_) || local_progress_weight_<0 ||
        !std::isfinite(local_progress_fraction_) || local_progress_fraction_<0 || local_progress_fraction_>1)
      throw std::invalid_argument("Invalid local progress cost parameters");
    local_skip_feasible_refinement_ = node->declare_parameter("manager/local_skip_feasible_refinement", true);
    local_qp_repair_enabled_ = node->declare_parameter("manager/local_qp_repair_enabled", true);
    local_adaptive_knot_enabled_ = node->declare_parameter("manager/local_adaptive_knot_enabled", true);
    local_use_global_geometry_seed_ = node->declare_parameter("manager/local_use_global_geometry_seed", true);
    local_preserve_global_timing_ = node->declare_parameter("manager/local_preserve_global_timing", true);
    local_preserve_previous_timing_ = node->declare_parameter("manager/local_preserve_previous_timing", true);
    local_adaptive_start_enabled_ = node->declare_parameter("manager/local_adaptive_start_enabled", true);
    local_max_knot_interval_ = node->declare_parameter("manager/local_max_knot_interval", 0.65);
    local_endpoint_tolerance_ = node->declare_parameter("manager/local_endpoint_tolerance", 0.25);
    local_validation_budget_ms_ = node->declare_parameter("manager/local_validation_budget_ms", 30.0);
    local_qp_budget_ms_ = node->declare_parameter("manager/local_qp_budget_ms", 20.0);
    local_max_spans_ = node->declare_parameter("manager/local_max_spans", 128);
    local_qp_iterations_ = node->declare_parameter("manager/local_qp_iterations", 2000);
    if (!std::isfinite(local_max_knot_interval_) || local_max_knot_interval_ < 0.05 ||
        !std::isfinite(local_endpoint_tolerance_) || local_endpoint_tolerance_ <= 0.0 ||
        !std::isfinite(local_validation_budget_ms_) || local_validation_budget_ms_ <= 0.0 ||
        local_validation_budget_ms_ > 100.0 || !std::isfinite(local_qp_budget_ms_) ||
        local_qp_budget_ms_ <= 0.0 || local_qp_budget_ms_ > 100.0 ||
        local_max_spans_ < 6 || local_max_spans_ > 256 || local_qp_iterations_ < 1 ||
        local_qp_iterations_ > 10000)
      throw std::invalid_argument("Invalid adaptive local planning parameters");
    local_refine_retime_retries_ = node->declare_parameter("manager/local_refine_retime_retries", 2);
    local_retime_mode_ = node->declare_parameter<std::string>("manager/local_retime_mode", "interior");
    local_feasibility_mode_ = node->declare_parameter<std::string>("manager/local_feasibility_mode", "exact_extrema");
    if (local_retime_mode_ != "interior" && local_retime_mode_ != "uniform")
      throw std::invalid_argument("manager/local_retime_mode must be interior or uniform");
    if (local_feasibility_mode_ != "exact_extrema" && local_feasibility_mode_ != "control_points")
      throw std::invalid_argument("manager/local_feasibility_mode must be exact_extrema or control_points");
    if (local_refine_retime_retries_ < 0 || local_refine_retime_retries_ > 5)
      throw std::invalid_argument("manager/local_refine_retime_retries must be in [0,5]");
    if (!std::isfinite(global_spline_sample_spacing_) || global_spline_sample_spacing_ <= 0.0 ||
        global_spline_max_samples_ < 7 || global_spline_max_samples_ > 256 ||
        !std::isfinite(global_spline_turn_weight_) || global_spline_turn_weight_ < 0.0 || global_spline_turn_weight_ > 10.0 ||
        global_spline_retime_retries_ < 0 || global_spline_retime_retries_ > 5 ||
        global_spline_budget_ms_ < 1 || global_spline_budget_ms_ > 3000)
      throw std::invalid_argument("Invalid global spline sampling, retiming or budget parameters");

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    // grid_map_->initMap(nh);
    grid_map_->initMap(node);

    bspline_optimizer_.reset(new BsplineOptimizer);
    // bspline_optimizer_->setParam(nh);
    bspline_optimizer_->setParam(node);
    bspline_optimizer_->setEnvironment(grid_map_, obj_predictor_);
    bspline_optimizer_->a_star_ = std::make_shared<AStar>(grid_map_);

    global_optimizer_ = std::make_unique<BsplineOptimizer>();
    global_optimizer_->setParam(node);

    visualization_ = vis;
  }

  bool EGOPlannerManager::checkLocalFeasibility(UniformBspline &spline, double &ratio,
      std::string *decision)
  {
    // The local pipeline constructs cubic splines. Validate the knot vector
    // before evaluating derivatives; fail closed on invalid numeric data.
    ratio = std::numeric_limits<double>::infinity();
    const auto invalid = [&](const char *why) {
      if (decision)
        *decision = std::string("selected feasibility=FAIL; ") + why;
      return false;
    };
    const auto q = spline.getControlPoint();
    const auto knots = spline.getKnot();
    const double vlim = pp_.max_vel_ * (1.0 + pp_.feasibility_tolerance_) + 1e-4;
    const double alim = pp_.max_acc_ * (1.0 + pp_.feasibility_tolerance_) + 1e-4;
    if (q.rows() != 3 || q.cols() < 4 || !q.allFinite() ||
        knots.size() != q.cols() + 4 || !knots.allFinite() ||
        !std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0 ||
        !std::isfinite(pp_.max_acc_) || pp_.max_acc_ <= 0.0 ||
        !std::isfinite(vlim) || vlim <= 0.0 || !std::isfinite(alim) || alim <= 0.0 ||
        !std::isfinite(spline.getInterval()) || spline.getInterval() <= 0.0)
      return invalid("invalid cubic spline or physical limits");
    const Eigen::VectorXd widths = knots.tail(knots.size()-1) - knots.head(knots.size()-1);
    if (!widths.allFinite() || widths.minCoeff() <= 0.0 ||
        !std::isfinite(spline.getTimeSum()) || spline.getTimeSum() <= 0.0)
      return invalid("invalid knot spans");

    auto velocity = spline.getDerivative();
    auto acceleration = velocity.getDerivative();
    if (!velocity.getControlPoint().allFinite() || !acceleration.getControlPoint().allFinite())
      return invalid("nonfinite derivative controls");

    double cp_ratio = 1.0;
    const bool cp_pass = spline.checkFeasibility(cp_ratio, false);
    if (cp_pass || local_feasibility_mode_ == "control_points")
    {
      ratio = cp_pass ? 1.0 : cp_ratio;
      if (decision)
        *decision = "mode=" + local_feasibility_mode_ +
            "; fast derivative-control-point test=" + (cp_pass ? "PASS" : "FAIL") +
            "; selected feasibility=" + (cp_pass ? "PASS" : "FAIL");
      return cp_pass;
    }

    // Only the conservative test failed. Compute exact component extrema
    // over every cubic position span using actual knot times. Acceleration
    // is linear, so its absolute maximum is attained at a span endpoint.
    // No sampling approximation and no change to the configured limits.
    Eigen::Vector3d vpeak = Eigen::Vector3d::Zero(), apeak = Eigen::Vector3d::Zero();
    Eigen::Vector3d v0 = velocity.evaluateDeBoor(knots(3));
    Eigen::Vector3d a0 = acceleration.evaluateDeBoor(knots(3));
    if (!v0.allFinite() || !a0.allFinite())
      return invalid("nonfinite initial derivatives");
    for (Eigen::Index i = 3; i < q.cols(); ++i)
    {
      const double dt = knots(i+1) - knots(i);
      const Eigen::Vector3d v1 = velocity.evaluateDeBoor(knots(i+1));
      const Eigen::Vector3d a1 = acceleration.evaluateDeBoor(knots(i+1));
      if (!v1.allFinite() || !a1.allFinite())
        return invalid("nonfinite span derivatives");
      for (int j = 0; j < 3; ++j)
      {
        const double peak = cubicSpanVelocityPeak(v0(j), v1(j), a0(j), a1(j), dt);
        if (!std::isfinite(peak))
          return invalid("nonfinite analytic velocity extremum");
        vpeak(j) = std::max(vpeak(j), peak);
        apeak(j) = std::max({apeak(j), std::abs(a0(j)), std::abs(a1(j))});
      }
      v0 = v1;
      a0 = a1;
    }
    const double vp = vpeak.maxCoeff(), ap = apeak.maxCoeff();
    const bool passed = vp <= vlim && ap <= alim;
    // Use actual violating extrema, not the conservative control polygon,
    // to choose the next retiming scale. Exact boundaries are rechecked
    // after each solve, so this ratio is a proposal, not a certificate.
    ratio = std::max({1.0, vp > vlim ? vp / pp_.max_vel_ : 1.0,
                      ap > alim ? std::sqrt(ap / pp_.max_acc_) : 1.0});
    if (decision)
    {
      std::ostringstream out;
      out << std::fixed << std::setprecision(6)
          << "mode=exact_extrema; control-point test=FAIL; analytic velocity |component| peaks XYZ=("
          << vpeak.transpose() << ") m/s; effective limit=" << vlim
          << "; analytic acceleration |component| peaks XYZ=(" << apeak.transpose()
          << ") m/s^2; effective limit=" << alim
          << "; selected feasibility=" << (passed ? "PASS (conservative false positive)" : "FAIL")
          << "; selected retiming ratio=" << ratio;
      *decision = out.str();
    }
    return passed;
  }

  std::string EGOPlannerManager::localFeasibilityDetails(UniformBspline &spline)
  {
    double ratio;
    std::string decision;
    checkLocalFeasibility(spline, ratio, &decision);
    if (!std::isfinite(ratio))
      return decision; // Do not evaluate invalid knots again for logging.
    // Preserve the existing numerical CP diagnostics, but explicitly label
    // them as bounds rather than the final decision in analytic mode.
    auto bounds = feasibilityDetails(spline, pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    const std::string label = "componentwise feasibility=";
    const auto index = bounds.find(label);
    if (index != std::string::npos)
      bounds.replace(index, label.size(), "control-point feasibility=");
    return bounds + "; " + decision;
  }

  bool EGOPlannerManager::sampleGridRoute(const Eigen::Vector3d &start, const Eigen::Vector3d &end,
                                          vector<Eigen::Vector3d> &samples)
  {
    auto &route = global_data_;
    const double begin = route.local_reference_start_;
    const double finish = route.local_reference_end_;
    if (!route.hasGridRoute() || finish <= begin || samples.size() < 2)
      return false;

    vector<Eigen::Vector3d> points{start};
    vector<double> arc{0.0}, times{begin};
    auto append = [&](const Eigen::Vector3d &point, double time) {
      const double distance = (point - points.back()).norm();
      if (distance > 1e-8)
      {
        points.push_back(point);
        times.push_back(time);
        arc.push_back(arc.back() + distance);
      }
    };
    if (route.hasSmoothReference())
    {
      const double speed = route.global_velocity_->getMaxControlPointNorm();
      const double count = std::ceil((finish - begin) * speed / (0.5 * grid_map_->getResolution()));
      if (!std::isfinite(count) || count > 8192)
        return false;
      const int steps = std::max(1, static_cast<int>(count));
      for (int i = 0; i <= steps; ++i)
        append(route.referencePosition(begin + (finish - begin) * i / steps),
               begin + (finish - begin) * i / steps);
    }
    else
    {
      const auto &positions = route.usesSimplifiedReference() ? route.simplified_route_ : route.raw_route_;
      const auto &waypoint_times = route.usesSimplifiedReference() ? route.simplified_times_ : route.raw_times_;
      for (size_t i = GlobalTrajData::routeEdge(waypoint_times, begin);
           i < waypoint_times.size() && waypoint_times[i] < finish; ++i)
        append(positions[i], waypoint_times[i]);
    }
    append(end, finish);
    if (points.size() < 2 || !std::isfinite(arc.back()))
      return false;

    // Preserve the original sample count and knot interval. The route
    // contributes positions only, with uniform spatial spacing.
    auto &mapping = route.local_knot_reference_times_;
    mapping.assign(samples.size(), begin);
    size_t edge = 1;
    for (size_t i = 1; i + 1 < samples.size(); ++i)
    {
      const double distance = arc.back() * i / (samples.size() - 1);
      while (edge + 1 < arc.size() && arc[edge] < distance)
        ++edge;
      const double u = (distance - arc[edge - 1]) / (arc[edge] - arc[edge - 1]);
      samples[i] = (1.0 - u) * points[edge - 1] + u * points[edge];
      mapping[i] = (1.0 - u) * times[edge - 1] + u * times[edge];
    }
    samples.front() = start;
    samples.back() = end;
    mapping.back() = finish;
    return true;
  }

  bool EGOPlannerManager::validateLocalCandidate(UniformBspline &spline,
      const Eigen::Vector3d &target, const char **reason)
  {
    double ratio;
    *reason = "kinematic limit";
    spline.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    if (!checkLocalFeasibility(spline, ratio)) return false;
    *reason = "local endpoint error";
    const Eigen::Vector3d endpoint=spline.evaluateDeBoorT(spline.getTimeSum());
    if (!endpoint.allFinite() || !target.allFinite() || (endpoint - target).norm() > local_endpoint_tolerance_)
      return false;
    *reason = "collision or validation timeout";
    if (grid_map_->searchCanceled()) return false;
    if (!grid_map_->useFreeSpaceOnly())
      return !bspline_optimizer_->trajectoryInCollision(spline);
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double,std::milli>(local_validation_budget_ms_));
    return validateGlobalSpline(*grid_map_, spline, 0.0, spline.getTimeSum(), deadline, reason);
  }

  int EGOPlannerManager::adaptiveSpans(double duration, int spans,
      const vector<Eigen::Vector3d> &d) const
  {
    if (!local_adaptive_knot_enabled_ || d.size()!=4 || !std::isfinite(duration)) return spans;
    double cap=local_max_knot_interval_;
    const double limit=pp_.max_vel_*(1.0+pp_.feasibility_tolerance_)+1e-4;
    for(int end=0;end<2;++end)
      for(int axis=0;axis<3;++axis) {
        const double a=std::abs(d[2+end](axis)), room=limit-std::abs(d[end](axis));
        if(a>1e-8 && room>0.0) cap=std::min(cap, 1.8*room/a);
      }
    const double desired=std::ceil(duration/std::max(0.05,cap));
    return std::max(spans,static_cast<int>(std::min<double>(local_max_spans_,desired)));
  }

  double EGOPlannerManager::localKnotInterval() const
  {
    return pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5;
  }

  bool EGOPlannerManager::canReuseLocalTrajectory(double elapsed)
  {
    if (local_data_.start_time_.nanoseconds() == 0)
      return false;

    const double duration = local_data_.duration_;
    const double next_sample = elapsed + (local_preserve_previous_timing_ ? local_data_.position_traj_.getInterval() : localKnotInterval());
    return std::isfinite(elapsed) && elapsed >= 0.0 &&
           std::isfinite(duration) && elapsed < duration &&
           next_sample > elapsed && next_sample < duration + 1e-3;
  }

  bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj, bool allow_global_reference, double knot_scale, bool hot_start, double previous_seed_elapsed)
  {
    bspline_optimizer_->setGlobalTrackingReference({});
    static int count = 0;
    printf("\033[47;30m\n[drone %d replan %d]==============================================\033[0m\n", pp_.drone_id, count++);

    if (grid_map_->searchCanceled())
      return false;
    local_planning_failure_ = "Could not build a usable initial local trajectory.";
    const auto note = [&](const std::string &detail) { local_diagnostics_.push_back(detail); };
    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      local_planning_failure_ = "Local target is within 0.20 m of the planning start.";
      cout << "Close to goal" << endl;
      continous_failures_count_++;
      return false;
    }

    const bool local_astar_seed = !allow_global_reference;
    const auto retryWithLocalAstar = [&]() {
      if (local_astar_seed || grid_map_->searchCanceled())
        return false;
      note("Retrying independently with a new local A* seed and global tracking disabled.");
      return reboundReplan(start_pt, start_vel, start_acc, local_target_pt, Eigen::Vector3d::Zero(),
                           true, false, false, knot_scale, hot_start);
    };

    bspline_optimizer_->setLocalTargetPt(local_target_pt);

    rclcpp::Time t_start = rclcpp::Clock().now();
    rclcpp::Duration t_init(0, 0), t_opt(0, 0), t_refine(0, 0);

    // STEP 1: INIT. Leave room for acceleration and velocity limits.
    double ts = localKnotInterval();
    if (local_adaptive_start_enabled_ && !hot_start)
      ts = std::min(ts, local_max_knot_interval_);
    note(std::string("[INIT] ") + (hot_start ? "HOT exact executing P/V/A" : "COLD exact measured P/V/A"));
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    bool polynomial_seed = false;
    if (local_astar_seed)
    {
      vector<Eigen::Vector3d> path;
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      if (!grid_map_->searchLocalPath(start_pt, local_target_pt, path, deadline) || path.size() < 2)
      {
        local_planning_failure_ = "Local A* could not connect the current start and local target.";
        note(local_planning_failure_);
        return false;
      }

      vector<double> arc{0.0};
      for (size_t i = 1; i < path.size(); ++i)
        arc.push_back(arc.back() + (path[i] - path[i - 1]).norm());
      const double length = arc.back();
      if (!std::isfinite(length) || length <= 0.0)
        return false;
      const int spans = static_cast<int>(std::clamp(std::ceil(length / pp_.ctrl_pt_dist),
                                                  6.0, static_cast<double>(local_max_spans_)));
      const double duration = 1.5 * length / pp_.max_vel_;
      ts = duration / spans;
      point_set.push_back(start_pt);
      size_t edge = 1;
      for (int i = 1; i < spans; ++i)
      {
        const double distance = length * i / spans;
        while (edge + 1 < arc.size() && arc[edge] <= distance)
          ++edge;
        const double fraction = (distance - arc[edge - 1]) / (arc[edge] - arc[edge - 1]);
        point_set.push_back(path[edge - 1] + fraction * (path[edge] - path[edge - 1]));
      }
      point_set.push_back(local_target_pt);
      start_end_derivatives = {start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero()};
      note("Local A* supplied an independent B-spline seed.");
    }
    else do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;
      polynomial_seed = false;

      // 这里如果正常进入if（通常为初次生成），则do部分只进行一次，即只清空一次点集；若进入else则有可能对异常情况重置flag_regenerate并再do一次
      if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
      {
        polynomial_seed = true;
        flag_first_call = false;
        flag_force_polynomial = false;
        // 用于存储生成的轨迹
        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        // 判断 速度的平方/加速度 是否大于dist，并决定如何计算时间
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist ? sqrt(dist / pp_.max_acc_) : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_.max_acc_;

        if (!flag_randomPolyTraj)
        // false生成一段单一的多项式轨迹，true生成一个包含随机插入点的轨迹
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
      }
      else // Initial path generated from previous trajectory.
      {

        const double t_cur = previous_seed_elapsed >= 0.0 ? previous_seed_elapsed :
            (rclcpp::Clock().now() - local_data_.start_time_).seconds();
        if (local_preserve_previous_timing_ && hot_start)
          ts = local_data_.position_traj_.getInterval();
        if (!canReuseLocalTrajectory(t_cur))
        {
          local_planning_failure_ = "Previous local spline expired or has insufficient samples.";
          return false;
        }

        vector<double> pseudo_arc_length{0.0};
        vector<Eigen::Vector3d> segment_point{local_data_.position_traj_.evaluateDeBoorT(t_cur)};
        const auto append_sample = [&](const Eigen::Vector3d &point) {
          pseudo_arc_length.push_back(pseudo_arc_length.back() + (point - segment_point.back()).norm());
          segment_point.push_back(point);
        };

        double t;
        for (t = t_cur + ts; t < local_data_.duration_ + 1e-3; t += ts)
          append_sample(local_data_.position_traj_.evaluateDeBoorT(t));
        t -= ts;

        if (segment_point.size() < 2 || !std::isfinite(pseudo_arc_length.back()))
          return false;

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (!std::isfinite(poly_time))
          return false;
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
            append_sample(gl_traj.evaluate(t));
        }

        if (!std::isfinite(pseudo_arc_length.back()) || pseudo_arc_length.back() <= 0.0)
          return false;

        if (local_preserve_previous_timing_ && hot_start && segment_point.size() >= 6 &&
            segment_point.size() < static_cast<size_t>(local_max_spans_))
        {
          point_set=segment_point;
          point_set.push_back(local_target_pt);
          note("[INIT] Previous trajectory timed samples retained; dt=" + std::to_string(ts));
        }
        else {
        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        do
        {
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          while (id + 1 < pseudo_arc_length.size() && sample_length <= pseudo_arc_length.back())
          {
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              point_set.push_back((sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          point_set.push_back(local_target_pt);
        } while (point_set.size() < 7); // If the start point is very close to end point, this will help
        }

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3) // The initial path is unnormally too long!
        {
          note("Previous-spline seed exceeds allowed sample count; regenerating polynomial seed.");
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    // 将轨迹变为B样条轨迹
    global_data_.local_knot_reference_times_.clear();
    const bool target_only = global_data_.usesFallbackReference();
    const bool use_global_seed = allow_global_reference && local_use_global_geometry_seed_ && !target_only;
    const bool route_seed = use_global_seed && polynomial_seed && sampleGridRoute(start_pt, local_target_pt, point_set);
    if (target_only)
      note("Global fallback supplies the local target only; using independent local initialization.");
    if (use_global_seed && polynomial_seed && !route_seed && global_data_.hasSmoothReference())
      note("Global reference subsection could not seed local spline; using original polynomial initialization.");
    if (flag_randomPolyTraj && polynomial_seed)
      note(route_seed ? "Random polynomial requested, but global geometry supplied the seed." :
                        "Using randomized polynomial initialization.");
    if (route_seed && local_preserve_global_timing_ && global_data_.hasSmoothReference())
    {
      const double begin=global_data_.local_reference_start_, end=global_data_.local_reference_end_;
      const double duration=end-begin;
      if (std::isfinite(duration) && duration>0.05 &&
          (global_data_.referencePosition(begin)-start_pt).norm()<local_endpoint_tolerance_ &&
          (global_data_.referencePosition(end)-local_target_pt).norm()<local_endpoint_tolerance_)
      {
        const int spans=adaptiveSpans(duration, std::max(6,static_cast<int>(point_set.size())-1),
                                     {start_vel,local_target_vel,start_acc,Eigen::Vector3d::Zero()});
        ts=duration/spans;
        point_set.clear();
        auto &mapping=global_data_.local_knot_reference_times_;
        mapping.clear();
        for(int i=0;i<=spans;++i) {
          const double t=begin+duration*i/spans;
          point_set.push_back(global_data_.referencePosition(t)); mapping.push_back(t);
        }
        point_set.front()=start_pt; point_set.back()=local_target_pt;
        start_end_derivatives[1]=local_target_vel;
        start_end_derivatives[3].setZero();
        note("[INIT] Timed global reference seed; dt="+std::to_string(ts)+"; spans="+std::to_string(spans));
      }
    }
    Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
    ts *= knot_scale;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
    if (ctrl_pts.rows() != 3 || ctrl_pts.cols() < 7 || !ctrl_pts.allFinite() ||
        !std::isfinite(ts) || ts <= 0.0)
    {
      local_planning_failure_ = "Invalid local B-spline parameterization.";
      return retryWithLocalAstar();
    }
    // QR parameterization is least squares. Impose exact start P,V,A
    // before rebound; L-BFGS excludes these three controls.
    start_end_derivatives[0] = start_vel;
    start_end_derivatives[2] = start_acc;
    fixBoundary(ctrl_pts, ts, start_pt, start_vel, start_acc, false);

    // Soft short-horizon forward displacement objective; not a minimum speed.
    Eigen::Vector3d forward=Eigen::Vector3d::Zero();
    if (local_astar_seed || target_only)
      forward = local_target_pt - start_pt;
    else if(global_data_.hasSmoothReference()) {
      // Spatial look-ahead: even a reference with a slow time profile should
      // not prescribe a near-zero progress target. Limit the look-ahead to
      // the current ordered local reference and use its chord at bends.
      const double begin=global_data_.local_reference_start_, end=global_data_.local_reference_end_;
      const double wanted=local_progress_fraction_*pp_.max_vel_*local_progress_horizon_;
      if(std::isfinite(begin) && std::isfinite(end) && end>begin && wanted>0) {
        const int steps=static_cast<int>(std::clamp(std::ceil((end-begin)/0.1),1.,512.));
        Eigen::Vector3d prev=global_data_.referencePosition(begin);
        double arc=0;
        for(int i=1;i<=steps;++i) {
          const Eigen::Vector3d next=global_data_.referencePosition(begin+(end-begin)*i/steps);
          const double length=(next-prev).norm();
          if(!std::isfinite(length)) {forward.setZero();break;}
          if(length>1e-8 && arc+length>=wanted) {
            forward=prev+((wanted-arc)/length)*(next-prev)-start_pt;break;
          }
          arc+=length;forward=next-start_pt;prev=next;
        }
      }
    }
    const double distance=forward.norm();
    const double progress_target=std::min({distance, (local_target_pt-start_pt).norm(),
        local_progress_fraction_*pp_.max_vel_*local_progress_horizon_});
    if(local_progress_cost_enabled_ && distance>1e-5 && std::isfinite(distance) && pp_.drone_id<=0) {
      bspline_optimizer_->setProgressReference(forward/distance,progress_target,local_progress_horizon_,local_progress_weight_);
      note("[PROGRESS] Soft forward target="+std::to_string(progress_target)+" m over "+std::to_string(local_progress_horizon_)+" s.");
    } else bspline_optimizer_->setProgressReference(Eigen::Vector3d::Zero(),0,local_progress_horizon_,0);
    const auto tracking_logger = rclcpp::get_logger("ego_planner.global_tracking");
    const char *tracking_reason = "disabled by configuration";
    vector<Eigen::Vector3d> tracking_reference;
    if (bspline_optimizer_->globalTrackingEnabled())
    {
      if (local_astar_seed)
        tracking_reason = "independent local A* retry";
      else if (target_only)
        tracking_reason = "global fallback supplies the local target only";
      else if (!global_data_.hasSmoothReference())
        tracking_reason = global_data_.hasGridRoute()
            ? (global_data_.usesSimplifiedReference() ? "simplified A* reference" : "raw A* reference")
            : "no validated global spline";
      else if (!global_data_.local_traj_.empty())
        tracking_reason = "active reference contains a local splice";
      else if (sampleTrackingReference(tracking_reference))
        tracking_reason = "validated active global spline";
      else
        tracking_reason = "spline subsection unavailable or blocked in the current map";
    }
    // Quality guide is independent of the tracking enable switch. Never
    // use a previous potentially looping timed seed as a directional guide.
    vector<Eigen::Vector3d> quality_guide;
    if(local_astar_seed || route_seed) quality_guide=point_set;
    else if(!target_only && !tracking_reference.empty()) quality_guide=tracking_reference;
    else if(!target_only && global_data_.hasSmoothReference() && global_data_.local_traj_.empty())
      sampleTrackingReference(quality_guide);
    const bool quality_directional=quality_guide.size()>=2;
    bspline_optimizer_->setGlobalTrackingReference(std::move(tracking_reference));
    RCLCPP_DEBUG(tracking_logger, "Global tracking %s (%s)",
        bspline_optimizer_->hasGlobalTrackingReference() ? "active" : "inactive", tracking_reason);

    if (bspline_optimizer_->globalTrackingEnabled() && !bspline_optimizer_->hasGlobalTrackingReference())
      note(std::string("Global tracking unavailable: ") + tracking_reason + "; optimizing without tracking.");
    UniformBspline pos;
    double rebound_collision = 0.0;
    while (true)
    {
      bspline_optimizer_->beginReplan(global_data_, ts);
      if (local_astar_seed)
        bspline_optimizer_->clearGuideReference();
      const auto segments = bspline_optimizer_->initControlPoints(ctrl_pts, true);
      // 计算时间差并更新时间
      auto now = rclcpp::Clock().now();
      t_init = now - t_start;
      t_start = now;

      /*** STEP 2: OPTIMIZE ***/
      bool flag_step_1_success = false;
      vector<vector<Eigen::Vector3d>> vis_trajs;

      if (pp_.use_distinctive_trajs)
      {
        // cout << "enter" << endl;
        std::vector<ControlPoints> trajs = bspline_optimizer_->distinctiveTrajs(segments);
        cout << "\033[1;33m"
             << "multi-trajs=" << trajs.size() << "\033[1;0m" << endl;

        double final_cost, min_cost = 999999.0;
        for (int i = trajs.size() - 1; i >= 0; i--)
        {
          if (bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts_temp, final_cost, trajs[i], ts))
          {

            cout << "traj " << trajs.size() - i << " success." << endl;

            flag_step_1_success = true;
            if (final_cost < min_cost)
            {
              min_cost = final_cost;
              rebound_collision = bspline_optimizer_->reboundCollisionCost();
              ctrl_pts = ctrl_pts_temp;
            }

            // visualization
            vis_trajs.emplace_back();
            for (int j = 0; j < ctrl_pts_temp.cols(); j++)
              vis_trajs.back().push_back(ctrl_pts_temp.col(j));
          }
          else
          {
            cout << "traj " << trajs.size() - i << " failed." << endl;
          }
        }

        t_opt = rclcpp::Clock().now() - t_start;

        visualization_->displayMultiInitPathList(vis_trajs, 0.2);
      }
      else
      {
        flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
        if (flag_step_1_success)
          rebound_collision = bspline_optimizer_->reboundCollisionCost();
        t_opt = rclcpp::Clock().now() - t_start;
        // static int vis_id = 0;
        visualization_->displayInitPathList(point_set, 0.2, 0);
      }

      if (grid_map_->searchCanceled())
        return false;
      cout << "plan_success=" << flag_step_1_success << endl;
      if (!flag_step_1_success)
      {
        const bool guide_failed = bspline_optimizer_->replanDiagnostics().local_failures > 0;
        const std::string failure = guide_failed ?
            "No clear way around an obstacle on the next segment. Trying another local path." :
            std::string("The next flight segment needs another attempt: ") + bspline_optimizer_->reboundFailureReason() + ".";
        const auto &d = bspline_optimizer_->replanDiagnostics();
        note(std::string("Rebound failed: ") + bspline_optimizer_->reboundFailureReason() +
             "; local A* attempts=" + std::to_string(d.local_attempts) +
             ", failures=" + std::to_string(d.local_failures) +
             ", reused guides=" + std::to_string(d.reuse_successes) + ".");
        local_planning_failure_ = failure;
        if (!local_astar_seed)
          return retryWithLocalAstar();
        continous_failures_count_++;
        return false;
      }

      t_start = rclcpp::Clock().now();

      pos = UniformBspline(ctrl_pts, 3, ts);
      pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

      /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
      // Note: Only adjust time in single drone mode. But we still allow drone_0 to adjust its time profile.
      if (pp_.drone_id <= 0)
      {

        double ratio;
        bool flag_step_2_success = true;
        int retime_attempt = 0;
        while (!checkLocalFeasibility(pos, ratio))
        {
          if (grid_map_->searchCanceled() || !std::isfinite(ratio) ||
              ratio <= 1.0 || retime_attempt >= local_refine_retime_retries_)
          {
            flag_step_2_success = false;
            note("[KINEMATICS] Local hard feasibility failed; retiming budget exhausted or invalid ratio.");
            break;
          }
          ++retime_attempt;
          note("[KINEMATICS] Local retiming attempt " + std::to_string(retime_attempt) + "/" +
               std::to_string(local_refine_retime_retries_) + "; checker ratio=" + std::to_string(ratio) +
               "; exact start boundary retained.");
          note("[KINEMATICS] Local before refinement: " +
               localFeasibilityDetails(pos));
          Eigen::MatrixXd optimal_control_points;
          flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, 1.02 * ratio, ts,
                                               optimal_control_points, start_pt, local_target_pt);
          if (!flag_step_2_success)
            break;
          pos = UniformBspline(optimal_control_points, 3, ts);
          pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
          note("[KINEMATICS] Local after refinement: " +
               localFeasibilityDetails(pos));
          if (checkLocalFeasibility(pos, ratio))
            note("Time reallocation, refinement and hard kinematic validation succeeded.");
        }

        if (!flag_step_2_success)
        {
          local_planning_failure_ = "Local refinement or hard kinematic validation failed.";
          note("Local candidate rejected; refinement or final hard feasibility check failed.");
          if (!local_astar_seed)
            return retryWithLocalAstar();
          printf("\033[34mThis refined trajectory hits obstacles. It doesn't matter if appeares occasionally. But if continously appearing, Increase parameter \"lambda_fitness\".\n\033[0m");
          continous_failures_count_++;
          return false;
        }
      }
      else
      {
        static bool print_once = true;
        if (print_once)
        {
          print_once = false;
          RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "IN SWARM MODE, REFINE DISABLED!");
        }
      }


      const char *candidate_reason="validation failed";
      if(!validateLocalCandidate(pos,local_target_pt,&candidate_reason)) {
        local_planning_failure_=std::string("Final local candidate rejected: ")+candidate_reason;
        note("[VALIDATION] "+local_planning_failure_);
        return retryWithLocalAstar();
      }
      break;
    }

    // Baseline-first policy: the normal rebound/retime/refit/QP pipeline
    // has already produced a validated candidate. The optional pass does
    // not add an acceptance gate, change timing, or overwrite that candidate
    // until the new controls pass the same safety checks.
    std::string quality_diagnostic;
    const bool single_vehicle=pp_.drone_id<=0 &&
      std::none_of(swarm_trajs_buf_.begin(),swarm_trajs_buf_.end(),
          [&](const auto &other){return other.drone_id>=0 && other.drone_id!=pp_.drone_id;});
    if(single_vehicle && !grid_map_->searchCanceled()) {
      bspline_optimizer_->improveTrajectoryQuality(pos,quality_guide,false,quality_directional,
          std::chrono::steady_clock::time_point::max(),
          [&](UniformBspline &candidate) {
            const char *why="validation failed";
            return validateLocalCandidate(candidate,local_target_pt,&why);
          },quality_diagnostic);
    } else {
      quality_diagnostic=bspline_optimizer_->describeTrajectoryQuality(pos,quality_guide,false,quality_directional);
      if(!quality_diagnostic.empty()) quality_diagnostic+="; KEEP_ORIGINAL (swarm/cancellation)";
    }
    if(!quality_diagnostic.empty()) {
      note("[QUALITY/LOCAL] "+quality_diagnostic);
      RCLCPP_INFO(rclcpp::get_logger("ego_planner.quality"),"%s",quality_diagnostic.c_str());
    }

    if (bspline_optimizer_->hasGlobalTrackingReference())
    {
      const Eigen::MatrixXd points = pos.getControlPoint();
      Eigen::MatrixXd gradient = Eigen::MatrixXd::Zero(3, points.cols());
      double cost;
      bspline_optimizer_->calcGlobalTrackingCost(points, cost, gradient);
      RCLCPP_DEBUG(tracking_logger, "Final global tracking cost %.6f", cost);
      bspline_optimizer_->setGlobalTrackingReference({});
    }

    // t_refine = ros::Time::now() - t_start;
    t_refine = rclcpp::Clock().now() - t_start;

    const auto &diagnostics = bspline_optimizer_->replanDiagnostics();
    const double duration = pos.getTimeSum();
    const Eigen::Vector3d displacement = pos.evaluateDeBoorT(std::min(1.0, duration)) -
                                         pos.evaluateDeBoorT(0.0);
    const char *seed_name = local_astar_seed ? "local A*" :
        route_seed ? "global spline geometry" : polynomial_seed ? "original polynomial" : "previous spline";
    RCLCPP_INFO(rclcpp::get_logger("ego_planner.seed"),
        "Seed=%s duration=%.3fs first_second=%.3fm local_astar=%u reused_guides=%u",
        seed_name,
        duration, displacement.norm(), diagnostics.local_attempts, diagnostics.reuse_successes);
    bspline_optimizer_->logCostBreakdown("local", pos, (t_init + t_opt + t_refine).seconds() * 1000.0, rebound_collision);
    // save planned results
    if (grid_map_->searchCanceled())
      return false;
    // Verify exact boundary and hard limits even after successful refinement.
    // The local optimizer's soft feasibility cost is not an acceptance test.
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    double final_ratio;
    if (!pos.getControlPoint().allFinite() || !checkLocalFeasibility(pos, final_ratio))
    {
      local_planning_failure_ = "Final local spline failed hard kinematic validation.";
      note("[KINEMATICS] Final local rejection: " +
           localFeasibilityDetails(pos));
      return retryWithLocalAstar();
    }
    note("[KINEMATICS] Final local validation: " + localFeasibilityDetails(pos));
    const Eigen::Vector3d actual_p = pos.evaluateDeBoorT(0.0);
    const Eigen::Vector3d actual_v = pos.getDerivative().evaluateDeBoorT(0.0);
    const Eigen::Vector3d actual_a = pos.getDerivative().getDerivative().evaluateDeBoorT(0.0);
    if (!actual_p.allFinite() || !actual_v.allFinite() || !actual_a.allFinite() ||
        (actual_p - start_pt).norm() > 1e-6 || (actual_v - start_vel).norm() > 1e-6 ||
        (actual_a - start_acc).norm() > 1e-6)
    {
      local_planning_failure_ = "Final local spline did not retain the exact start boundary.";
      note("[KINEMATICS] Final local P/V/A continuity check failed.");
      return retryWithLocalAstar();
    }
    // Intermediate waypoint proximity is not an acceptance constraint.
    if (diagnostics.local_attempts > 0 || diagnostics.local_failures > 0)
      note("Local collision guides: A* attempts=" + std::to_string(diagnostics.local_attempts) +
           ", failures=" + std::to_string(diagnostics.local_failures) +
           ", reused guides=" + std::to_string(diagnostics.reuse_successes) + ".");
    if (!local_diagnostics_.empty())
      note(std::string("Local optimization accepted; final seed=") +
           seed_name +
           "; duration=" + std::to_string(duration) + " s (before handoff/publication).");
    local_planning_failure_.clear();
    updateTrajInfo(pos, rclcpp::Clock().now());

    static double sum_time = 0;
    static int count_success = 0;

    sum_time += (t_init + t_opt + t_refine).seconds();

    count_success++;

    // cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << ",avg_time=" << sum_time / count_success << endl;
    cout << "total time:\033[42m" << (t_init + t_opt + t_refine).seconds() << "\033[0m,optimize:" << (t_init + t_opt).seconds() << ",refine:" << t_refine.seconds() << ",avg_time=" << sum_time / count_success << endl;

    // success. YoY
    continous_failures_count_ = 0;
    return true;
  }

  bool EGOPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), rclcpp::Clock().now());

    return true;
  }

  bool EGOPlannerManager::checkCollision(int drone_id)
  {
    // if (local_data_.start_time_.toSec() < 1e9) // It means my first planning has not started
    if (local_data_.start_time_.seconds() < 1e9)
      return false;

    // double my_traj_start_time = local_data_.start_time_.toSec();
    // double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.toSec();
    double my_traj_start_time = local_data_.start_time_.seconds();
    double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.seconds();

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + local_data_.duration_ * getCollisionCheckFraction(), other_traj_start_time + swarm_trajs_buf_[drone_id].duration_);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((local_data_.position_traj_.evaluateDeBoorT(t - my_traj_start_time) - swarm_trajs_buf_[drone_id].position_traj_.evaluateDeBoorT(t - other_traj_start_time)).norm() < bspline_optimizer_->getSwarmClearance())
      {
        return true;
      }
    }

    return false;
  }

  namespace
  {
  // Fix the three boundary control points of a uniform cubic spline.
  void fixBoundary(Eigen::MatrixXd &q, double dt, const Eigen::Vector3d &position,
                   const Eigen::Vector3d &velocity, const Eigen::Vector3d &acceleration, bool end)
  {
    const Eigen::Index center = end ? q.cols() - 2 : 1;
    const Eigen::Vector3d a = dt * dt * acceleration;
    q.col(center) = position - a / 6.0;
    q.col(center - 1) = position + a / 3.0 - dt * velocity;
    q.col(center + 1) = position + a / 3.0 + dt * velocity;
  }

  using Cubic = Eigen::Matrix<double, 3, 4>;
  // The convex hull of a cubic Bezier segment contains every curve point.
  // Subdivision tightens the hull at voxel boundaries and remains conservative.
  bool freeBezier(GridMap &map, const Cubic &curve, int depth,
                  std::chrono::steady_clock::time_point deadline, const char *&reason)
  {
    if (std::chrono::steady_clock::now() >= deadline)
    {
      reason = "validation timeout";
      return false;
    }
    const Eigen::Vector3d minimum = curve.rowwise().minCoeff();
    const Eigen::Vector3d maximum = curve.rowwise().maxCoeff();
    if (!minimum.allFinite() || !maximum.allFinite() ||
        !map.isInMap(minimum) || !map.isInMap(maximum))
    {
      reason = "curve bounds outside the map or non-finite";
      return false;
    }

    Eigen::Vector3i lo, hi;
    map.posToIndex(minimum, lo);
    map.posToIndex(maximum, hi);
    bool free = true;
    const char *blocked = nullptr;
    for (int x = lo.x(); x <= hi.x() && free; ++x)
      for (int y = lo.y(); y <= hi.y() && free; ++y)
        for (int z = lo.z(); z <= hi.z(); ++z)
        {
          Eigen::Vector3d center;
          map.indexToPos(Eigen::Vector3i(x, y, z), center);
          if (std::chrono::steady_clock::now() >= deadline)
          {
            reason = "validation timeout";
            return false;
          }
          if (!map.isKnownFreePosition(center))
          {
            blocked = map.getOccupancy(center) > 0 ? "curve intersects an occupied voxel" :
                map.isUnseen(center) ? "curve touches unknown space" : "curve intersects inflated clearance";
            free = false;
            break;
          }
        }
    if (free)
      return true;
    if (depth == 0 || lo == hi)
    {
      reason = blocked;
      return false;
    }

    const Eigen::Vector3d a = (curve.col(0) + curve.col(1)) / 2.0;
    const Eigen::Vector3d b = (curve.col(1) + curve.col(2)) / 2.0;
    const Eigen::Vector3d c = (curve.col(2) + curve.col(3)) / 2.0;
    const Eigen::Vector3d d = (a + b) / 2.0, e = (b + c) / 2.0, mid = (d + e) / 2.0;
    Cubic left, right;
    left << curve.col(0), a, d, mid;
    right << mid, e, c, curve.col(3);
    return freeBezier(map, left, depth - 1, deadline, reason) &&
           freeBezier(map, right, depth - 1, deadline, reason);
  }
  }

  void EGOPlannerManager::evaluateLocalCommand(LocalTrajData &trajectory, const rclcpp::Time &time,
                                                Eigen::Vector3d &position, Eigen::Vector3d &velocity,
                                                Eigen::Vector3d &acceleration)
  {
    const double elapsed = std::clamp((time - trajectory.start_time_).seconds(), 0.0, trajectory.duration_);
    position = trajectory.position_traj_.evaluateDeBoorT(elapsed);
    velocity.setZero();
    acceleration.setZero();
    if (elapsed < trajectory.duration_)
    {
      velocity = trajectory.velocity_traj_.evaluateDeBoorT(elapsed);
      acceleration = trajectory.acceleration_traj_.evaluateDeBoorT(elapsed);
    }
  }

  bool EGOPlannerManager::prepareWaypointHandoff(const LocalTrajData &previous)
  {
    auto old = previous;
    const auto handoff = rclcpp::Clock().now();
    Eigen::Vector3d position, velocity, acceleration;
    evaluateLocalCommand(old, handoff, position, velocity, acceleration);
    const double drift = (position - local_data_.start_pos_).norm();
    const auto boundaryDetails = [&] {
      std::ostringstream out;
      out << std::fixed << std::setprecision(6)
          << "[KINEMATICS] Handoff running command: P=(" << position.transpose()
          << ") m, V=(" << velocity.transpose() << ") m/s, A=("
          << acceleration.transpose() << ") m/s^2; candidate start drift="
          << drift << " m (limit=0.20 m)";
      return out.str();
    };
    if (drift > 0.20)
    {
      local_diagnostics_.push_back(boundaryDetails());
      local_planning_failure_ = "The running spline advanced too far during the handoff solve.";
      return false;
    }
    auto &candidate = local_data_.position_traj_;
    const double dt = candidate.getInterval();
    Eigen::MatrixXd controls = candidate.getControlPoint();
    fixBoundary(controls, dt, position, velocity, acceleration, false);
    UniformBspline spline(controls, 3, dt);
    spline.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(15);
    double ratio;
    const char *reason = "kinematic limit";
    const bool feasible = checkLocalFeasibility(spline, ratio);
    const bool validated = feasible &&
        validateGlobalSpline(*grid_map_, spline, 0.0, spline.getTimeSum(), deadline, &reason);
    // Format diagnostics after the existing time-bounded safety validation.
    local_diagnostics_.push_back(boundaryDetails());
    local_diagnostics_.push_back("[KINEMATICS] Handoff before boundary correction: " +
        localFeasibilityDetails(candidate));
    local_diagnostics_.push_back("[KINEMATICS] Handoff after boundary correction: " +
        localFeasibilityDetails(spline));
    if (!validated)
    {
      if (!feasible)
        local_diagnostics_.push_back("[KINEMATICS] Handoff rejected by velocity/acceleration check; checker retiming ratio=" +
                                     std::to_string(ratio) + "; collision validation not reached.");
      else
        local_diagnostics_.push_back(std::string("[HANDOFF] Kinematics passed; collision validation failed: ") + reason);
      local_planning_failure_ = std::string("Handoff spline failed validation: ") + reason;
      return false;
    }
    local_diagnostics_.push_back("[HANDOFF] Corrected spline passed kinematic and collision validation.");
    // Intermediate waypoint proximity is a mission observation, not a local
    // spline acceptance constraint. Keep the existing safety checks above.
    // Keep the ID allocated by reboundReplan and retain the sampled time origin.
    --local_data_.traj_id_;
    updateTrajInfo(spline, handoff);
    return true;
  }

  bool EGOPlannerManager::validateScheduledHandoff(LocalTrajData &previous,
      const rclcpp::Time &handoff, double validation_budget_ms)
  {
    auto &candidate = local_data_.position_traj_;
    Eigen::Vector3d p, v, a;
    evaluateLocalCommand(previous, handoff, p, v, a);
    const Eigen::Vector3d cp = candidate.evaluateDeBoorT(0.0);
    const Eigen::Vector3d cv = candidate.getDerivative().evaluateDeBoorT(0.0);
    const Eigen::Vector3d ca = candidate.getDerivative().getDerivative().evaluateDeBoorT(0.0);
    const double pe = (cp - p).norm(), ve = (cv - v).norm(), ae = (ca - a).norm();
    local_diagnostics_.push_back("[HANDOFF] Exact scheduled boundary errors: P=" +
        std::to_string(pe) + " m, V=" + std::to_string(ve) + " m/s, A=" +
        std::to_string(ae) + " m/s^2; no post-optimization control edits.");
    if (!std::isfinite(pe) || !std::isfinite(ve) || !std::isfinite(ae) ||
        pe > 1e-6 || ve > 1e-6 || ae > 1e-6)
    {
      local_planning_failure_ = "Scheduled handoff boundary continuity failed.";
      return false;
    }
    candidate.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    double ratio;
    if (!checkLocalFeasibility(candidate, ratio))
    {
      local_diagnostics_.push_back("[KINEMATICS] Scheduled candidate: " +
          localFeasibilityDetails(candidate));
      local_planning_failure_ = "Scheduled handoff failed hard kinematic validation.";
      return false;
    }
    const char *reason = "invalid collision interval";
    if (!validateHandoffWindow(local_data_, 0.0, local_data_.duration_, validation_budget_ms, &reason))
    {
      local_planning_failure_ = std::string("Scheduled handoff collision validation failed: ") + reason;
      return false;
    }
    local_data_.start_time_ = handoff;
    local_diagnostics_.push_back("[KINEMATICS] Scheduled candidate passed: " +
        localFeasibilityDetails(candidate));
    return true;
  }

  bool EGOPlannerManager::validateHandoffWindow(LocalTrajData &trajectory, double begin, double end,
      double budget_ms, const char **reason)
  {
    if (end <= begin)
      return true;
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double, std::milli>(budget_ms));
    return validateGlobalSpline(*grid_map_, trajectory.position_traj_, begin, end, deadline, reason);
  }

  bool EGOPlannerManager::validateGlobalSpline(GridMap &map, UniformBspline &spline, double begin, double end,
                                               std::chrono::steady_clock::time_point deadline, const char **rejection_reason)
  {
    const Eigen::MatrixXd q = spline.getControlPoint();
    const double dt = spline.getInterval();
    const char *reason = "invalid spline or validation interval";
    if (rejection_reason)
      *rejection_reason = reason;
    if (!q.allFinite() || !std::isfinite(dt) || dt <= 0.0 || !std::isfinite(begin) ||
        !std::isfinite(end) || begin < 0.0 || end <= begin || end > spline.getTimeSum() + 1e-8)
      return false;
    for (Eigen::Index i = 0; i + 3 < q.cols(); ++i)
    {
      if ((i + 1) * dt < begin || i * dt > end)
        continue;
      const auto a = q.col(i), b = q.col(i + 1), c = q.col(i + 2), d = q.col(i + 3);
      Cubic curve;
      curve << (a + 4 * b + c) / 6.0, (2 * b + c) / 3.0,
               (b + 2 * c) / 3.0, (b + 4 * c + d) / 6.0;
      if (!freeBezier(map, curve, 12, deadline, reason))
      {
        if (rejection_reason)
          *rejection_reason = reason;
        return false;
      }
    }
    return q.cols() >= 4;
  }

  bool EGOPlannerManager::sampleTrackingReference(vector<Eigen::Vector3d> &points)
  {
    auto &route = global_data_;
    const double begin = route.local_reference_start_, end = route.local_reference_end_;
    const double speed = route.global_velocity_->getMaxControlPointNorm();
    const double count = std::ceil((end - begin) * speed / (0.5 * grid_map_->getResolution()));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(5);
    if (!std::isfinite(count) || count > 8192 ||
        !validateGlobalSpline(*grid_map_, *route.global_spline_, begin, end, deadline))
      return false;
    const int samples = std::max(1, static_cast<int>(count));
    for (int i = 0; i <= samples; ++i)
      points.push_back(route.referencePosition(begin + (end - begin) * i / samples));
    return true;
  }

  bool EGOPlannerManager::optimizeGlobalSpline(GridMap &map, GlobalTrajData &route, const vector<Eigen::Vector3d> &points,
                                               const vector<Eigen::Vector3d> &derivatives, GlobalTrajData::SplineFit fit,
                                               std::chrono::steady_clock::time_point deadline, std::string &failure)
  {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    const bool adaptive = global_spline_adaptive_enabled_;
    const bool dense_seed = fit == GlobalTrajData::SplineFit::AdaptiveFallback;
    const auto logger = rclcpp::get_logger("ego_planner.global_spline");
    const auto reject = [&](const char *reason) {
      failure = reason;
      RCLCPP_WARN(logger, "Global spline candidate rejected: %s (%.3f ms)",
                  reason, std::chrono::duration<double, std::milli>(Clock::now() - start).count());
      return false;
    };
    vector<double> arc{0.0};
    for (size_t i = 1; i < points.size(); ++i)
    {
      if (Clock::now() >= deadline)
        return reject("budget expired while measuring route");
      arc.push_back(arc.back() + (points[i] - points[i - 1]).norm());
    }
    const double nominal_spacing = adaptive ? global_spline_sample_spacing_ : pp_.ctrl_pt_dist;
    const double spacing = dense_seed ? 0.5 * nominal_spacing : nominal_spacing;
    const double count = std::ceil(arc.back() / spacing) + 1.0;
    if (!std::isfinite(count) || arc.back() <= 0.0 || spacing <= 0.0 || pp_.max_vel_ <= 0.0)
      return reject("invalid route length or sampling parameters");
    if (!adaptive && count > 64)
    {
      RCLCPP_WARN(logger, "Legacy sample cap exceeded: %.3f m requires %.0f samples, limit=64", arc.back(), count);
      return reject("legacy sample cap");
    }

    const int cap = adaptive ? global_spline_max_samples_ : 64;
    const int samples = static_cast<int>(std::clamp(count, 7.0, static_cast<double>(cap)));
    vector<double> sample_arc = arc;
    vector<double> density_arc = arc;
    const double turn_weight = dense_seed ? std::max(1.0, global_spline_turn_weight_) :
                                           global_spline_turn_weight_;
    const bool weighted = adaptive && turn_weight > 0.0;
    if (weighted)
    {
      // Add density only within two nominal spacings of each bend. Preserve
      // the total sample budget and spread the remaining samples along straights.
      const double bend_range = 2.0 * spacing;
      vector<double> turns(points.size(), 0.0);
      for (size_t i = 1; i + 1 < points.size(); ++i)
      {
        const double incoming = arc[i] - arc[i - 1], outgoing = arc[i + 1] - arc[i];
        if (incoming > 1e-8 && outgoing > 1e-8)
        {
          const double cosine = (points[i] - points[i - 1]).dot(points[i + 1] - points[i]) /
              (incoming * outgoing);
          const double clearance = map.cappedObstacleClearance(points[i]);
          const double proximity = dense_seed && std::isfinite(clearance) && clearance < 2.0 * nominal_spacing
              ? 2.0 : 1.0;
          turns[i] = proximity * turn_weight * std::sqrt(0.5 * (1.0 - std::clamp(cosine, -1.0, 1.0)));
        }
      }
      sample_arc.assign(1, 0.0);
      density_arc.assign(1, 0.0);
      for (size_t i = 1; i < points.size(); ++i)
      {
        if (Clock::now() >= deadline)
          return reject("budget expired while distributing seed samples");
        const double length = arc[i] - arc[i - 1];
        if (length <= 0.0)
          continue;
        const double near_start = std::min(bend_range, length);
        const double near_end = length - near_start;
        std::array<double, 3> cuts{near_start, near_end, length};
        std::sort(cuts.begin(), cuts.end());
        double previous = 0.0;
        for (double end : cuts)
        {
          if (end <= previous)
            continue;
          const double middle = (previous + end) / 2.0;
          const double density = 1.0 + (middle < bend_range ? turns[i - 1] : 0.0) +
              (length - middle < bend_range ? turns[i] : 0.0);
          sample_arc.push_back(arc[i - 1] + end);
          density_arc.push_back(density_arc.back() + (end - previous) * density);
          previous = end;
        }
      }
    }

    vector<Eigen::Vector3d> sampled{points.front()};
    size_t density_edge = 1, edge = 1;
    for (int i = 1; i < samples - 1; ++i)
    {
      const double measure = density_arc.back() * i / (samples - 1);
      while (density_edge + 1 < density_arc.size() && density_arc[density_edge] < measure)
        ++density_edge;
      const double fraction = (measure - density_arc[density_edge - 1]) /
          (density_arc[density_edge] - density_arc[density_edge - 1]);
      const double distance = weighted ? sample_arc[density_edge - 1] +
          fraction * (sample_arc[density_edge] - sample_arc[density_edge - 1]) : measure;
      while (edge + 1 < arc.size() && arc[edge] < distance)
        ++edge;
      const double u = (distance - arc[edge - 1]) / (arc[edge] - arc[edge - 1]);
      sampled.push_back(points[edge - 1] + u * (points[edge] - points[edge - 1]));
    }
    sampled.push_back(points.back());
    RCLCPP_INFO(logger, "Global spline seed: route=%.3fm samples=%d requested=%.0f cap=%d adaptive=%d dense=%d",
                arc.back(), samples, count, cap, adaptive, dense_seed);
    if (Clock::now() >= deadline)
      return reject("budget expired before parameterization");
    double dt = 1.5 * arc.back() / ((samples - 1) * pp_.max_vel_);
    Eigen::MatrixXd q;
    UniformBspline::parameterizeToBspline(dt, sampled, derivatives, q);
    fixBoundary(q, dt, points.front(), derivatives[0], derivatives[2], false);
    fixBoundary(q, dt, points.back(), derivatives[1], derivatives[3], true);

    route.local_reference_start_ = 0.0;
    route.local_reference_end_ = route.global_duration_;
    global_optimizer_->setGlobalBudget(deadline);
    global_optimizer_->setLocalTargetPt(points.back());
    global_optimizer_->beginReplan(route, dt);
    global_optimizer_->initControlPoints(q, true);
    const bool optimized = Clock::now() < deadline && global_optimizer_->BsplineOptimizeTrajRebound(q, dt);
    global_optimizer_->clearGuideReference();
    if (!optimized)
      return reject(Clock::now() >= deadline ? "budget expired during rebound" : global_optimizer_->reboundFailureReason());
    const double rebound_collision = global_optimizer_->reboundCollisionCost();

    UniformBspline spline(q, 3, dt);
    spline.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    double ratio;
    int retimes = 0;
    const int max_retimes = 1 + (adaptive ? global_spline_retime_retries_ : 0);
    while (!spline.checkFeasibility(ratio, false))
    {
      global_diagnostics_.push_back("[KINEMATICS] Global candidate retiming " +
          std::to_string(retimes) + "/" + std::to_string(max_retimes) +
          " (checker ratio=" + std::to_string(ratio) + "): " +
          feasibilityDetails(spline, pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_));
      if (Clock::now() >= deadline)
        return reject("budget expired while retiming the global spline");
      if (!std::isfinite(ratio) || ratio <= 1.0)
        return reject("invalid velocity or acceleration ratio for global retiming");
      if (retimes == max_retimes)
        return reject("velocity or acceleration limit still exceeded after global retiming");

      const double scale = 1.02 * ratio;
      dt *= scale;
      // Uniform time stretching preserves the spatial curve. Only the boundary
      // control points can change to retain a nonzero measured start derivative.
      if (!derivatives[0].isZero(0.0) || !derivatives[2].isZero(0.0))
        fixBoundary(q, dt, points.front(), derivatives[0], derivatives[2], false);
      if (!derivatives[1].isZero(0.0) || !derivatives[3].isZero(0.0))
        fixBoundary(q, dt, points.back(), derivatives[1], derivatives[3], true);
      spline = UniformBspline(q, 3, dt);
      spline.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
      RCLCPP_INFO(logger, "Global retiming %d/%d: scale=%.3f duration=%.3fs",
                  ++retimes, max_retimes, scale, spline.getTimeSum());
    }

    if (retimes > 0)
      global_diagnostics_.push_back("[KINEMATICS] Global after retiming: " +
          feasibilityDetails(spline, pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_));
    const char *reason = nullptr;
    if (!validateGlobalSpline(map, spline, 0.0, spline.getTimeSum(), deadline, &reason))
      return reject(reason);
    // Retain the already valid primary/adaptive global spline on every
    // quality failure. Leave time for original waypoint bookkeeping.
    std::string quality_diagnostic;
    global_optimizer_->improveTrajectoryQuality(spline,points,true,true,
        deadline-std::chrono::milliseconds(10),
        [&](UniformBspline &candidate) {
          candidate.setPhysicalLimits(pp_.max_vel_,pp_.max_acc_,pp_.feasibility_tolerance_);
          double candidate_ratio;
          const char *why="quality validation failed";
          return candidate.checkFeasibility(candidate_ratio,false) &&
              validateGlobalSpline(map,candidate,0.,candidate.getTimeSum(),deadline-std::chrono::milliseconds(5),&why) &&
              (!route.via_waypoint_ || closestWaypointTime(candidate,*route.via_waypoint_).has_value());
        },quality_diagnostic);
    if(!quality_diagnostic.empty()) {
      global_diagnostics_.push_back("[QUALITY/GLOBAL] "+quality_diagnostic);
      RCLCPP_INFO(logger,"[QUALITY/GLOBAL] %s",quality_diagnostic.c_str());
    }
    if (route.via_waypoint_)
    {
      // A safe reference may cut a corner. Retain the closest reference
      // time for odometry-based missed-waypoint detection, without a radius gate.
      const auto closest = closestWaypointTime(spline, *route.via_waypoint_);
      if (!closest)
        return reject("invalid spline samples for waypoint progress");
      route.via_time_ = *closest;
    }
    route.setGlobalSpline(spline, fit);
    global_optimizer_->logCostBreakdown("global", spline,
        std::chrono::duration<double, std::milli>(Clock::now() - start).count(), rebound_collision);
    return true;
  }

  bool EGOPlannerManager::fitSegmentSpline(GridMap &map, GlobalTrajData &route,
                                           const vector<Eigen::Vector3d> &points,
                                           const vector<double> &point_times,
                                           std::chrono::steady_clock::time_point deadline, std::string &failure)
  {
    const double step = std::max(map.getResolution(), global_spline_sample_spacing_);
    const double dt = 1.02 * std::max(step / pp_.max_vel_, std::sqrt(step / pp_.max_acc_));
    if (points.size() < 2 || point_times.size() != points.size() ||
        !std::isfinite(dt) || dt <= 0.0 || pp_.max_vel_ <= 0.0 || pp_.max_acc_ <= 0.0)
    {
      failure = "invalid route or dynamic limits for the conservative global spline";
      return false;
    }

    vector<Eigen::Vector3d> controls(3, points.front());
    vector<double> waypoint_times{0.0};
    for (size_t i = 1; i < points.size(); ++i)
    {
      const Eigen::Vector3d delta = points[i] - points[i - 1];
      const double subdivisions = std::max(1.0, std::ceil(delta.norm() / step));
      if (!delta.allFinite() || !std::isfinite(subdivisions) ||
          subdivisions > std::numeric_limits<int>::max() ||
          !(point_times[i] > point_times[i - 1]))
      {
        failure = "invalid segment length for the conservative global spline";
        return false;
      }

      const int pieces = static_cast<int>(subdivisions);
      for (int j = 1; j < pieces; ++j)
      {
        if ((j & 63) == 0 && std::chrono::steady_clock::now() >= deadline)
        {
          failure = "budget expired while building the conservative global spline";
          return false;
        }
        controls.push_back(points[i - 1] + (static_cast<double>(j) / pieces) * delta);
      }
      // Each cubic span lies on one A* edge. Three equal control points
      // give zero velocity and acceleration where two edges meet.
      controls.insert(controls.end(), 3, points[i]);
      waypoint_times.push_back((controls.size() - 3) * dt);
      if (std::chrono::steady_clock::now() >= deadline)
      {
        failure = "budget expired while building the conservative global spline";
        return false;
      }
    }
    Eigen::MatrixXd q(3, controls.size());
    for (size_t i = 0; i < controls.size(); ++i)
      q.col(i) = controls[i];

    UniformBspline spline(q, 3, dt);
    spline.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    double ratio;
    if (!spline.checkFeasibility(ratio, false))
    {
      global_diagnostics_.push_back("[KINEMATICS] Conservative global candidate: " +
          feasibilityDetails(spline, pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_));
      failure = "conservative global spline exceeded a dynamic limit";
      return false;
    }

    const char *reason = nullptr;
    const double duration = spline.getTimeSum();
    if (!validateGlobalSpline(map, spline, 0.0, duration, deadline, &reason))
    {
      failure = std::string("conservative global spline: ") + (reason ? reason : "failed validation");
      return false;
    }

    // Retain the raw A* guide's correspondence with the fallback bends.
    // Copy the chosen guide times before rewriting either vector.
    const auto original_times = point_times;
    for (auto *times : {&route.raw_times_, &route.simplified_times_})
    {
      size_t edge = 1;
      for (double &stamp : *times)
      {
        while (edge + 1 < original_times.size() && original_times[edge] < stamp)
          ++edge;
        const double fraction = (stamp - original_times[edge - 1]) /
                                (original_times[edge] - original_times[edge - 1]);
        stamp = waypoint_times[edge - 1] + std::clamp(fraction, 0.0, 1.0) *
                (waypoint_times[edge] - waypoint_times[edge - 1]);
      }
    }
    route.global_duration_ = duration;
    if (route.via_waypoint_)
    {
      const auto closest = closestWaypointTime(spline, *route.via_waypoint_);
      if (!closest)
      {
        failure = "invalid fallback spline samples for waypoint progress";
        return false;
      }
      route.via_time_ = *closest;
    }
    // Conservative fallback intentionally stops at edge junctions. Report
    // its quality but preserve its collision-safe edge construction.
    const std::string quality_diagnostic=global_optimizer_->describeTrajectoryQuality(spline,points,true,true);
    if(!quality_diagnostic.empty())
      global_diagnostics_.push_back("[QUALITY/GLOBAL/FALLBACK] "+quality_diagnostic+"; intentional edge-junction stops retained");
    route.setGlobalSpline(spline, GlobalTrajData::SplineFit::ConservativeFallback);
    RCLCPP_INFO(rclcpp::get_logger("ego_planner.global_spline"),
                "Conservative global B-spline accepted: edges=%zu controls=%zu duration=%.3fs",
                points.size() - 1, controls.size(), duration);
    return true;
  }

  bool EGOPlannerManager::fitGlobalSeeds(GridMap &map, GlobalTrajData &route,
                                         const vector<Eigen::Vector3d> &seed, const vector<double> &seed_times,
                                         const vector<Eigen::Vector3d> &derivatives, std::string &failure)
  {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    const auto budget = std::chrono::milliseconds(global_spline_budget_ms_);
    const auto deadline = start + budget;
    const auto fallback_reserve = std::min(std::chrono::milliseconds(50), budget / 5);
    const auto &raw = route.hasGridRoute() ? route.raw_route_ : seed;
    const bool different_seed = &raw != &seed;
    const bool retry = global_spline_adaptive_enabled_;
    const auto optimization_deadline = deadline - fallback_reserve;
    const auto first_deadline = retry ? std::min(optimization_deadline, start + budget / 2) :
                                        optimization_deadline;
    const auto note = [&](const std::string &detail) { global_diagnostics_.push_back(detail); };
    if (optimizeGlobalSpline(map, route, seed, derivatives, GlobalTrajData::SplineFit::Primary, first_deadline, failure))
    {
      note("Primary optimized global B-spline accepted on planning snapshot.");
      return true;
    }
    note("Primary global B-spline failed: " + failure);
    if (retry && Clock::now() < optimization_deadline)
    {
      note("Fallback G1: adaptive optimization on raw route.");
      if (optimizeGlobalSpline(map, route, raw, derivatives, GlobalTrajData::SplineFit::AdaptiveFallback,
                               optimization_deadline, failure))
      {
        note("Fallback G1 succeeded: adaptive global B-spline.");
        return true;
      }
      note("Fallback G1 failed: " + failure);
    }
    else
      note(retry ? "Fallback G1 skipped: optimization budget exhausted." : "Fallback G1 disabled by configuration.");

    const std::string optimization_failure = failure;
    if (Clock::now() < deadline)
    {
      note("Fallback G2: conservative cubic B-spline on selected seed.");
      if (fitSegmentSpline(map, route, seed, seed_times, deadline, failure))
      {
        note("Fallback G2 succeeded: conservative cubic global B-spline.");
        return true;
      }
      note("Fallback G2 failed: " + failure);
      if (different_seed && Clock::now() < deadline)
      {
        note("Fallback G3: conservative cubic B-spline on raw A* route.");
        if (fitSegmentSpline(map, route, raw, route.raw_times_, deadline, failure))
        {
          note("Fallback G3 succeeded: raw-route conservative cubic B-spline.");
          return true;
        }
        note("Fallback G3 failed: " + failure);
      }
    }

    if (Clock::now() >= deadline)
      failure = "global spline budget expired before a fallback passed validation";
    if (failure != optimization_failure)
      failure = optimization_failure + "; " + failure;
    return false;
  }

  bool EGOPlannerManager::fitGlobalRoute(GridMap &map, GlobalTrajData &route,
                                        const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
                                       const vector<Eigen::Vector3d> &waypoints,
                                       const vector<Eigen::Vector3d> &raw_route, std::string &failure,
                                       const std::optional<Eigen::Vector3d> &via)
  {
    if (waypoints.empty() || raw_route.size() < 2)
      return false;

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    total_len += (start_pos - waypoints[0]).norm();
    for (size_t i = 0; i < waypoints.size() - 1; i++)
    {
      total_len += (waypoints[i + 1] - waypoints[i]).norm();
    }

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    vector<size_t> waypoint_indices;
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      waypoint_indices.push_back(inter_points.size());
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    waypoint_indices.push_back(inter_points.size());
    inter_points.push_back(points.back());

    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    if (!time.allFinite() || (time.array() <= 1e-6).any())
      return false;

    // Shortcut points are an ordered subsequence of the raw lattice route.
    // Map each raw arc to the corresponding waypoint times for guide reuse.
    vector<double> raw_times(raw_route.size(), 0.0), simplified_times{0.0};
    size_t raw_begin = 0;
    double from = 0.0;
    for (size_t wp = 1; wp < points.size(); ++wp)
    {
      size_t raw_end = raw_begin + 1;
      double arc = 0.0;
      for (; raw_end < raw_route.size(); ++raw_end)
      {
        arc += (raw_route[raw_end] - raw_route[raw_end - 1]).norm();
        raw_times[raw_end] = arc;
        if ((raw_route[raw_end] - points[wp]).squaredNorm() < 1e-12)
          break;
      }
      if (raw_end == raw_route.size() || arc <= 0.0)
        return false;
      const double duration = time.segment(waypoint_indices[wp - 1],
          waypoint_indices[wp] - waypoint_indices[wp - 1]).sum();
      for (size_t i = raw_begin + 1; i <= raw_end; ++i)
        raw_times[i] = from + raw_times[i] / arc * duration;
      from += duration;
      simplified_times.push_back(from);
      raw_begin = raw_end;
    }
    if (raw_begin + 1 != raw_route.size())
      return false;

    Eigen::Vector3i start_voxel;
    map.posToIndex(start_pos, start_voxel);
    const double resolution = map.getResolution();
    const Eigen::Vector3d origin = map.getOrigin();
    const auto segment_clear = [&](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
      if (!std::isfinite(map.segmentCost(a, b, true, &start_voxel)))
        return false;

      // A segment can cross a voxel corner between the cost samples. Check
      // one point in every interval bounded by an actual voxel-plane crossing.
      const Eigen::Vector3d start = (a - origin) / resolution;
      const Eigen::Vector3d end = (b - origin) / resolution;
      vector<double> crossings{0.0, 1.0};
      for (int axis = 0; axis < 3; ++axis)
      {
        const double lower = std::min(start[axis], end[axis]);
        const double upper = std::max(start[axis], end[axis]);
        for (double plane = std::floor(lower) + 1.0; plane < upper; ++plane)
          crossings.push_back((plane - start[axis]) / (end[axis] - start[axis]));
      }
      std::sort(crossings.begin(), crossings.end());
      for (size_t j = 1; j < crossings.size(); ++j)
      {
        if (crossings[j] - crossings[j - 1] < 1e-10)
          continue;
        const Eigen::Vector3d point = a + (b - a) * (0.5 * (crossings[j - 1] + crossings[j]));
        Eigen::Vector3i voxel;
        map.posToIndex(point, voxel);
        if (voxel != start_voxel && !map.isKnownFreePosition(point))
          return false;
      }
      return true;
    };
    bool simplified_clear = false;
    {
      // Keep the original shortcut endpoints. If a shortcut grazes a
      // blocked voxel, retry shorter edges on just that raw subsection.
      vector<Eigen::Vector3d> checked{raw_route.front()};
      vector<double> checked_times{0.0};
      size_t first = 0;
      bool shortcut_valid = true;
      for (size_t wp = 1; wp < points.size() && shortcut_valid; ++wp)
      {
        size_t last = first + 1;
        while (last < raw_route.size() && (raw_route[last] - points[wp]).squaredNorm() >= 1e-12)
          ++last;
        if (last == raw_route.size())
          return false;
        while (first < last)
        {
          size_t next = last;
          while (next > first && !segment_clear(raw_route[first], raw_route[next]))
            --next;
          if (next == first)
          {
            shortcut_valid = false;
            break;
          }
          checked.push_back(raw_route[next]);
          checked_times.push_back(raw_times[next]);
          first = next;
        }
      }
      simplified_clear = shortcut_valid && checked.size() < raw_route.size();
      if (simplified_clear)
      {
        points = std::move(checked);
        simplified_times = std::move(checked_times);
      }
    }
    route.resetReference(from, rclcpp::Clock().now());
    route.via_waypoint_ = via;
    route.raw_route_ = raw_route;
    route.simplified_route_ = std::move(points);
    raw_times.back() = from;
    route.raw_times_ = std::move(raw_times);
    if (simplified_clear)
    {
      simplified_times.back() = from;
      route.simplified_times_ = std::move(simplified_times);
    }
    route.progress_position_ = start_pos;
    global_diagnostics_.push_back(simplified_clear ?
        "Selected validated simplified A* geometry for global fitting." :
        "Using raw A* geometry; no shorter validated seed available.");
    const auto &seed = simplified_clear ? route.simplified_route_ : route.raw_route_;
    const auto &seed_times = simplified_clear ? route.simplified_times_ : route.raw_times_;
    return fitGlobalSeeds(map, route, seed, seed_times,
        {start_vel, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}, failure);
  }

  std::optional<GlobalTrajData> EGOPlannerManager::buildGlobalReference(
      const GridMap::Ptr &map, SwarmTrajData swarm,
      const Eigen::Vector3d &start, const Eigen::Vector3d &velocity,
      const Eigen::Vector3d &goal, bool exact, bool use_astar, std::string &failure,
      const std::function<void()> &on_fit, const std::optional<Eigen::Vector3d> &via)
  {
    global_diagnostics_.clear();
    GlobalTrajData route;
    auto &optimizer = *global_optimizer_;
    optimizer.setEnvironment(map);
    optimizer.a_star_ = std::make_shared<AStar>(map);
    optimizer.setSwarmTrajs(&swarm);

    bool fitted = false;
    if ((use_astar && map->useFreeSpaceOnly()) || via)
    {
      vector<Eigen::Vector3d> path, raw;
      bool reached = map->searchFreePath(start, via ? *via : goal, path, via.has_value() || exact,
          std::chrono::steady_clock::time_point::max(), nullptr, &raw);
      global_diagnostics_.push_back(std::string("A* ") + (via ? "inbound leg (current -> intermediate)" : "current -> destination") +
          (reached ? " reached requested endpoint" : " did not reach requested endpoint") +
          "; path points=" + std::to_string(path.size()) + ", raw points=" + std::to_string(raw.size()) + ".");
      if (via && reached)
      {
        vector<Eigen::Vector3d> onward, raw_onward;
        reached = map->searchFreePath(*via, goal, onward, true,
            std::chrono::steady_clock::time_point::max(), nullptr, &raw_onward);
        global_diagnostics_.push_back(std::string("A* outbound leg (intermediate -> destination): ") +
            (reached ? "reached endpoint" : "failed to reach endpoint") +
            "; path points=" + std::to_string(onward.size()) + ", raw points=" + std::to_string(raw_onward.size()) + ".");
        if (reached && onward.size() >= 2 && raw_onward.size() >= 2)
        {
          // Keep the old waypoint as the common endpoint of the two A* legs.
          path.insert(path.end(), onward.begin() + 1, onward.end());
          raw.insert(raw.end(), raw_onward.begin() + 1, raw_onward.end());
        }
        else
          reached = false;
      }
      if (path.size() >= 2 && (reached || (!via && !exact && (path.back() - start).norm() >= 0.5)))
      {
        const vector<Eigen::Vector3d> waypoints(path.begin() + 1, path.end());
        failure = "A* route could not be prepared for spline fitting";
        on_fit();
        fitted = fitGlobalRoute(*map, route, start, velocity, waypoints, raw, failure, via);
      }
      else
      {
        failure = "no connected A* route through known free space";
        RCLCPP_WARN(rclcpp::get_logger("ego_planner.global_spline"), "%s", failure.c_str());
      }
    }
    else
    {
      // With global A* disabled, the line is only an optimization seed.
      const double distance = (goal - start).norm();
      route.resetReference(distance / pp_.max_vel_, rclcpp::Clock().now());
      route.progress_position_ = start;
      on_fit();
      fitted = fitGlobalSeeds(*map, route, {start, goal}, {0.0, route.global_duration_},
          {velocity, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}, failure);
    }

    optimizer.clearGuideReference();
    optimizer.setSwarmTrajs(nullptr);
    optimizer.a_star_.reset();
    optimizer.setEnvironment(nullptr);
    if (!fitted)
      return std::nullopt;
    route.local_reference_start_ = route.local_reference_end_ = 0.0;
    return route;
  }

  bool EGOPlannerManager::validateGlobalReference(GlobalTrajData &route, const char **reason)
  {
    if (!route.hasSmoothReference())
      return false;

    // The worker used a snapshot. Check the whole candidate against the live map
    // before activating it, with a short deadline in the local executor.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(15);
    return validateGlobalSpline(*grid_map_, *route.global_spline_, 0.0,
                                route.global_duration_, deadline, reason);
  }

  bool EGOPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points,
                                        const Eigen::Vector3d &start_position, const Eigen::Vector3d &target)
  {
    Eigen::MatrixXd ctrl_pts;

    // std::cout << "ratio: " << ratio << std::endl;
    // Select the timing seed independently of the exact boundary fit.
    // The original interior-knot stretch preserves boundary knot spacing
    // in the seed; the final refit remains uniform for the local optimizer.
    const double old_duration = traj.getTimeSum();
    const int old_spans = static_cast<int>(traj.getControlPoint().cols()) - 3;
    int spans=old_spans;
    if (spans < 4 || !std::isfinite(ratio) || ratio <= 1.0 ||
        !std::isfinite(old_duration) || old_duration <= 0.0)
      return false;
    const Eigen::Vector3d end_position = target;
    vector<Eigen::Vector3d> samples;
    samples.reserve(spans + 1);
    double new_duration = old_duration * ratio;
    if (local_retime_mode_ == "interior" && spans > 4)
    {
      UniformBspline stretched = traj;
      stretched.lengthenTime(ratio);
      new_duration = stretched.getTimeSum();
      const auto knots = stretched.getKnot();
      if (!std::isfinite(new_duration) || new_duration <= old_duration ||
          !knots.allFinite() ||
          (knots.tail(knots.size()-1) - knots.head(knots.size()-1)).minCoeff() <= 0.0)
        return false;
      spans=adaptiveSpans(new_duration,old_spans,start_end_derivative);
      for (int i = 0; i <= spans; ++i)
        samples.push_back(stretched.evaluateDeBoorT(new_duration * i / spans));
    }
    else
    {
      // lengthenTime has no interior interval when spans == 4.
      // Keep the existing uniform method for that short-spline case.
      if (local_retime_mode_ == "interior")
        local_diagnostics_.push_back("[RETIME] No stretchable interior spans; using uniform fallback.");
      spans=adaptiveSpans(new_duration,old_spans,start_end_derivative);
      for (int i = 0; i <= spans; ++i)
        samples.push_back(traj.evaluateDeBoorT(old_duration * i / spans));
    }
    ts = new_duration / spans;
    local_diagnostics_.push_back("[RETIME] mode=" + local_retime_mode_ +
        "; applied=" + (local_retime_mode_ == "interior" && spans > 4 ? "interior" : "uniform") +
        "; requested scale=" + std::to_string(ratio) +
        "; duration " + std::to_string(old_duration) + " -> " + std::to_string(new_duration) +
        " s; spans=" + std::to_string(spans) + "; new uniform dt=" + std::to_string(ts) +
        " s; exact start/end boundary reconstruction retained.");
    if (!std::isfinite(ts) || ts <= 0.0 ||
        !std::all_of(samples.begin(), samples.end(), [](const Eigen::Vector3d &p) { return p.allFinite(); }))
      return false;
    UniformBspline::parameterizeToBspline(ts, samples, start_end_derivative, ctrl_pts);
    if (ctrl_pts.rows() != 3 || ctrl_pts.cols() < 7 || !ctrl_pts.allFinite() ||
        !std::isfinite(ts) || ts <= 0.0)
      return false;
    // The new knot interval changes the boundary-control-point equations.
    // Reconstruct P,V,A before refinement, never after the solver.
    fixBoundary(ctrl_pts, ts, start_position, start_end_derivative[0],
                start_end_derivative[2], false);
    fixBoundary(ctrl_pts, ts, end_position, start_end_derivative[1],
                start_end_derivative[3], true);

    auto *optimizer = bspline_optimizer_.get();
    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    optimizer->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      optimizer->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    const char *reason="validation failed";
    const auto validate=[&](UniformBspline &candidate) {
      if(!validateLocalCandidate(candidate,target,&reason)) return false;
      const double t=candidate.getTimeSum();
      const auto v=candidate.getDerivative();
      auto velocity=v, acceleration=velocity.getDerivative();
      if((candidate.evaluateDeBoorT(0)-start_position).norm()>1e-6 ||
         (velocity.evaluateDeBoorT(0)-start_end_derivative[0]).norm()>1e-6 ||
         (acceleration.evaluateDeBoorT(0)-start_end_derivative[2]).norm()>1e-6 ||
         (candidate.evaluateDeBoorT(t)-target).norm()>1e-6 ||
         (velocity.evaluateDeBoorT(t)-start_end_derivative[1]).norm()>1e-6 ||
         (acceleration.evaluateDeBoorT(t)-start_end_derivative[3]).norm()>1e-6) {
        reason="refit boundary P/V/A mismatch";return false;
      }
      return true;
    };
    const bool refit_valid=validate(traj);
    local_diagnostics_.push_back("[REFIT] "+localFeasibilityDetails(traj)+
        (refit_valid ? "; full validation PASS" : std::string("; rejected: ")+reason));

    // The local QP models component dynamics, not moving agents. Do not
    // bypass the established swarm optimization path when peers are active.
    const bool single_vehicle=std::none_of(swarm_trajs_buf_.begin(),swarm_trajs_buf_.end(),
        [&](const auto &other){return other.drone_id>=0 && other.drone_id!=pp_.drone_id;});
    if (refit_valid && local_skip_feasible_refinement_ && single_vehicle) {
      optimal_control_points=ctrl_pts;
      local_diagnostics_.push_back("[REFIT] Accepted uniform refit; skipped L-BFGS.");
      return true;
    }
    const bool success=optimizer->BsplineOptimizeTrajRefine(ctrl_pts,ts,optimal_control_points);
    if (success && optimal_control_points.rows()==3 && optimal_control_points.cols()==ctrl_pts.cols() &&
        optimal_control_points.allFinite()) {
      UniformBspline refined(optimal_control_points,3,ts);
      const bool valid=validate(refined);
      local_diagnostics_.push_back("[REFINE] "+localFeasibilityDetails(refined)+
          (valid ? "; full validation PASS" : std::string("; rejected: ")+reason));
      if(valid) return true;
    }
    if(refit_valid && single_vehicle) {
      optimal_control_points=ctrl_pts;
      local_diagnostics_.push_back("[REFINE] Restored validated refit.");
      return true;
    }
    if(!success || optimal_control_points.rows()!=3 ||
       optimal_control_points.cols()!=ctrl_pts.cols() || !optimal_control_points.allFinite())
      optimal_control_points=ctrl_pts;
    if(local_qp_repair_enabled_ && single_vehicle && !grid_map_->searchCanceled()) {
      auto repaired=optimal_control_points;
      const auto deadline=std::chrono::steady_clock::now()+
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<double,std::milli>(local_qp_budget_ms_));
      const double v=pp_.max_vel_*(1+pp_.feasibility_tolerance_)+1e-4-1e-6;
      const double a=pp_.max_acc_*(1+pp_.feasibility_tolerance_)+1e-4-1e-6;
      bool solved=true;
      for(int axis=0;axis<3 && solved;++axis) {
        std::vector<double> q(repaired.cols());
        for(Eigen::Index i=0;i<repaired.cols();++i) q[i]=repaired(axis,i);
        solved=repairAxis(q,ts,v,a,local_qp_iterations_,deadline);
        if(solved) for(Eigen::Index i=0;i<repaired.cols();++i) repaired(axis,i)=q[i];
      }
      if(solved) {
        UniformBspline candidate(repaired,3,ts);
        const bool valid=validate(candidate);
        local_diagnostics_.push_back("[QP] "+localFeasibilityDetails(candidate)+
            (valid ? "; full validation PASS" : std::string("; rejected: ")+reason));
        if(valid) {optimal_control_points=repaired;return true;}
      } else local_diagnostics_.push_back("[QP] No converged feasible projection within budget; retry timing.");
    }
    // Return a finite, dynamically infeasible seed for the existing bounded
    // retiming loop. A dynamically feasible but unsafe candidate must fail.
    UniformBspline retry(optimal_control_points,3,ts);
    retry.setPhysicalLimits(pp_.max_vel_,pp_.max_acc_,pp_.feasibility_tolerance_);
    double retry_ratio;
    return !grid_map_->searchCanceled() && !checkLocalFeasibility(retry,retry_ratio) &&
        std::isfinite(retry_ratio) && retry_ratio>1.0;
  }

  void EGOPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  void EGOPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace ego_planner
