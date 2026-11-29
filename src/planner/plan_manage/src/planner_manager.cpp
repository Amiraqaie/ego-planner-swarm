// #include <fstream>
#include <ego_planner/planner_manager.h>
#include <thread>
#include "visualization_msgs/msg/marker.hpp" // zx-todo

namespace ego_planner
{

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

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    // grid_map_->initMap(nh);
    grid_map_->initMap(node);

    bspline_optimizer_.reset(new BsplineOptimizer);
    // bspline_optimizer_->setParam(nh);
    bspline_optimizer_->setParam(node);
    bspline_optimizer_->setEnvironment(grid_map_, obj_predictor_);
    bspline_optimizer_->a_star_ = std::make_shared<AStar>(grid_map_);

    visualization_ = vis;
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
    const auto &positions = route.usesSimplifiedReference() ? route.simplified_route_ : route.raw_route_;
    const auto &waypoint_times = route.usesSimplifiedReference() ? route.simplified_times_ : route.raw_times_;
    for (size_t i = GlobalTrajData::routeEdge(waypoint_times, begin);
         i < waypoint_times.size() && waypoint_times[i] < finish; ++i)
      append(positions[i], waypoint_times[i]);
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

  bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj, bool allow_route_seed)
  {
    bspline_optimizer_->setGlobalTrackingReference({});
    static int count = 0;
    printf("\033[47;30m\n[drone %d replan %d]==============================================\033[0m\n", pp_.drone_id, count++);

    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      cout << "Close to goal" << endl;
      continous_failures_count_++;
      return false;
    }

    bspline_optimizer_->setLocalTargetPt(local_target_pt);

    rclcpp::Time t_start = rclcpp::Clock().now();
    rclcpp::Duration t_init(0, 0), t_opt(0, 0), t_refine(0, 0);

    /*** STEP 1: INIT
    根据起始点和目标点的距离计算首个时间步长ts,向量的模大于0.1则用1.5倍否则用5倍
    ***/
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    bool polynomial_seed = false;
    do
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

        double t;
        double t_cur = (rclcpp::Clock().now() - local_data_.start_time_).seconds();

        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
          if (t > t_cur)
          {
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }
        t -= ts;

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
          {
            if (!pseudo_arc_length.empty())
            {
              segment_point.push_back(gl_traj.evaluate(t));
              pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
            }
            else
            {
              RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "pseudo_arc_length is empty, return!");
              continous_failures_count_++;
              return false;
            }
          }
        }

        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        do
        {
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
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

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3) // The initial path is unnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    // 将轨迹变为B样条轨迹
    global_data_.local_knot_reference_times_.clear();
    const bool route_seed = allow_route_seed && polynomial_seed && sampleGridRoute(start_pt, local_target_pt, point_set);
    Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);

    const auto tracking_logger = rclcpp::get_logger("ego_planner.global_tracking");
    const char *tracking_reason = "disabled by configuration";
    vector<Eigen::Vector3d> tracking_reference;
    if (bspline_optimizer_->globalTrackingEnabled())
    {
      if (!global_data_.polynomial_clear_)
        tracking_reason = global_data_.hasGridRoute()
            ? (global_data_.usesSimplifiedReference() ? "simplified A* reference" : "raw A* reference")
            : "no validated global polynomial";
      else if (!global_data_.local_traj_.empty())
        tracking_reason = "active reference contains a local splice";
      else if (sampleTrackingReference(tracking_reference))
        tracking_reason = "validated active global polynomial";
      else
        tracking_reason = "polynomial subsection unavailable or blocked in the current map";
    }
    bspline_optimizer_->setGlobalTrackingReference(std::move(tracking_reference));
    RCLCPP_DEBUG(tracking_logger, "Global tracking %s (%s)",
        bspline_optimizer_->hasGlobalTrackingReference() ? "active" : "inactive", tracking_reason);

    Eigen::MatrixXd original_control_points;
    if (bspline_optimizer_->hasGlobalTrackingReference())
      original_control_points = ctrl_pts;
    const double original_ts = ts;
    const auto retryWithoutTracking = [&]() {
      if (!bspline_optimizer_->hasGlobalTrackingReference())
        return false;
      bspline_optimizer_->setGlobalTrackingReference({});
      ctrl_pts = original_control_points;
      ts = original_ts;
      RCLCPP_WARN(tracking_logger, "Tracking attempt failed; retrying the same seed without tracking");
      return true;
    };

    UniformBspline pos;
    while (true)
    {
      bspline_optimizer_->beginReplan(global_data_, ts);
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
        t_opt = rclcpp::Clock().now() - t_start;
        // static int vis_id = 0;
        visualization_->displayInitPathList(point_set, 0.2, 0);
      }

      cout << "plan_success=" << flag_step_1_success << endl;
      if (!flag_step_1_success)
      {
        if (retryWithoutTracking())
          continue;
        if (route_seed)
          return reboundReplan(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
                               true, flag_randomPolyTraj, false);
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
        if (!pos.checkFeasibility(ratio, false))
        {
          cout << "Need to reallocate time." << endl;

          Eigen::MatrixXd optimal_control_points;
          flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
          if (flag_step_2_success)
            pos = UniformBspline(optimal_control_points, 3, ts);
        }

        if (!flag_step_2_success)
        {
          if (retryWithoutTracking())
            continue;
          if (route_seed)
            return reboundReplan(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
                                 true, flag_randomPolyTraj, false);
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

      break;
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
    RCLCPP_INFO(rclcpp::get_logger("ego_planner.seed"),
        "Seed=%s duration=%.3fs first_second=%.3fm local_astar=%u reused_guides=%u",
        route_seed ? "global geometry" : (polynomial_seed ? "original polynomial" : "previous spline"),
        duration, displacement.norm(), diagnostics.local_attempts, diagnostics.reuse_successes);
    // save planned results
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

  bool EGOPlannerManager::sampleTrackingReference(vector<Eigen::Vector3d> &points)
  {
    auto &reference = global_data_;
    const double begin = reference.local_reference_start_;
    const double end = reference.local_reference_end_;
    const auto times = reference.global_traj_.getTimes();
    const double resolution = grid_map_->getResolution();
    if (!std::isfinite(begin) || !std::isfinite(end) || begin < 0.0 || end <= begin ||
        end > reference.global_duration_ || !std::isfinite(resolution) || resolution <= 0.0)
      return false;

    const auto cx = reference.global_traj_.getCoef(0);
    const auto cy = reference.global_traj_.getCoef(1);
    const auto cz = reference.global_traj_.getCoef(2);
    vector<Eigen::Vector3d> checked{reference.referencePosition(begin)};
    double elapsed = 0.0;
    for (size_t i = 0; i < times.size() && elapsed < end; ++i)
    {
      const double from = std::max(begin, elapsed);
      const double to = std::min(end, elapsed + times[i]);
      if (from < to)
      {
        double speed_bound = 0.0;
        for (size_t j = 0; j + 1 < cx[i].size(); ++j)
        {
          const int power = cx[i].size() - j - 1;
          const Eigen::Vector3d coefficient(cx[i][j], cy[i][j], cz[i][j]);
          speed_bound += power * coefficient.norm() * std::pow(to - elapsed, power - 1);
        }
        const double count = std::ceil((to - from) * std::max(20.0, 2.0 * speed_bound / resolution));
        if (!std::isfinite(count) || count + checked.size() > 200000)
          return false;
        const int samples = std::max(1, static_cast<int>(count));
        for (int j = 1; j <= samples; ++j)
        {
          const Eigen::Vector3d point = reference.referencePosition(j == samples ? to : from + (to - from) * j / samples);
          if (!std::isfinite(grid_map_->segmentCost(checked.back(), point, true)))
            return false;
          checked.push_back(point);
        }
      }
      elapsed += times[i];
    }
    if (checked.size() < 2 || elapsed + 1e-9 < end)
      return false;
    points = std::move(checked);
    return true;
  }

  bool EGOPlannerManager::validateGlobalPolynomial(PolynomialTraj &trajectory, const Eigen::Vector3d &start)
  {
    const auto times = trajectory.getTimes();
    const auto cx = trajectory.getCoef(0);
    const auto cy = trajectory.getCoef(1);
    const auto cz = trajectory.getCoef(2);
    Eigen::Vector3i start_voxel;
    grid_map_->posToIndex(start, start_voxel);
    const double resolution = grid_map_->getResolution();
    double elapsed = 0.0;
    Eigen::Vector3d previous = start;
    for (size_t i = 0; i < times.size(); ++i)
    {
      // Triangle inequality on the velocity polynomial over this segment.
      double speed_bound = 0.0;
      for (size_t j = 0; j + 1 < cx[i].size(); ++j)
      {
        const int power = cx[i].size() - j - 1;
        const Eigen::Vector3d coefficient(cx[i][j], cy[i][j], cz[i][j]);
        speed_bound += power * coefficient.norm() * std::pow(times[i], power - 1);
      }
      const double count = std::ceil(times[i] * std::max(20.0, 2.0 * speed_bound / resolution));
      if (!std::isfinite(count) || count > 200000)
        return false;
      const int samples = std::max(1, static_cast<int>(count));
      for (int j = 1; j <= samples; ++j)
      {
        const Eigen::Vector3d point = trajectory.evaluate(elapsed + times[i] * j / samples);
        if (!std::isfinite(grid_map_->segmentCost(previous, point, true, &start_voxel)))
          return false;
        previous = point;
      }
      elapsed += times[i];
    }
    return true;
  }

  bool EGOPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                                  const vector<Eigen::Vector3d> &raw_route)
  {

    // generate global reference trajectory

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

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    // Shortcut points are an ordered subsequence of the raw lattice route.
    // Map each raw arc to the corresponding polynomial waypoint times.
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

    // A free waypoint sequence can still yield a polynomial that cuts a corner.
    gl_traj.init();
    const bool polynomial_clear = validateGlobalPolynomial(gl_traj, start_pos);
    Eigen::Vector3i start_voxel;
    grid_map_->posToIndex(start_pos, start_voxel);
    const double resolution = grid_map_->getResolution();
    const Eigen::Vector3d origin = grid_map_->getOrigin();
    const auto segment_clear = [&](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
      if (!std::isfinite(grid_map_->segmentCost(a, b, true, &start_voxel)))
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
        grid_map_->posToIndex(point, voxel);
        if (voxel != start_voxel && !grid_map_->isKnownFreePosition(point))
          return false;
      }
      return true;
    };
    bool simplified_clear = false;
    if (!polynomial_clear)
    {
      // Keep the original shortcut endpoints. If a shortcut grazes a
      // blocked voxel, retry shorter edges on just that raw subsection.
      vector<Eigen::Vector3d> checked{raw_route.front()};
      vector<double> checked_times{0.0};
      size_t first = 0;
      for (size_t wp = 1; wp < points.size(); ++wp)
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
            return false;
          checked.push_back(raw_route[next]);
          checked_times.push_back(raw_times[next]);
          first = next;
        }
      }
      simplified_clear = checked.size() < raw_route.size();
      if (simplified_clear)
      {
        points = std::move(checked);
        simplified_times = std::move(checked_times);
      }
    }
    global_data_.setGlobalTraj(gl_traj, rclcpp::Clock().now());
    global_data_.raw_route_ = raw_route;
    global_data_.simplified_route_ = std::move(points);
    raw_times.back() = global_data_.global_duration_;
    global_data_.raw_times_ = std::move(raw_times);
    if (simplified_clear)
    {
      simplified_times.back() = global_data_.global_duration_;
      global_data_.simplified_times_ = std::move(simplified_times);
    }
    global_data_.polynomial_clear_ = polynomial_clear;
    global_data_.progress_position_ = start_pos;
    if (!polynomial_clear)
      RCLCPP_WARN(rclcpp::get_logger("ego_planner"),
                  "Global polynomial intersects blocked space; using %s A* route as reference",
                  simplified_clear ? "the validated simplified" : "the raw");

    return true;
  }

  bool EGOPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    /*挨个读取点并计算点距判断是否需要插点，随后计算插点并写入矩阵，最后根据插点数量生成全局轨迹
      最终返回值为是否规划成功的布尔值 */
    {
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

    inter_points.push_back(points.back());

    // write position matrix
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

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = rclcpp::Clock().now();

    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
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
