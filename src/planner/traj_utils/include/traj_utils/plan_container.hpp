#ifndef _PLAN_CONTAINER_H_
#define _PLAN_CONTAINER_H_

#include <algorithm>
#include <optional>
#include <Eigen/Eigen>
#include <vector>
#include <rclcpp/rclcpp.hpp>

#include <bspline_opt/uniform_bspline.h>
#include <traj_utils/polynomial_traj.h>

using std::vector;

namespace ego_planner
{

  class GlobalTrajData
  {
  private:
  public:
    PolynomialTraj global_traj_;
    vector<Eigen::Vector3d> raw_route_, simplified_route_;
    vector<double> raw_times_, simplified_times_, local_knot_reference_times_;
    std::optional<UniformBspline> global_spline_, global_velocity_, global_acceleration_;
    std::optional<Eigen::Vector3d> via_waypoint_;
    double via_time_ = 0.0;
    enum class SplineFit { Primary, AdaptiveFallback, ConservativeFallback };
    SplineFit spline_fit_ = SplineFit::Primary;
    bool hasSmoothReference() const { return global_spline_.has_value(); }
    bool usesFallbackReference() const
    {
      return hasSmoothReference() && spline_fit_ != SplineFit::Primary;
    }

    void setGlobalSpline(const UniformBspline &spline, SplineFit fit)
    {
      global_spline_ = spline;
      spline_fit_ = fit;
      global_velocity_ = global_spline_->getDerivative();
      global_acceleration_ = global_velocity_->getDerivative();
      const double duration = global_spline_->getTimeSum();
      for (auto *times : {&raw_times_, &simplified_times_})
        if (!times->empty())
        {
          for (double &stamp : *times)
            stamp *= duration / global_duration_;
          times->back() = duration;
        }
      global_duration_ = duration;
    }
    Eigen::Vector3d progress_position_ = Eigen::Vector3d::Zero();
    double local_reference_start_ = 0.0;
    double local_reference_end_ = 0.0;

    bool hasGridRoute() const { return raw_times_.size() >= 2; }

    static size_t routeEdge(const vector<double> &times, double t)
    {
      const auto next = std::upper_bound(times.begin(), times.end(), t);
      return std::clamp<size_t>(next - times.begin(), 1, times.size() - 1);
    }

    size_t rawEdge(double t) const { return routeEdge(raw_times_, t); }
    bool usesSimplifiedReference() const { return !hasSmoothReference() && !simplified_times_.empty(); }

    Eigen::Vector3d referencePosition(double t)
    {
      if (global_spline_)
        return global_spline_->evaluateDeBoorT(t);
      if (!hasGridRoute())
        return getPosition(t);
      const auto &points = usesSimplifiedReference() ? simplified_route_ : raw_route_;
      const auto &times = usesSimplifiedReference() ? simplified_times_ : raw_times_;
      const size_t edge = routeEdge(times, t);
      const double u = (t - times[edge - 1]) / (times[edge] - times[edge - 1]);
      return points[edge - 1] + std::clamp(u, 0.0, 1.0) * (points[edge] - points[edge - 1]);
    }

    Eigen::Vector3d referenceVelocity(double t)
    {
      if (global_velocity_)
        return global_velocity_->evaluateDeBoorT(t);
      if (!hasGridRoute())
        return getVelocity(t);
      if (t >= global_duration_)
        return Eigen::Vector3d::Zero();
      const auto &points = usesSimplifiedReference() ? simplified_route_ : raw_route_;
      const auto &times = usesSimplifiedReference() ? simplified_times_ : raw_times_;
      const size_t edge = routeEdge(times, t);
      return (points[edge] - points[edge - 1]) / (times[edge] - times[edge - 1]);
    }

    Eigen::Vector3d referenceAcceleration(double t)
    {
      if (global_acceleration_)
        return global_acceleration_->evaluateDeBoorT(t);
      if (hasGridRoute())
        return Eigen::Vector3d::Zero();
      return getAcceleration(t);
    }
    vector<UniformBspline> local_traj_;

    double global_duration_;
    rclcpp::Time global_start_time_;
    double local_start_time_, local_end_time_;
    double time_increase_;
    double last_time_inc_;
    double last_progress_time_;

    GlobalTrajData(/* args */) {}

    ~GlobalTrajData() {}

    bool localTrajReachTarget() { return fabs(local_end_time_ - global_duration_) < 0.1; }

    void setGlobalTraj(const PolynomialTraj &traj, const rclcpp::Time &time)
    {
      global_traj_ = traj;
      global_traj_.init();
      global_duration_ = global_traj_.getTimeSum();
      resetReference(global_duration_, time);
    }

    void resetReference(double duration, const rclcpp::Time &time)
    {
      global_duration_ = duration;
      global_start_time_ = time;
      global_spline_.reset();
      global_velocity_.reset();
      global_acceleration_.reset();
      via_waypoint_.reset();
      via_time_ = 0.0;
      spline_fit_ = SplineFit::Primary;

      local_traj_.clear();
      local_start_time_ = -1;
      local_end_time_ = -1;
      time_increase_ = 0.0;
      last_time_inc_ = 0.0;
      last_progress_time_ = 0.0;
      local_reference_start_ = local_reference_end_ = 0.0;
      raw_route_.clear();
      simplified_route_.clear();
      raw_times_.clear();
      simplified_times_.clear();
      local_knot_reference_times_.clear();
    }

    void setLocalTraj(UniformBspline traj, double local_ts, double local_te, double time_inc)
    {
      local_traj_.resize(3);
      local_traj_[0] = traj;
      local_traj_[1] = local_traj_[0].getDerivative();
      local_traj_[2] = local_traj_[1].getDerivative();

      local_start_time_ = local_ts;
      local_end_time_ = local_te;
      global_duration_ += time_inc;
      time_increase_ += time_inc;
      last_time_inc_ = time_inc;
    }

    Eigen::Vector3d getPosition(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluate(t - time_increase_ + last_time_inc_);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluate(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[0].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    Eigen::Vector3d getVelocity(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluateVel(t);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluateVel(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[1].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    Eigen::Vector3d getAcceleration(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluateAcc(t);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluateAcc(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[2].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    // get Bspline paramterization data of a local trajectory within a sphere
    // start_t: start time of the trajectory
    // dist_pt: distance between the discretized points
    void getTrajByRadius(const double &start_t, const double &des_radius, const double &dist_pt,
                         vector<Eigen::Vector3d> &point_set, vector<Eigen::Vector3d> &start_end_derivative,
                         double &dt, double &seg_duration)
    {
      double seg_length = 0.0; // length of the truncated segment
      double seg_time = 0.0;   // duration of the truncated segment
      double radius = 0.0;     // distance to the first point of the segment

      double delt = 0.2;
      Eigen::Vector3d first_pt = getPosition(start_t); // first point of the segment
      Eigen::Vector3d prev_pt = first_pt;              // previous point
      Eigen::Vector3d cur_pt;                          // current point

      // go forward until the traj exceed radius or global time

      while (radius < des_radius && seg_time < global_duration_ - start_t - 1e-3)
      {
        seg_time += delt;
        seg_time = min(seg_time, global_duration_ - start_t);

        cur_pt = getPosition(start_t + seg_time);
        seg_length += (cur_pt - prev_pt).norm();
        prev_pt = cur_pt;
        radius = (cur_pt - first_pt).norm();
      }

      // get parameterization dt by desired density of points
      int seg_num = floor(seg_length / dist_pt);

      // get outputs

      seg_duration = seg_time; // duration of the truncated segment
      dt = seg_time / seg_num; // time difference between two points

      for (double tp = 0.0; tp <= seg_time + 1e-4; tp += dt)
      {
        cur_pt = getPosition(start_t + tp);
        point_set.push_back(cur_pt);
      }

      start_end_derivative.push_back(getVelocity(start_t));
      start_end_derivative.push_back(getVelocity(start_t + seg_time));
      start_end_derivative.push_back(getAcceleration(start_t));
      start_end_derivative.push_back(getAcceleration(start_t + seg_time));
    }

    // get Bspline paramterization data of a fixed duration local trajectory
    // start_t: start time of the trajectory
    // duration: time length of the segment
    // seg_num: discretized the segment into *seg_num* parts
    void getTrajByDuration(double start_t, double duration, int seg_num,
                           vector<Eigen::Vector3d> &point_set,
                           vector<Eigen::Vector3d> &start_end_derivative, double &dt)
    {
      dt = duration / seg_num;
      Eigen::Vector3d cur_pt;
      for (double tp = 0.0; tp <= duration + 1e-4; tp += dt)
      {
        cur_pt = getPosition(start_t + tp);
        point_set.push_back(cur_pt);
      }

      start_end_derivative.push_back(getVelocity(start_t));
      start_end_derivative.push_back(getVelocity(start_t + duration));
      start_end_derivative.push_back(getAcceleration(start_t));
      start_end_derivative.push_back(getAcceleration(start_t + duration));
    }
  };

  struct PlanParameters
  {
    /* planning algorithm parameters */
    double max_vel_, max_acc_, max_jerk_; // physical limits
    double ctrl_pt_dist;                  // distance between adjacient B-spline control points
    double feasibility_tolerance_;        // permitted ratio of vel/acc exceeding limits
    double planning_horizen_;
    bool use_distinctive_trajs;
    int drone_id; // single drone: drone_id <= -1, swarm: drone_id >= 0

    /* processing time */
    double time_search_ = 0.0;
    double time_optimize_ = 0.0;
    double time_adjust_ = 0.0;
  };

  struct LocalTrajData
  {
    /* info of generated traj */

    int traj_id_;
    double duration_;
    rclcpp::Time start_time_;
    Eigen::Vector3d start_pos_;
    UniformBspline position_traj_, velocity_traj_, acceleration_traj_;
  };

  struct OneTrajDataOfSwarm
  {
    /* info of generated traj */

    int drone_id;
    double duration_;
    rclcpp::Time start_time_;
    Eigen::Vector3d start_pos_;
    UniformBspline position_traj_;
  };

  typedef std::vector<OneTrajDataOfSwarm> SwarmTrajData;

} // namespace ego_planner

#endif
