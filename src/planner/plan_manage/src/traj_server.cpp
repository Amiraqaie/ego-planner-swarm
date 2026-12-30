#include "bspline_opt/uniform_bspline.h"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "traj_utils/msg/bspline.hpp"
#include "quadrotor_msgs/msg/position_command.hpp"
#include "std_msgs/msg/empty.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ego_planner_interfaces/action/scan360.hpp>
#include <ego_planner_interfaces/action/scan_yaw.hpp>
#include <functional>
#include <ego_planner_interfaces/msg/goal_status.hpp>
#include <algorithm>
#include <cmath>
#include <optional>
#include "traj_utils/msg/goal_boundary.hpp"
#include "std_msgs/msg/int64.hpp"
#include "ego_planner/px4_offboard.h"

static rclcpp::Logger execution_logger = rclcpp::get_logger("traj_server");
rclcpp::Time time_last_(0, 0, RCL_SYSTEM_TIME);
double odom_yaw_ = 0.0;
bool reset_on_next_traj_ = true;               // true so the first trajectory also starts clean
uint64_t planner_session_ = 0;
int64_t min_valid_traj_id_ = 0;
int64_t goal_reference_traj_id_ = -1;
int64_t canceled_goal_reference_traj_id_ = -1;
ego_planner::Px4Offboard px4_offboard_;
rclcpp::Publisher<quadrotor_msgs::msg::PositionCommand>::SharedPtr pos_cmd_pub;
bool execution_diagnostics_enabled_=true;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr active_path_pub;
visualization_msgs::msg::Marker active_path_marker;
rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr local_endpoint_eta_pub;
using AltitudeProfile = std_msgs::msg::Float64MultiArray;
rclcpp::Publisher<AltitudeProfile>::SharedPtr altitude_pub;
double spline_speed_bound = 0.;
std::optional<Eigen::Vector3d> moving_spline_endpoint;
std::chrono::steady_clock::time_point last_eta_publish{};

quadrotor_msgs::msg::PositionCommand cmd;
double pos_gain[3] = {0, 0, 0};
double vel_gain[3] = {0, 0, 0};

using ego_planner::UniformBspline;

bool receive_traj_ = false;
std::optional<double> fixed_hold_yaw;
vector<UniformBspline> traj_;
double traj_duration_;
rclcpp::Time start_time_;
int64_t traj_id_ = -1;
// yaw control
double last_yaw_, last_yaw_dot_;
double time_forward_;
double max_yaw_rate_;

namespace
{
using Scan = ego_planner_interfaces::action::Scan360;
using ScanYaw = ego_planner_interfaces::action::ScanYaw;
using SteadyClock = std::chrono::steady_clock;
constexpr double full_turn = 6.283185307179586;
constexpr double scan_turn = full_turn * 0.5;
constexpr double scan_yaw_tolerance = 0.08;
constexpr double scan_max_speed = 0.20;
constexpr double scan_max_drift = 0.35;

struct ScanHold
{
  Eigen::Vector3d position;
  double yaw;
};

struct ActiveScan
{
  double target;
  std::function<bool()> canceling;
  std::function<void(double)> feedback;
  std::function<void(double,const char *,bool)> finish;
  SteadyClock::time_point started;
  SteadyClock::time_point last_command;
  SteadyClock::time_point last_feedback;
  double start_yaw;
  double command_angle = 0.0;
  double measured_angle = 0.0;
};

std::optional<ScanHold> scan_hold;
std::optional<ActiveScan> active_scan;
SteadyClock::time_point last_odom;
Eigen::Vector3d odom_position;
double odom_speed = 0.0;
bool scan_reserved = false;
bool new_goal_pending = false;

bool freshOdometry()
{
  return last_odom != SteadyClock::time_point{} &&
         SteadyClock::now() - last_odom < std::chrono::milliseconds(500);
}

void finishScan(const char *message, bool succeeded = false)
{
  if (!active_scan)
    return;
  auto scan = std::move(*active_scan);
  active_scan.reset();
  scan.finish(scan.measured_angle,message,succeeded);
}

// Both interfaces share one reservation, position hold and odometry watchdog.
template<class Action, class GetAngle>
auto createScanServer(const rclcpp::Node::SharedPtr& node, const char* name, GetAngle angle)
{
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  return rclcpp_action::create_server<Action>(
      node, name,
      [angle](const rclcpp_action::GoalUUID &, typename Action::Goal::ConstSharedPtr goal) {
        const double turn = angle(*goal);
        if (!std::isfinite(turn) || std::abs(turn) < 1e-6 || std::abs(turn) > full_turn)
          return rclcpp_action::GoalResponse::REJECT;
        px4_offboard_.poll();
        const bool travelling = receive_traj_ &&
            (rclcpp::Clock().now() - px4_offboard_.executionStart(start_time_)).seconds() < traj_duration_;
        if (!px4_offboard_.ready() || !freshOdometry() || odom_speed > scan_max_speed ||
            travelling || new_goal_pending || scan_reserved || active_scan)
          return rclcpp_action::GoalResponse::REJECT;
        if (receive_traj_ &&
            (odom_position-traj_[0].evaluateDeBoorT(traj_duration_)).norm()>scan_max_drift)
          return rclcpp_action::GoalResponse::REJECT;
        scan_reserved = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<Handle> &) { return rclcpp_action::CancelResponse::ACCEPT; },
      [angle](const std::shared_ptr<Handle> &handle) {
        scan_reserved = false;
        const auto now = SteadyClock::now();
        Eigen::Vector3d position = odom_position;
        if (receive_traj_) position = traj_[0].evaluateDeBoorT(traj_duration_);
        scan_hold = ScanHold{position, odom_yaw_};
        active_scan = ActiveScan{
          angle(*handle->get_goal()),
          [handle]{return handle->is_canceling();},
          [handle](double measured){
            auto feedback = std::make_shared<typename Action::Feedback>();
            feedback->rotation_rad = measured;
            handle->publish_feedback(feedback);
          },
          [handle](double measured,const char *message,bool succeeded){
            auto result = std::make_shared<typename Action::Result>();
            result->rotation_rad = measured;
            result->message = message;
            if (handle->is_canceling()) handle->canceled(result);
            else if (succeeded) handle->succeed(result);
            else handle->abort(result);
          }, now, now, now, odom_yaw_};
      });
}
}  // namespace

void odomCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  const auto &q = msg->pose.pose.orientation;
  const double quaternion_norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (!std::isfinite(quaternion_norm) || quaternion_norm < 1e-6)
    return;
  const double yaw = atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  if (!std::isfinite(yaw))
    return;
  if (active_scan)
    active_scan->measured_angle += std::remainder(yaw - odom_yaw_, full_turn);
  odom_yaw_ = yaw;
  const auto &p = msg->pose.pose.position;
  const auto &v = msg->twist.twist.linear;
  const Eigen::Vector3d position(p.x, p.y, p.z), velocity(v.x, v.y, v.z);
  if (msg->header.frame_id == "map" && position.allFinite() && velocity.allFinite())
  {
    odom_position = position;
    odom_speed = velocity.norm();
    last_odom = SteadyClock::now();
  }
}

void publishActivePath()
{
  using visualization_msgs::msg::Marker;
  // Sample the same spline used by cmdCallback, including its hold point.
  const int intervals = static_cast<int>(std::clamp(std::ceil(traj_duration_ / 0.05), 1.0, 1000.0));
  active_path_marker.action = Marker::ADD;
  active_path_marker.points.clear();
  active_path_marker.points.reserve(intervals + 1);
  for (int i = 0; i <= intervals; ++i)
  {
    const Eigen::Vector3d position = traj_[0].evaluateDeBoorT(traj_duration_ * (static_cast<double>(i) / intervals));
    geometry_msgs::msg::Point point;
    point.x = position.x();
    point.y = position.y();
    point.z = position.z();
    active_path_marker.points.push_back(point);
  }
  active_path_pub->publish(active_path_marker);
}

// The stamp is the predicted absolute SYSTEM_TIME arrival at the point.
// An empty frame invalidates the estimate; volatile best-effort, no backpressure.
void invalidateLocalEndpointEta()
{
  last_eta_publish = {};
  if (local_endpoint_eta_pub)
    local_endpoint_eta_pub->publish(geometry_msgs::msg::PointStamped{});
}

void clearTrajectory()
{
  if (altitude_pub) altitude_pub->publish(AltitudeProfile{});
  moving_spline_endpoint.reset();
  invalidateLocalEndpointEta();
  if (receive_traj_)
  {
    active_path_marker.action = visualization_msgs::msg::Marker::DELETE;
    active_path_marker.points.clear();
    active_path_pub->publish(active_path_marker);
  }
  receive_traj_ = false;
  fixed_hold_yaw.reset();
  traj_.clear();
  reset_on_next_traj_ = true;
}

void cancelOffboardGoal()
{
  finishScan("Lost Offboard during the scan.");
  scan_hold.reset();
  new_goal_pending = false;
  canceled_goal_reference_traj_id_ = goal_reference_traj_id_;
  clearTrajectory();
}

// Call only after validating the incoming message. An old session may
// never reset the ID filters, even with a larger trajectory number.
void adoptPlannerSession(uint64_t session)
{
  if (session == planner_session_) return;
  RCLCPP_INFO(execution_logger, "Planner session %llu -> %llu, resetting trajectory sequence",
              static_cast<unsigned long long>(planner_session_), static_cast<unsigned long long>(session));
  planner_session_ = session;
  min_valid_traj_id_ = 0;
  traj_id_ = goal_reference_traj_id_ = canceled_goal_reference_traj_id_ = -1;
  reset_on_next_traj_ = true;
}

void newGoalCallback(traj_utils::msg::GoalBoundary::ConstSharedPtr msg)
{
  px4_offboard_.poll();
  if (!msg->planner_session || msg->planner_session < planner_session_ || msg->trajectory_id < 0)
    return;
  adoptPlannerSession(msg->planner_session);
  if (msg->trajectory_id < min_valid_traj_id_ || msg->trajectory_id < traj_id_)
    return;

  finishScan("A navigation goal replaced the scan.");
  new_goal_pending = true;
  clearTrajectory();
  min_valid_traj_id_ = static_cast<int64_t>(msg->trajectory_id) + 1;
  goal_reference_traj_id_ = msg->trajectory_id;
}

void activateTrajectory(const traj_utils::msg::Bspline::ConstPtr &msg,
                        UniformBspline pos_traj, double duration)
{
  finishScan("A new flight trajectory replaced the scan.");
  scan_hold.reset();
  new_goal_pending = false;
  if (px4_offboard_.enabled())
    goal_reference_traj_id_ = msg->goal_reference_traj_id;
  start_time_ = rclcpp::Time(msg->start_time, RCL_SYSTEM_TIME);
  traj_id_ = msg->traj_id;
  traj_.clear();
  traj_.push_back(pos_traj);
  traj_.push_back(traj_[0].getDerivative());
  traj_.push_back(traj_[1].getDerivative());
  traj_duration_ = duration;
  fixed_hold_yaw.reset();
  if (msg->yaw_pts.size() == 1 && msg->yaw_dt == 0.0 && std::isfinite(msg->yaw_pts.front()))
  {
    const auto points = traj_[0].getControlPoint();
    if ((points.colwise() - points.col(0)).cwiseAbs().maxCoeff() <= 1e-9)
    {
      fixed_hold_yaw = msg->yaw_pts.front();
      last_yaw_ = *fixed_hold_yaw;
      last_yaw_dot_ = 0.0;
    }
  }
  moving_spline_endpoint.reset();
  invalidateLocalEndpointEta();
  spline_speed_bound = traj_[1].getMaxControlPointNorm();
  if (!fixed_hold_yaw && spline_speed_bound > 1e-8)
  {
    const Eigen::Vector3d endpoint = traj_[0].evaluateDeBoorT(traj_duration_);
    if (endpoint.allFinite()) moving_spline_endpoint = endpoint;
  }
  receive_traj_ = true;
  publishActivePath();
}

void bsplineCallback(traj_utils::msg::Bspline::ConstPtr msg)
{

  px4_offboard_.poll();
  // Legacy message fields stay for ROS interface compatibility only.
  if (msg->scheduled_handoff)
  {
    RCLCPP_WARN(execution_logger, "Future-time handoff is unsupported; ignoring legacy scheduled spline.");
    return;
  }
  if (!msg->planner_session || msg->planner_session < planner_session_ ||
      msg->traj_id < 0 || msg->goal_reference_traj_id < 0)
    return;
  const bool same_session = msg->planner_session == planner_session_;
  if (same_session && (msg->traj_id < min_valid_traj_id_ || msg->traj_id <= traj_id_))
  {
    return;
  }
  if (same_session && px4_offboard_.enabled())
  {
    if (msg->goal_reference_traj_id <= canceled_goal_reference_traj_id_ ||
        msg->goal_reference_traj_id < goal_reference_traj_id_)
    {
      return;
    }

    // A smooth replacement carries its new goal ID on the validated spline.
    // Keep the current trajectory and yaw history until this spline is parsed.
    // Stop-and-replan goals still clear via newGoalCallback().
  }

  // parse pos traj

  if (msg->order != 3 || msg->pos_pts.size() < 4 ||
      msg->knots.size() != msg->pos_pts.size() + 4)
  {
    return;
  }
  Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());

  Eigen::VectorXd knots(msg->knots.size());
  for (size_t i = 0; i < msg->knots.size(); ++i)
  {
    knots(i) = msg->knots[i];
  }

  for (size_t i = 0; i < msg->pos_pts.size(); ++i)
  {
    pos_pts(0, i) = msg->pos_pts[i].x;
    pos_pts(1, i) = msg->pos_pts[i].y;
    pos_pts(2, i) = msg->pos_pts[i].z;
  }

  if (!pos_pts.allFinite() || !knots.allFinite() ||
      (knots.tail(knots.size()-1) - knots.head(knots.size()-1)).minCoeff() <= 0.0)
  {
    return;
  }
  UniformBspline pos_traj(pos_pts, msg->order, knots(1)-knots(0));
  pos_traj.setKnot(knots);

  // parse yaw traj

  // Eigen::MatrixXd yaw_pts(msg->yaw_pts.size(), 1);
  // for (int i = 0; i < msg->yaw_pts.size(); ++i) {
  //   yaw_pts(i, 0) = msg->yaw_pts[i];
  // }

  // UniformBspline yaw_traj(yaw_pts, msg->order, msg->yaw_dt);

  const double duration = pos_traj.getTimeSum();
  if (!std::isfinite(duration) || duration <= 0.0)
  {
    return;
  }

  adoptPlannerSession(msg->planner_session);
  activateTrajectory(msg, pos_traj, duration);
}

std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d &pos, rclcpp::Time &time_now, rclcpp::Time &time_last)
{
  constexpr double PI = 3.1415926;
  // constexpr double YAW_DOT_DOT_MAX_PER_SEC = PI;
  std::pair<double, double> yaw_yawdot(0, 0);
  double yaw = 0;
  double yawdot = 0;

  Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_ ? traj_[0].evaluateDeBoorT(t_cur + time_forward_) - pos : traj_[0].evaluateDeBoorT(traj_duration_) - pos;
  double yaw_temp = dir.norm() > 0.1 ? atan2(dir(1), dir(0)) : last_yaw_;
  double max_yaw_change = max_yaw_rate_ * (time_now - time_last).seconds();
  if (yaw_temp - last_yaw_ > PI)
  {
    if (yaw_temp - last_yaw_ - 2 * PI < -max_yaw_change)
    {
      yaw = last_yaw_ - max_yaw_change;
      if (yaw < -PI)
        yaw += 2 * PI;

      yawdot = -max_yaw_rate_;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ > PI)
        yawdot = -max_yaw_rate_;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).seconds();
    }
  }
  else if (yaw_temp - last_yaw_ < -PI)
  {
    if (yaw_temp - last_yaw_ + 2 * PI > max_yaw_change)
    {
      yaw = last_yaw_ + max_yaw_change;
      if (yaw > PI)
        yaw -= 2 * PI;

      yawdot = max_yaw_rate_;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ < -PI)
        yawdot = max_yaw_rate_;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).seconds();
    }
  }
  else
  {
    if (yaw_temp - last_yaw_ < -max_yaw_change)
    {
      yaw = last_yaw_ - max_yaw_change;
      if (yaw < -PI)
        yaw += 2 * PI;

      yawdot = -max_yaw_rate_;
    }
    else if (yaw_temp - last_yaw_ > max_yaw_change)
    {
      yaw = last_yaw_ + max_yaw_change;
      if (yaw > PI)
        yaw -= 2 * PI;

      yawdot = max_yaw_rate_;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ > PI)
        yawdot = -max_yaw_rate_;
      else if (yaw - last_yaw_ < -PI)
        yawdot = max_yaw_rate_;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).seconds();
    }
  }

  if (fabs(yaw - last_yaw_) <= max_yaw_change)
    yaw = 0.5 * last_yaw_ + 0.5 * yaw; // nieve LPF
  yawdot = 0.5 * last_yaw_dot_ + 0.5 * yawdot;
  last_yaw_ = yaw;
  last_yaw_dot_ = yawdot;

  yaw_yawdot.first = yaw;
  yaw_yawdot.second = yawdot;

  return yaw_yawdot;
}

void cmdCallback()
{
  px4_offboard_.poll();
  const auto offboard_generation = px4_offboard_.generation();
  if ((!receive_traj_ && !scan_hold) || !px4_offboard_.ready()) {
    if(execution_diagnostics_enabled_) {
      static auto last=SteadyClock::time_point{};
      const auto now=SteadyClock::now();
      if(now-last>=std::chrono::seconds(5)) {
        last=now;
        RCLCPP_INFO(execution_logger,"[STATUS] mode=%s; no command published",
                    px4_offboard_.ready()?"NO_TRAJECTORY":"OFFBOARD_UNAVAILABLE");
      }
    }
    return;
  }

  rclcpp::Time time_now = rclcpp::Clock().now();
  double t_cur = 0.0;
  if (!scan_hold)
  {
    start_time_ = px4_offboard_.executionStart(start_time_);
    t_cur = (time_now - start_time_).seconds();
    if (t_cur < 0.0)
      return;
  }

  const bool first_command = reset_on_next_traj_;
  if (first_command)
  {
    last_yaw_ = odom_yaw_;
    last_yaw_dot_ = 0.0;
    reset_on_next_traj_ = false;
  }

  Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), pos_f;
  std::pair<double, double> yaw_yawdot(0, 0);

  // static rclcpp::Time time_last = clock.now();
  if (scan_hold)
  {
    pos = scan_hold->position;
    if (active_scan)
    {
      auto &scan = *active_scan;
      const auto now = SteadyClock::now();
      if (scan.canceling())
        finishScan("Scan canceled. Holding position.");
      else if (!freshOdometry())
        finishScan("Odometry became stale during the scan.");
      else if ((odom_position - pos).norm() > scan_max_drift)
        finishScan("Position drift exceeded the scan limit.");
      else if (std::chrono::duration<double>(now - scan.started).count() >
               std::abs(scan.target) / max_yaw_rate_ + 8.0)
        finishScan("Odometry did not confirm a complete turn before timeout.");
      else
      {
        const double dt = std::min(0.05, std::chrono::duration<double>(now - scan.last_command).count());
        scan.last_command = now;
        const double rate = std::copysign(max_yaw_rate_,scan.target);
        const double magnitude = std::abs(scan.target);
        scan.command_angle = std::min(magnitude, scan.command_angle + max_yaw_rate_ * dt);
        scan_hold->yaw = std::remainder(scan.start_yaw + std::copysign(scan.command_angle,rate),full_turn);
        if (scan.command_angle < magnitude)
          yaw_yawdot.second = rate;
        if (now - scan.last_feedback >= std::chrono::milliseconds(200))
        {
          scan.feedback(scan.measured_angle);
          scan.last_feedback = now;
        }
        if (scan.command_angle >= magnitude &&
            std::abs(scan.measured_angle - scan.target) <= scan_yaw_tolerance &&
            std::abs(std::remainder(odom_yaw_ - scan_hold->yaw, full_turn)) <= scan_yaw_tolerance)
          finishScan("Yaw turn confirmed by odometry.", true);
      }
    }
    yaw_yawdot.first = scan_hold->yaw;
    pos_f = pos;
  }
  else if (fixed_hold_yaw)
  {
    pos = traj_[0].getControlPoint().col(0);
    pos_f = pos;
    yaw_yawdot.first = *fixed_hold_yaw;
  }
  else if (t_cur < traj_duration_)
  {
    pos = traj_[0].evaluateDeBoorT(t_cur);
    vel = traj_[1].evaluateDeBoorT(t_cur);
    acc = traj_[2].evaluateDeBoorT(t_cur);

    /*** calculate yaw ***/
    yaw_yawdot = first_command ? std::make_pair(last_yaw_, 0.0)
                               : calculate_yaw(t_cur, pos, time_now, time_last_);
    /*** calculate yaw ***/

    double tf = min(traj_duration_, t_cur + 2.0);
    pos_f = traj_[0].evaluateDeBoorT(tf);
  }
  else
  {
    /* hover when finish traj_ */
    pos = traj_[0].evaluateDeBoorT(traj_duration_);
    vel.setZero();
    acc.setZero();

    yaw_yawdot.first = last_yaw_;
    yaw_yawdot.second = 0;

    pos_f = pos;
  }
  time_last_ = time_now;

  cmd.header.stamp = time_now;
  cmd.header.frame_id = "map";
  cmd.trajectory_flag = quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = std::max<int64_t>(0, traj_id_);

  cmd.position.x = pos(0);
  cmd.position.y = pos(1);
  cmd.position.z = pos(2);

  cmd.velocity.x = vel(0);
  cmd.velocity.y = vel(1);
  cmd.velocity.z = vel(2);

  cmd.acceleration.x = acc(0);
  cmd.acceleration.y = acc(1);
  cmd.acceleration.z = acc(2);

  cmd.yaw = yaw_yawdot.first;
  cmd.yaw_dot = yaw_yawdot.second;

  last_yaw_ = cmd.yaw;
  if(execution_diagnostics_enabled_) {
    static SteadyClock::time_point last{};
    static Eigen::Vector3d last_cmd=Eigen::Vector3d::Zero(), last_meas=Eigen::Vector3d::Zero();
    static bool last_fresh=false;
    const auto now=SteadyClock::now();
    if(now-last>=std::chrono::seconds(5)) {
      const bool fresh=freshOdometry();
      const bool prior=last!=SteadyClock::time_point{};
      const char *mode=scan_hold?"SCAN_HOLD":fixed_hold_yaw?"STOP_HOLD":t_cur>=traj_duration_?"ENDPOINT_HOLD":
          traj_[1].getMaxControlPointNorm()<1e-8?"CONSTANT_SPLINE_HOLD":"ACTIVE_SPLINE";
      RCLCPP_INFO(execution_logger,
          "[STATUS] id=%lld mode=%s elapsed=%.3f remaining=%.3f speed=%.5f measured_speed=%.5f tracking_error=%.4f cmd_displacement=%.4f measured_displacement=%.4f",
          static_cast<long long>(traj_id_),mode,t_cur,scan_hold?0.:std::max(0.,traj_duration_-t_cur),
          vel.norm(),fresh?odom_speed:-1.,fresh?(pos-odom_position).norm():-1.,
          prior?(pos-last_cmd).norm():-1.,prior&&fresh&&last_fresh?(odom_position-last_meas).norm():-1.);
      last=now;last_cmd=pos;if(fresh) last_meas=odom_position;last_fresh=fresh;
    }
  }

  if (!px4_offboard_.publishIfCurrent(offboard_generation, true, [&] { pos_cmd_pub->publish(cmd); }))
  {
    px4_offboard_.poll();
    return;
  }
  // Publish read-only timing after the accepted position command, at most 10 Hz.
  const auto eta_now = SteadyClock::now();
  if (local_endpoint_eta_pub && eta_now-last_eta_publish >= std::chrono::milliseconds(100))
  {
    last_eta_publish = eta_now;
    geometry_msgs::msg::PointStamped estimate;
    if (!scan_hold && !fixed_hold_yaw && moving_spline_endpoint && freshOdometry() &&
        px4_offboard_.ready() && std::isfinite(t_cur) && t_cur >= 0.0)
    {
      estimate.header.frame_id = "map";
      estimate.header.stamp = start_time_ + rclcpp::Duration::from_seconds(traj_duration_);
      estimate.point.x = moving_spline_endpoint->x();
      estimate.point.y = moving_spline_endpoint->y();
      estimate.point.z = moving_spline_endpoint->z();
    }
    local_endpoint_eta_pub->publish(estimate);
    // Reuse the executed spline samples. No search or spline evaluation in
    // this telemetry path. SYSTEM_TIME, elapsed, duration, speed bound, Z[].
    if (altitude_pub->get_subscription_count()) {
      AltitudeProfile profile;
      if (!estimate.header.frame_id.empty() && t_cur < traj_duration_) {
        profile.data.reserve(4 + active_path_marker.points.size());
        profile.data = {time_now.seconds(), t_cur, traj_duration_, spline_speed_bound};
        for (const auto &point : active_path_marker.points)
          profile.data.push_back(point.z);
      }
      altitude_pub->publish(profile);
    }
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("traj_server");
  execution_logger = node->get_logger();
  auto log_mode_sub = node->create_subscription<std_msgs::msg::String>(
    "/ngd/log_mode", rclcpp::QoS(1).reliable().transient_local(),
    [node](std_msgs::msg::String::ConstSharedPtr msg) {
      if (msg->data != "normal" && msg->data != "verbose") return;
      auto logger = node->get_logger();
      logger.set_level(msg->data == "verbose" ? rclcpp::Logger::Level::Debug : rclcpp::Logger::Level::Info);
      RCLCPP_INFO(logger, "[LOG_MODE_CHANGED] mode=%s", msg->data.c_str());
    });
  execution_diagnostics_enabled_=node->declare_parameter("traj_server/execution_diagnostics_enabled",true);
  active_path_pub = node->create_publisher<visualization_msgs::msg::Marker>(
      "optimal_list", rclcpp::QoS(1).transient_local());
  active_path_marker.header.frame_id = "map";
  active_path_marker.id = 1000;
  active_path_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  active_path_marker.pose.orientation.w = 1.0;
  active_path_marker.scale.x = 0.075;
  active_path_marker.color.r = 1.0;
  active_path_marker.color.a = 1.0;
  altitude_pub = node->create_publisher<AltitudeProfile>(
      "/ego/execution_altitudes", rclcpp::QoS(1).best_effort());
  local_endpoint_eta_pub = node->create_publisher<geometry_msgs::msg::PointStamped>(
      "/ego/local_endpoint_eta", rclcpp::QoS(1).best_effort());
  px4_offboard_.init(*node, cancelOffboardGoal);

  auto bspline_sub = node->create_subscription<traj_utils::msg::Bspline>(
      "planning/bspline",
      10,
      bsplineCallback);
  auto odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
      "odom_world", 10, odomCallback);
  auto goal_sub = node->create_subscription<traj_utils::msg::GoalBoundary>(
      "/ego/new_goal", 10, newGoalCallback);
  using GoalStatus = ego_planner_interfaces::msg::GoalStatus;
  auto status_sub = node->create_subscription<GoalStatus>(
      "/ego/goal_status", 30, [](const GoalStatus::ConstSharedPtr &status) {
        if (status->stage >= GoalStatus::REACHED)
          new_goal_pending = false;
      });
  pos_cmd_pub = node->create_publisher<quadrotor_msgs::msg::PositionCommand>(
      "/position_cmd",
      50);

  auto cmd_timer = node->create_wall_timer(
      std::chrono::milliseconds(10),
      cmdCallback);

  // Refresh the accepted marker for RViz displays using volatile durability.
  auto marker_timer = node->create_wall_timer(
      std::chrono::seconds(1), [] {
        if (receive_traj_)
          active_path_pub->publish(active_path_marker);
      });

  /* control parameter */
  cmd.kx[0] = pos_gain[0];
  cmd.kx[1] = pos_gain[1];
  cmd.kx[2] = pos_gain[2];

  cmd.kv[0] = vel_gain[0];
  cmd.kv[1] = vel_gain[1];
  cmd.kv[2] = vel_gain[2];

  node->declare_parameter("traj_server/time_forward", -1.0);
  node->get_parameter("traj_server/time_forward", time_forward_);

  max_yaw_rate_ = node->declare_parameter<double>("traj_server/max_yaw_rate", 0.5);
  if (!std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0.0)
  {
    RCLCPP_ERROR(node->get_logger(), "traj_server/max_yaw_rate must be finite and positive (rad/s)");
    rclcpp::shutdown();
    return 1;
  }

  auto scan_server = createScanServer<Scan>(node, "/ego/scan_360",
      [](const Scan::Goal &){ return scan_turn; });
  auto yaw_server = createScanServer<ScanYaw>(node, "/ego/scan_yaw",
      [](const ScanYaw::Goal &goal){ return goal.rotation_rad; });

  last_yaw_ = 0.0;
  last_yaw_dot_ = 0.0;

  rclcpp::sleep_for(std::chrono::seconds(1));

  RCLCPP_INFO(node->get_logger(), "[READY] trajectory server ready.");

  rclcpp::spin(node);
  px4_offboard_.stop();
  pos_cmd_pub.reset();
  active_path_pub.reset();
  local_endpoint_eta_pub.reset();
  altitude_pub.reset();
  active_scan.reset();
  rclcpp::shutdown();

  return 0;
}
