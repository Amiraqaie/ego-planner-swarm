#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include "ego_planner_interfaces/msg/goal_status.hpp"
#include "ego_planner_interfaces/srv/manage_next_waypoint.hpp"
#include <optional>
#include <deque>
#include <limits>
#include "ego_planner/px4_offboard.h"
#include "ego_planner/inflation_escape.h"
#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/srv/get_plan.hpp"
#include "ego_planner_interfaces/srv/preview_goal.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include <vector>
#include "visualization_msgs/msg/marker.hpp"

#include "bspline_opt/bspline_optimizer.h"
#include "plan_env/grid_map.h"
#include "traj_utils/msg/bspline.hpp"
#include "traj_utils/msg/multi_bsplines.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "traj_utils/msg/data_disp.hpp"
#include "ego_planner/planner_manager.h"
#include "traj_utils/planning_visualization.h"
#include <future>
#include <traj_utils/msg/goal_boundary.hpp>
#include <std_msgs/msg/int64.hpp>

using std::vector;

namespace ego_planner
{

  class EGOReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP,
      SEQUENTIAL_START
    };
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFENCE_PATH = 3
    };

    /* planning utils */
    EGOPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    traj_utils::msg::DataDisp data_disp_;
    traj_utils::msg::MultiBsplines multi_bspline_msgs_buf_;

    /* parameters */
    int target_type_; // 1 mannual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoints_[50][3];
    int waypoint_num_, wp_id_;
    double planning_horizen_, planning_horizen_time_;
    double emergency_time_;
    bool flag_realworld_experiment_;
    bool enable_fail_safe_;
    double default_goal_height_ = 1.0;
    bool use_astar_global_{false};
    bool exact_global_goal_{false};
    
    /* planning data */
    bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;
    struct OdometrySample
    {
      Eigen::Vector3d position, velocity;
      Eigen::Quaterniond orientation;
      std::chrono::steady_clock::time_point received;
    };
    std::mutex odometry_mutex_;
    std::optional<OdometrySample> pending_odometry_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> wps_;
    int current_wp_;

    bool flag_escape_emergency_;
    Px4Offboard px4_offboard_;
    // Planner and trajectory server share the host monotonic clock across containers.
    const uint64_t planner_session_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    int64_t goal_reference_traj_id_ = 0;
    std::optional<bool> pending_swarm_publish_;

    EscapeLimits escape_limits_;
    bool escape_enabled_ = false, recovering_ = false;
    std::optional<Eigen::Vector3d> escape_end_;
    std::optional<EscapeSpace::Overlap> escape_contacts_;
    std::chrono::steady_clock::time_point escape_since_, map_received_;
    size_t escape_revision_ = 0;
    double measuredYaw() const;
    bool inflationStart(const GridMap::Ptr &map, const Eigen::Vector3d &p) const;
    std::optional<Eigen::Vector3d> escapePoint(const GridMap::Ptr &map, const Eigen::Vector3d &p) const;
    bool handleEscape();
    void abortEscape(const std::string &reason);
    struct GlobalRequest
    {
      Eigen::Vector3d goal;
      bool restart;
      bool exact;
      bool reroute;
      std::optional<geometry_msgs::msg::PoseStamped> reported_goal;
      std::optional<Eigen::Vector3d> via = std::nullopt;
      bool continuous_replacement = false;
      bool wait_for_stop = false;
      bool after_escape = false;
    };
    std::optional<GlobalRequest> pending_global_goal_;
    std::optional<GlobalTrajData> prepared_continuation_;
    std::chrono::steady_clock::time_point next_handoff_attempt_;
    unsigned int handoff_attempts_ = 0;
    bool nativeHasPredecessor() const;
    bool sampleNativeCommand(LocalTrajData &previous, Eigen::Vector3d &p,
                             Eigen::Vector3d &v, Eigen::Vector3d &a);
    // Former default immediate-mode extension floor: 0.30 s + 0.50 s.
    static constexpr double native_min_extension_horizon_ = 0.30 + 0.50;
    bool retain_safe_trajectory_=true, progress_candidate_check_enabled_=true;
    bool progress_watchdog_enabled_=true, progress_diagnostics_enabled_=true;
    double replan_progress_horizon_=2.0, replan_min_progress_ratio_=0.8;
    double progress_watchdog_window_=3.0, progress_watchdog_min_distance_=0.06;
    double progress_tracking_error_limit_=0.35;
    bool optional_replan_=false, watchdog_replan_=false;
    std::chrono::steady_clock::time_point last_periodic_check_{}, progress_window_start_{};
    Eigen::Vector3d progress_cmd_start_=Eigen::Vector3d::Zero(), progress_odom_start_=Eigen::Vector3d::Zero();
    int64_t progress_goal_id_=-1;
    double referenceProgress(const Eigen::Vector3d &from, const Eigen::Vector3d &to);
    bool safeToRetain(LocalTrajData &old, double elapsed);
    bool periodicReplanNeeded(LocalTrajData &old, double elapsed);
    void monitorProgress(const Eigen::Vector3d &command);
    bool retainAfterFailedOptionalReplan();
    double handoff_validation_budget_ms_ = 20.0;
    int handoff_max_attempts_ = 5;
    int handoff_retry_interval_ms_ = 150;
    std::chrono::steady_clock::time_point replacement_stop_deadline_;
    void fallbackReplacement(GlobalRequest request, const std::string &reason);
    struct GlobalResult
    {
      std::optional<GlobalTrajData> route;
      std::string failure;
      std::vector<std::string> diagnostics;
    };
    using GoalStatus = ego_planner_interfaces::msg::GoalStatus;
    std::future<GlobalResult> global_job_;
    rclcpp::Publisher<GoalStatus>::SharedPtr goal_status_pub_;
    std::optional<geometry_msgs::msg::PoseStamped> active_reported_goal_;
    std::string last_local_goal_status_;
    void reportGoal(const std::optional<geometry_msgs::msg::PoseStamped> &goal,
                    uint8_t stage, const std::string &detail);
    void reportLocalGoal(uint8_t stage, const std::string &detail);
    void reportDiagnostic(const std::optional<geometry_msgs::msg::PoseStamped> &goal,
                          uint8_t stage, const std::string &detail);
    void reportLocalDiagnostics(const std::optional<geometry_msgs::msg::PoseStamped> &goal,
                                bool accepted, const std::string &context);
    std::string last_diagnostic_;
    std::optional<geometry_msgs::msg::PoseStamped> last_diagnostic_goal_;
    std::chrono::steady_clock::time_point last_diagnostic_time_;
    void finishReportedGoal(uint8_t stage, const std::string &detail);
    bool global_job_superseded_ = false;

    using GoalPose = geometry_msgs::msg::PoseStamped;
    std::optional<GoalPose> waypoint_being_passed_;
    bool joined_waypoint_route_ = false;
    std::deque<GoalPose> waypoint_queue_;
    using ManageNext = ego_planner_interfaces::srv::ManageNextWaypoint;
    std::optional<GoalPose> staged_parent_, staged_next_;
    bool staged_locked_ = false;
    rclcpp::Service<ManageNext>::SharedPtr staged_waypoint_service_;
    void manageNextWaypoint(const ManageNext::Request &request, ManageNext::Response &response);
    void cancelStagedWaypoint(const std::string &reason);
    bool isStaged(const std::optional<GoalPose>& goal) const;
    void resetStagedWaypoint();
    bool defer_continuation_until_arrival_ = false;
    void deferContinuation(const GlobalRequest &request, const std::string &reason);
    bool strict_route_waypoint_order_ = true;
    bool strict_route_active_ = false;
    int max_pending_waypoints_ = 20;
    double min_waypoint_separation_ = 0.25;
    double goal_min_distance_ = 0.25, settled_velocity_threshold_ = 0.10;
    double waypoint_passage_tolerance_ = 0.45;
    double waypoint_miss_progress_ = 0.45;
    std::optional<Eigen::Vector3d> passage_previous_odom_;
    std::optional<std::chrono::steady_clock::time_point> passage_odom_received_;
    std::optional<std::chrono::steady_clock::time_point> final_arrival_wait_;
    double final_arrival_timeout_ = 6.0;
    std::optional<std::chrono::steady_clock::time_point> latest_odom_received_;
    double passage_min_distance_ = std::numeric_limits<double>::infinity();
    double active_goal_min_distance_ = std::numeric_limits<double>::infinity();
    std::optional<Eigen::Vector3d> active_goal_previous_odom_;
    std::optional<std::chrono::steady_clock::time_point> active_goal_odom_received_;
    void resetActiveGoalDistance();
    void recordActiveGoalOdometry();
    std::string missedWaypointDetail(double distance) const;
    double passage_projection_time_ = 0.0;
    bool passage_projection_initialized_ = false;
    void dispatchNextWaypoint();
    void clearWaypointQueue(const std::string &reason);
    void resolveWaypointPassage(bool reached, const std::string &detail);
    void resetPassageTracking();
    void recordWaypointOdometry();
    bool canRerouteMission() const;
    void requestWaypointAwareReroute();
    void queueNextWaypoint(GoalPose::ConstSharedPtr goal);
    void cancelNextWaypoint();
    void updateWaypointPassage();
    bool activateContinuation(const GlobalRequest &request, GlobalTrajData route);
    void displayGlobalReference();
    bool publishLocalSpline(uint64_t offboard_generation);
    using PreviewResponse = ego_planner_interfaces::srv::PreviewGoal::Response;
    struct PreviewContext
    {
      GridMap::Ptr map;
      std::optional<Eigen::Vector3d> odometry;
      geometry_msgs::msg::PoseArray::ConstSharedPtr frontiers;
      std::chrono::steady_clock::time_point frontier_received;
    };
    struct PreviewWork
    {
      GoalPose goal;
      double tolerance;
      bool offer_alternative;
      std::function<void(PreviewResponse)> reply;
      SearchAltitude altitude{};
    };
    void enqueuePreview(PreviewWork work);
    void previewLoop();
    void refreshPreviewContext();
    PreviewContext livePreviewContext() const;
    void enqueueGoal(GoalPose::ConstSharedPtr goal, bool handoff = false);
    void enqueueRoute(nav_msgs::msg::Path::ConstSharedPtr route);
    void processLatestGoal();
    using StopReply = std::function<void(const std_srvs::srv::Trigger::Response &)>;
    void enqueueStop(StopReply reply);
    bool processStopRequests();
    double tracking_error_radius_ = 0.65;
    bool cancelIfTrackingLost();
    bool stopAndHold(std::string &message, const std::string &reason = "Canceled by EGO stop request.");
    void publishGoalHeartbeat();

    rclcpp::CallbackGroup::SharedPtr goal_input_group_;
    rclcpp::TimerBase::SharedPtr goal_heartbeat_timer_;
    std::mutex preview_mutex_;
    std::condition_variable preview_ready_;
    std::optional<PreviewWork> pending_preview_;
    PreviewContext preview_context_;
    std::shared_ptr<std::atomic_bool> preview_cancel_;
    size_t preview_map_revision_ = 0;
    std::chrono::steady_clock::time_point next_preview_snapshot_;
    bool preview_stopping_ = false;
    std::thread preview_thread_;

    std::mutex goal_input_mutex_;
    GoalPose::ConstSharedPtr newest_goal_;
    std::vector<StopReply> pending_stops_;
    std::deque<GoalPose> newest_route_tail_;
    std::shared_ptr<std::atomic_bool> local_cancel_ = std::make_shared<std::atomic_bool>(false);
    std::shared_ptr<std::atomic_bool> global_cancel_;
    std::mutex goal_feedback_mutex_;
    std::optional<GoalStatus> current_goal_feedback_;
    std::chrono::steady_clock::time_point feedback_stage_started_;

    void cancelOffboardGoal();

    /* ROS utils */
    rclcpp::Node::SharedPtr node_;
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_, diagnostics_timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr flight_trace_;
    rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr trace_cmd_sub_;
    quadrotor_msgs::msg::PositionCommand::ConstSharedPtr trace_cmd_;
    std::optional<Eigen::Vector3d> last_trace_cmd_, last_trace_odom_;
    void traceFlight();

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_3d_sub_, floor_handoff_sub_;
    int64_t last_stop_ns_ = 0;  // protected by goal_input_mutex_
    rclcpp::Subscription<GoalPose>::SharedPtr next_waypoint_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr route_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_next_waypoint_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::CallbackGroup::SharedPtr odometry_group_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr frontier_centers_sub_;
    geometry_msgs::msg::PoseArray::ConstSharedPtr frontier_centers_;
    std::chrono::steady_clock::time_point frontier_received_;
    rclcpp::Service<nav_msgs::srv::GetPlan>::SharedPtr goal_preview_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
    rclcpp::Service<ego_planner_interfaces::srv::PreviewGoal>::SharedPtr goal_check_service_;
    rclcpp::Subscription<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_sub_;
    rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;

    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr replan_pub_;
    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr new_pub_;
    rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<traj_utils::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_pub_;
    rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos, std::optional<double> hold_yaw = std::nullopt);                          // front-end and back-end method
    void refreshOdometry();
    bool hasFreshHoldOdometry() const;
    bool resolveCloseStandaloneGoal();
    bool commandReplacementHold();
    bool planFromGlobalTraj(const int trial_times = 1);
    bool planFromCurrentTraj(const int trial_times = 1);

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void readGivenWps();
    void planNextWaypoint(const Eigen::Vector3d next_wp, bool restart = false, bool exact = false);
    void getLocalTarget();
    void requestGlobalReference(GlobalRequest request);
    void pollGlobalReference();
    void activateGlobalReference(const GlobalRequest &request, GlobalTrajData route);
    nav_msgs::msg::Path previewGoal(const PreviewContext &context, const GoalPose &goal,
                                    double tolerance, std::string &rejection_reason,
                                    std::string &frontier_status, uint8_t *suggestion_type = nullptr,
                                    SearchAltitude altitude = {}, bool *no_route_in_band = nullptr);
    bool globalPathBlocked();

    /* ROS functions */
    void execFSMCallback();
    void checkCollisionCallback();
    void waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg, bool explicit_z);
    void triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg);
    void odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg);
    void swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg);
    void BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline> &msg);

    bool checkCollision();
    void publishSwarmTrajs(bool startup_pub);
    double goal_z_valid_min_;
    rclcpp::Publisher<traj_utils::msg::GoalBoundary>::SharedPtr new_goal_pub_;

  public:
    EGOReplanFSM(/* args */)
    {
    }
    ~EGOReplanFSM();

    void init(rclcpp::Node::SharedPtr &node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner

#endif
