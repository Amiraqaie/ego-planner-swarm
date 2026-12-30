
#include <ego_planner/ego_replan_fsm.h>
#include <limits>
#include <map>
#include <stdexcept>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ego_planner
{

  void EGOReplanFSM::init(rclcpp::Node::SharedPtr &node)
  {
    node_ = node;
    
    escape_enabled_ = node_->declare_parameter("fsm/enable_inflation_escape", true);
    auto &e = escape_limits_;
    e.radius = node_->declare_parameter("fsm/escape_search_radius", e.radius);
    e.speed = node_->declare_parameter("fsm/escape_max_velocity", e.speed);
    e.acceleration = node_->declare_parameter("fsm/escape_max_acceleration", e.acceleration);
    e.extra = node_->declare_parameter("fsm/escape_extra_clearance", e.extra);
    e.timeout = node_->declare_parameter("fsm/escape_timeout", e.timeout);
    e.body = node_->declare_parameter("fsm/escape_body_radius", e.body);
    e.tracking_error_radius = node_->declare_parameter("fsm/escape_tracking_error_radius", e.tracking_error_radius);
    e.arrival_tolerance = node_->declare_parameter("fsm/escape_arrival_tolerance", e.arrival_tolerance);
    e.settled_velocity = node_->declare_parameter("fsm/escape_settled_velocity", e.settled_velocity);
    e.odom_timeout = node_->declare_parameter("fsm/escape_odom_timeout", e.odom_timeout);
    e.map_timeout = node_->declare_parameter("fsm/escape_map_timeout", e.map_timeout);
    e.settling_timeout = node_->declare_parameter("fsm/escape_settling_timeout", e.settling_timeout);
    for (double v : {e.radius,e.speed,e.acceleration,e.extra,e.timeout,e.body,
                     e.tracking_error_radius,e.arrival_tolerance,e.settled_velocity,
                     e.odom_timeout,e.map_timeout,e.settling_timeout})
      if (!std::isfinite(v) || v <= 0)
        throw std::invalid_argument("Escape parameters must be finite and positive");
    if (e.body < 0.16 || e.body > 1 || e.radius > 3)
      throw std::invalid_argument("Invalid escape envelope or search radius");

    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;

    node_->declare_parameter("fsm/flight_type", -1);
    node_->declare_parameter("fsm/thresh_replan_time", -1.0);
    node_->declare_parameter("fsm/thresh_no_replan_meter", -1.0);
    node_->declare_parameter("fsm/planning_horizon", -1.0);
    node_->declare_parameter("fsm/planning_horizen_time", -1.0);
    node_->declare_parameter("fsm/emergency_time", 1.0);
    node_->declare_parameter("fsm/realworld_experiment", false);
    node_->declare_parameter("fsm/fail_safe", true);
    retain_safe_trajectory_=node_->declare_parameter("fsm/retain_safe_trajectory", true);
    progress_candidate_check_enabled_=node_->declare_parameter("fsm/progress_candidate_check_enabled", true);
    progress_watchdog_enabled_=node_->declare_parameter("fsm/progress_watchdog_enabled", true);
    progress_diagnostics_enabled_=node_->declare_parameter("fsm/progress_diagnostics_enabled", true);
    replan_progress_horizon_=node_->declare_parameter("fsm/replan_progress_horizon", 2.0);
    replan_min_progress_ratio_=node_->declare_parameter("fsm/replan_min_progress_ratio", 0.8);
    progress_watchdog_window_=node_->declare_parameter("fsm/progress_watchdog_window", 3.0);
    progress_watchdog_min_distance_=node_->declare_parameter("fsm/progress_watchdog_min_distance", 0.06);
    tracking_error_radius_ = node_->declare_parameter("fsm/tracking_error_radius", 0.65);
    if (!std::isfinite(tracking_error_radius_) || tracking_error_radius_ <= 0.)
      throw std::invalid_argument("Tracking error radius must be finite and positive");
    progress_tracking_error_limit_=node_->declare_parameter("fsm/progress_tracking_error_limit", 0.35);
    if(!std::isfinite(replan_progress_horizon_) || replan_progress_horizon_<=0 || replan_progress_horizon_>5 ||
       !std::isfinite(replan_min_progress_ratio_) || replan_min_progress_ratio_<0 || replan_min_progress_ratio_>1 ||
       !std::isfinite(progress_watchdog_window_) || progress_watchdog_window_<1 ||
       !std::isfinite(progress_watchdog_min_distance_) || progress_watchdog_min_distance_<0 ||
       !std::isfinite(progress_tracking_error_limit_) || progress_tracking_error_limit_<=0)
      throw std::invalid_argument("Invalid progress parameters");
    handoff_validation_budget_ms_ = node_->declare_parameter("fsm/handoff_validation_budget_ms", 20.0);
    handoff_max_attempts_ = node_->declare_parameter("fsm/handoff_max_attempts", 5);
    handoff_retry_interval_ms_ = node_->declare_parameter("fsm/handoff_retry_interval_ms", 150);
    if (!std::isfinite(handoff_validation_budget_ms_) || handoff_validation_budget_ms_ <= 0.0 ||
        handoff_validation_budget_ms_ > 100.0 ||
        handoff_max_attempts_ < 1 || handoff_max_attempts_ > 10 ||
        handoff_retry_interval_ms_ < 0 || handoff_retry_interval_ms_ > 1000)
      throw std::invalid_argument("Invalid continuation validation/retry parameters");
    node_->declare_parameter("fsm/default_goal_height", 1.0);
    node_->get_parameter("fsm/default_goal_height", default_goal_height_);
    node_->declare_parameter("fsm/goal_topic", std::string("/move_base_simple/goal"));
    const auto goal_3d_topic = node_->declare_parameter<std::string>("fsm/goal_3d_topic", "/ego/goal_pose_3d");
    node_->declare_parameter("fsm/goal_z_valid_min", 0.1);
    node_->declare_parameter("fsm/use_astar_global", false);
    node_->declare_parameter("fsm/goal_preview_timeout_ms", 1000);
    node_->declare_parameter("fsm/goal_suggestion_search_free_voxels", true);
    node_->declare_parameter("fsm/goal_suggestion_max_candidates", 20);
    node_->declare_parameter("fsm/goal_suggestion_max_z_difference", 0.5);
    std::string goal_topic;

    node_->get_parameter("fsm/use_astar_global", use_astar_global_);
    node_->get_parameter("fsm/goal_topic", goal_topic);
    node_->get_parameter("fsm/goal_z_valid_min", goal_z_valid_min_);
    node_->get_parameter("fsm/flight_type", target_type_);
    node_->get_parameter("fsm/thresh_replan_time", replan_thresh_);
    node_->get_parameter("fsm/thresh_no_replan_meter", no_replan_thresh_);
    node_->get_parameter("fsm/planning_horizon", planning_horizen_);
    node_->get_parameter("fsm/planning_horizen_time", planning_horizen_time_);
    node_->get_parameter("fsm/emergency_time", emergency_time_);
    node_->get_parameter("fsm/realworld_experiment", flag_realworld_experiment_);
    node_->get_parameter("fsm/fail_safe", enable_fail_safe_);

    have_trigger_ = !flag_realworld_experiment_;

    node_->declare_parameter("fsm/waypoint_num", -1);
    node_->get_parameter("fsm/waypoint_num", waypoint_num_);

    for (int i = 0; i < waypoint_num_; i++)
    {
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);

      node_->get_parameter("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2]);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));

    planner_manager_.reset(new EGOPlannerManager);

    planner_manager_->initPlanModules(node_, visualization_);
    strict_route_waypoint_order_ = node_->declare_parameter("fsm/strict_route_waypoint_order", true);
    min_waypoint_separation_ = node_->declare_parameter("fsm/min_waypoint_separation", 0.25);
    goal_min_distance_ = node_->declare_parameter("fsm/goal_min_distance", 0.25);
    settled_velocity_threshold_ = node_->declare_parameter("fsm/settled_velocity_threshold", 0.10);
    if (!std::isfinite(goal_min_distance_) || goal_min_distance_ <= 0 ||
        !std::isfinite(settled_velocity_threshold_) || settled_velocity_threshold_ <= 0)
      throw std::invalid_argument("Goal distance and settled velocity threshold must be positive");
    waypoint_passage_tolerance_ = node_->declare_parameter("fsm/waypoint_passage_tolerance", 0.45);
    waypoint_miss_progress_ = node_->declare_parameter("fsm/waypoint_miss_progress", 0.45);
    max_pending_waypoints_ = node_->declare_parameter("fsm/max_pending_waypoints", 20);
    final_arrival_timeout_ = node_->declare_parameter("fsm/final_arrival_timeout", 6.0);
    if (!std::isfinite(min_waypoint_separation_) || min_waypoint_separation_ <= 0.0 ||
        !std::isfinite(waypoint_passage_tolerance_) || waypoint_passage_tolerance_ <= 0.0 ||
        !std::isfinite(waypoint_miss_progress_) || waypoint_miss_progress_ <= 0.0 ||
        max_pending_waypoints_ < 1 || !std::isfinite(final_arrival_timeout_) ||
        final_arrival_timeout_ <= 0.0)
      throw std::invalid_argument("Invalid waypoint passage or queue parameters");

    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    px4_offboard_.init(*node_, [this]() { cancelOffboardGoal(); });

    /* callback*/
    // Default callback group: read the same grid and FSM state as recovery.
    flight_trace_ = node_->create_publisher<std_msgs::msg::String>("/ego/flight_trace", rclcpp::SensorDataQoS());
    diagnostics_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this]{ traceFlight(); });
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&EGOReplanFSM::execFSMCallback, this));

    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&EGOReplanFSM::checkCollisionCallback, this));

    odometry_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions odometry_options;
    odometry_options.callback_group = odometry_group_;
    // Keep commands fresh even when a large OctoMap blocks the FSM group.
    trace_cmd_sub_ = node_->create_subscription<quadrotor_msgs::msg::PositionCommand>(
        "/position_cmd", rclcpp::SensorDataQoS().keep_last(1),
        [this](quadrotor_msgs::msg::PositionCommand::ConstSharedPtr cmd){ std::atomic_store(&trace_cmd_, cmd); },
        odometry_options);
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "odom_world",
        1,
        [this](const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
        {
          this->odometryCallback(msg);
        }, odometry_options);
    // std::bind(&EGOReplanFSM::odometryCallback, this, std::placeholders::_1));

    if (planner_manager_->pp_.drone_id >= 1)
    {
      string sub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("_planning/swarm_trajs");
      swarm_trajs_sub_ = node_->create_subscription<traj_utils::msg::MultiBsplines>(
          sub_topic_name,
          10,
          [this](const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
          {
            this->swarmTrajsCallback(msg);
          });
    }

    // ros2 中topic名字中不能出现负号，单机id是-1需要处理
    // string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    string pub_topic_name;
    if (planner_manager_->pp_.drone_id <= -1)
    {
      RCLCPP_INFO(node_->get_logger(), "single drone:%d", planner_manager_->pp_.drone_id);
      pub_topic_name = string("/drone_") + "single" + string("_planning/swarm_trajs");
    }else
    {
      pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    }
    
    swarm_trajs_pub_ = node_->create_publisher<traj_utils::msg::MultiBsplines>(pub_topic_name, 10);
    goal_status_pub_ = node_->create_publisher<GoalStatus>("/ego/goal_status", 30);
    new_goal_pub_ = node_->create_publisher<traj_utils::msg::GoalBoundary>("/ego/new_goal", 10);
    broadcast_bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/broadcast_bspline_from_planner", 10);
    broadcast_bspline_sub_ = node_->create_subscription<traj_utils::msg::Bspline>(
        "planning/broadcast_bspline_to_planner",
        100,
        [this](const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
        {
          this->BroadcastBsplineCallback(msg);
        });

    bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<traj_utils::msg::DataDisp>("planning/data_display", 100);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      frontier_centers_sub_ = node_->create_subscription<geometry_msgs::msg::PoseArray>(
          "/frontier/centers", 1,
          [this](geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
          {
            frontier_centers_ = std::move(msg);
            frontier_received_ = std::chrono::steady_clock::now();
          });
      goal_input_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      goal_heartbeat_timer_ = node_->create_wall_timer(std::chrono::seconds(3),
          std::bind(&EGOReplanFSM::publishGoalHeartbeat, this), goal_input_group_);
      goal_preview_service_ = node_->create_service<nav_msgs::srv::GetPlan>(
          "/ego/preview_goal",
          [this](rclcpp::Service<nav_msgs::srv::GetPlan>::SharedPtr service,
                 std::shared_ptr<rmw_request_id_t> id,
                 nav_msgs::srv::GetPlan::Request::SharedPtr request)
          {
            enqueuePreview({request->goal, request->tolerance, false,
                [service, id](PreviewResponse result) {
                  nav_msgs::srv::GetPlan::Response response;
                  response.plan = std::move(result.plan);
                  service->send_response(*id, response);
                }});
          }, rmw_qos_profile_services_default, goal_input_group_);
      goal_check_service_ = node_->create_service<ego_planner_interfaces::srv::PreviewGoal>(
          "/ego/check_goal",
          [this](rclcpp::Service<ego_planner_interfaces::srv::PreviewGoal>::SharedPtr service,
                 std::shared_ptr<rmw_request_id_t> id,
                 ego_planner_interfaces::srv::PreviewGoal::Request::SharedPtr request)
          {
            enqueuePreview({request->goal, request->tolerance, true,
                [service, id](PreviewResponse response) { service->send_response(*id, response); },
                {request->restrict_altitude, request->min_z, request->max_z}});
          }, rmw_qos_profile_services_default, goal_input_group_);
      stop_service_ = node_->create_service<std_srvs::srv::Trigger>(
          "/ego/stop",
          [this](rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service,
                 std::shared_ptr<rmw_request_id_t> id,
                 std_srvs::srv::Trigger::Request::SharedPtr) {
            enqueueStop([service, id](const std_srvs::srv::Trigger::Response &response) {
              auto result = response;
              service->send_response(*id, result);
            });
          }, rmw_qos_profile_services_default, goal_input_group_);
      preview_thread_ = std::thread(&EGOReplanFSM::previewLoop, this);
      waypoint_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          goal_topic,        // was "/move_base_simple/goal"
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->waypointCallback(msg, false);
          });
      rclcpp::SubscriptionOptions goal_options;
      goal_options.callback_group = goal_input_group_;
      waypoint_3d_sub_ = node_->create_subscription<GoalPose>(
          goal_3d_topic, 1, [this](GoalPose::ConstSharedPtr goal) { enqueueGoal(goal); },
          goal_options);
      floor_handoff_sub_ = node_->create_subscription<GoalPose>(
          "/ego/floor_handoff_pose", 1,
          [this](GoalPose::ConstSharedPtr goal) { enqueueGoal(goal, true); },
          goal_options);
      route_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
          "/ego/route", 1, std::bind(&EGOReplanFSM::enqueueRoute, this, std::placeholders::_1),
          goal_options);
      next_waypoint_sub_ = node_->create_subscription<GoalPose>(
          "/ego/next_waypoint", 1,
          [this](GoalPose::ConstSharedPtr goal) { queueNextWaypoint(std::move(goal)); });
      staged_waypoint_service_ = node_->create_service<ManageNext>(
          "/ego/manage_next_waypoint",
          [this](ManageNext::Request::SharedPtr request, ManageNext::Response::SharedPtr response) {
            manageNextWaypoint(*request, *response);
          });
      cancel_next_waypoint_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
          "/ego/cancel_next_waypoint", 1,
          [this](std_msgs::msg::Empty::ConstSharedPtr) { cancelNextWaypoint(); });
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/traj_start_trigger",
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->triggerCallback(msg);
          });

      RCLCPP_INFO(node_->get_logger(), "Wait for 1 second.");
      int count = 0;
      while (rclcpp::ok() && count++ < 1000)
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      RCLCPP_WARN(node_->get_logger(), "Waiting for trigger from [n3ctrl] from RC");

      while (rclcpp::ok() && (!have_odom_ || !have_trigger_))
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      readGivenWps();
    }
    else
      RCLCPP_ERROR(node_->get_logger(),"[CONFIG_INVALID] target_type=%d",target_type_);
  }

  void EGOReplanFSM::readGivenWps()

  {
    if (waypoint_num_ <= 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];
    }

    // 用 visualization_->displayGoalPoint() 方法对waypoint进行可视化
    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // plan first global waypoint
    wp_id_ = 0;
    planNextWaypoint(wps_[wp_id_]);
  }

  void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp, bool restart, bool exact)
  {
    requestGlobalReference({next_wp, restart, exact, false, std::nullopt});
  }

  EGOReplanFSM::~EGOReplanFSM()
  {
    {
      std::lock_guard<std::mutex> lock(preview_mutex_);
      preview_stopping_ = true;
      if (preview_cancel_)
        preview_cancel_->store(true);
    }
    preview_ready_.notify_one();
    if (preview_thread_.joinable())
      preview_thread_.join();
    if (global_cancel_)
      global_cancel_->store(true);
    if (global_job_.valid())
      global_job_.wait();
  }

  void EGOReplanFSM::enqueuePreview(PreviewWork work)
  {
    std::optional<PreviewWork> superseded;
    {
      std::lock_guard<std::mutex> lock(preview_mutex_);
      if (preview_cancel_)
        preview_cancel_->store(true);
      superseded = std::exchange(pending_preview_, std::move(work));
    }
    preview_ready_.notify_one();
    if (superseded)
    {
      PreviewResponse response;
      response.rejection_reason = "This check was replaced by a newer goal.";
      try
      {
        superseded->reply(std::move(response));
      }
      catch (const std::exception &error)
      {
        RCLCPP_WARN(node_->get_logger(), "Could not answer superseded goal preview: %s", error.what());
      }
    }
  }

  void EGOReplanFSM::previewLoop()
  {
    for (;;)
    {
      PreviewContext context;
      std::shared_ptr<std::atomic_bool> cancel;
      std::optional<PreviewWork> work;
      {
        std::unique_lock<std::mutex> lock(preview_mutex_);
        preview_ready_.wait(lock, [this] { return preview_stopping_ || pending_preview_.has_value(); });
        if (preview_stopping_)
          return;
        work = std::exchange(pending_preview_, std::nullopt);
        cancel = preview_cancel_ = std::make_shared<std::atomic_bool>(false);
        context = preview_context_;
      }
      PreviewResponse response;
      try
      {
        if (context.map)
          context.map->setSearchCancellation(cancel);
        response.plan = previewGoal(context, work->goal, work->tolerance,
            response.rejection_reason, response.frontier_status,
            work->offer_alternative ? &response.suggestion_type : nullptr,
            work->altitude, &response.no_route_in_band);
      }
      catch (const std::exception &error)
      {
        response.rejection_reason = "EGO could not check this goal. Try again.";
        RCLCPP_WARN(node_->get_logger(), "Goal preview failed: %s", error.what());
      }
      if (context.map)
        context.map->setSearchCancellation(nullptr);

      bool stopping;
      {
        std::lock_guard<std::mutex> lock(preview_mutex_);
        if (cancel->load())
        {
          response = PreviewResponse();
          response.rejection_reason = "This check was replaced by a newer goal.";
        }
        preview_cancel_.reset();
        stopping = preview_stopping_;
      }
      if (stopping)
        return;
      try
      {
        work->reply(std::move(response));
      }
      catch (const std::exception &error)
      {
        RCLCPP_WARN(node_->get_logger(), "Could not send goal preview: %s", error.what());
      }
    }
  }

  EGOReplanFSM::PreviewContext EGOReplanFSM::livePreviewContext() const
  {
    return {planner_manager_->grid_map_, have_odom_ ? std::optional(odom_pos_) : std::nullopt,
            frontier_centers_, frontier_received_};
  }

  void EGOReplanFSM::refreshPreviewContext()
  {
    if (!goal_input_group_)
      return;
    auto next = livePreviewContext();
    const auto now = std::chrono::steady_clock::now();
    GridMap::Ptr previous;
    {
      std::lock_guard<std::mutex> lock(preview_mutex_);
      previous = preview_context_.map;
    }
    const auto revision = next.map->planningRevision();
    if ((!previous || revision != preview_map_revision_) && now >= next_preview_snapshot_)
    {
      next_preview_snapshot_ = now + std::chrono::milliseconds(250);
      try
      {
        next.map = next.map->planningSnapshot();
        preview_map_revision_ = revision;
      }
      catch (const std::bad_alloc &)
      {
        next.map.reset();
        RCLCPP_ERROR(node_->get_logger(), "Cannot allocate a goal-preview map snapshot");
      }
    }
    else
      next.map = std::move(previous);

    std::lock_guard<std::mutex> lock(preview_mutex_);
    preview_context_ = std::move(next);
  }

  void EGOReplanFSM::enqueueGoal(GoalPose::ConstSharedPtr goal, bool handoff)
  {
    const auto & p = goal->pose.position;
    if (goal->header.frame_id != "map" || !std::isfinite(p.x) ||
        !std::isfinite(p.y) || !std::isfinite(p.z))
    {
      reportGoal(*goal, GoalStatus::REJECTED, "Use finite goal coordinates in the map frame.");
      return;
    }

    std::lock_guard<std::mutex> lock(goal_input_mutex_);
    // A service request can overtake a goal on a different DDS channel.
    // Only the moving floor handoff uses a SYSTEM_TIME send timestamp.
    if (handoff) {
      const auto sent = int64_t(goal->header.stamp.sec) * 1000000000LL + goal->header.stamp.nanosec;
      const auto now = rclcpp::Clock().now().nanoseconds();
      if (!pending_stops_.empty() || sent <= last_stop_ns_ || sent > now ||
          now - sent > 250000000LL) {
        reportGoal(*goal, GoalStatus::REJECTED, "Expired floor handoff or stop pending.");
        return;
      }
    }
    if (newest_goal_)
      reportGoal(*newest_goal_, GoalStatus::CANCELED, "Replaced by a newer goal.");
    for (const auto &queued : newest_route_tail_)
      reportGoal(queued, GoalStatus::CANCELED, "Replaced by a newer goal.");
    newest_route_tail_.clear();
    reportGoal(*goal, GoalStatus::QUEUED, "Goal received. Preparing to check a safe route.");
    newest_goal_ = std::move(goal);
    local_cancel_->store(true);
    if (global_cancel_)
      global_cancel_->store(true);
  }

  void EGOReplanFSM::enqueueRoute(nav_msgs::msg::Path::ConstSharedPtr route)
  {
    if (route->poses.empty())
    {
      RCLCPP_WARN(node_->get_logger(), "Empty route ignored.");
      return;
    }
    const auto reject = [&](const std::string &reason) {
      for (const auto &goal : route->poses)
        reportGoal(goal, GoalStatus::REJECTED, reason);
    };
    if (route->header.frame_id != "map" ||
        route->poses.size() - 1 > static_cast<size_t>(max_pending_waypoints_))
    {
      reject("Route must use map frame and fit within EGO's waypoint queue limit.");
      return;
    }
    std::optional<Eigen::Vector3d> previous;
    for (const auto &goal : route->poses)
    {
      const auto &p = goal.pose.position;
      const Eigen::Vector3d position(p.x, p.y, p.z);
      if (goal.header.frame_id != "map" || !position.allFinite() ||
          (previous && (position - *previous).norm() < min_waypoint_separation_))
      {
        reject("Route contains an invalid pose or adjacent waypoints that are too close.");
        return;
      }
      previous = position;
    }
    std::lock_guard<std::mutex> lock(goal_input_mutex_);
    if (newest_goal_)
      reportGoal(*newest_goal_, GoalStatus::CANCELED, "Replaced by a newer route.");
    for (const auto &goal : newest_route_tail_)
      reportGoal(goal, GoalStatus::CANCELED, "Replaced by a newer route.");
    newest_goal_ = std::make_shared<GoalPose>(route->poses.front());
    newest_route_tail_.assign(route->poses.begin() + 1, route->poses.end());
    reportGoal(*newest_goal_, GoalStatus::QUEUED, "Route received. Preparing the first waypoint.");
    for (const auto &goal : newest_route_tail_)
      reportGoal(goal, GoalStatus::QUEUED, "Waypoint stored in the mission queue.");
    local_cancel_->store(true);
    if (global_cancel_)
      global_cancel_->store(true);
  }

  void EGOReplanFSM::processLatestGoal()
  {
    GoalPose::ConstSharedPtr goal;
    std::deque<GoalPose> tail;
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      goal = std::exchange(newest_goal_, nullptr);
      if (goal)
      {
        tail.swap(newest_route_tail_);
        local_cancel_->store(false);
      }
    }
    if (goal)
    {
      clearWaypointQueue("Replaced by a newer primary goal.");
      strict_route_active_ = strict_route_waypoint_order_ && !tail.empty();
      resetPassageTracking();
      reportGoal(waypoint_being_passed_, GoalStatus::CANCELED, "The active route was replaced by a new goal.");
      waypoint_being_passed_.reset();
      planner_manager_->global_data_.via_waypoint_.reset();
      if (pending_global_goal_ && !pending_global_goal_->reroute)
        reportGoal(pending_global_goal_->reported_goal, GoalStatus::CANCELED, "Replaced by a newer goal.");
      pending_global_goal_.reset();
      prepared_continuation_.reset();
      global_job_superseded_ = global_job_.valid();
      waypointCallback(goal, true);
      // Do not install the tail if the primary goal was rejected at intake.
      if ((pending_global_goal_ && pending_global_goal_->reported_goal == std::optional<GoalPose>(*goal)) ||
          active_reported_goal_ == std::optional<GoalPose>(*goal))
        waypoint_queue_.swap(tail);
      else
        for (const auto &queued : tail)
          reportGoal(queued, GoalStatus::CANCELED, "Route's first waypoint was rejected.");
    }
  }

  void EGOReplanFSM::queueNextWaypoint(GoalPose::ConstSharedPtr goal)
  {
    px4_offboard_.poll();
    const auto &p = goal->pose.position;
    const Eigen::Vector3d target(p.x, p.y, p.z);
    if (goal->header.frame_id != "map" || !target.allFinite())
    {
      reportGoal(*goal, GoalStatus::REJECTED, "Send a finite next waypoint in the map frame.");
      return;
    }
    const bool starting = pending_global_goal_ && !pending_global_goal_->reroute &&
        !pending_global_goal_->via && pending_global_goal_->reported_goal;
    if ((!starting && (!active_reported_goal_ || !have_target_)) || !px4_offboard_.ready())
    {
      const char *reason = !px4_offboard_.ready() ? "PX4 Offboard is not ready." :
          !have_target_ ? "No active flight target." : "No active reported goal.";
      reportGoal(*goal, GoalStatus::REJECTED, reason);
      RCLCPP_WARN(node_->get_logger(), "Next waypoint rejected: %s FSM=%d queue=%zu",
                  reason, static_cast<int>(exec_state_), waypoint_queue_.size());
      return;
    }
    if (staged_next_)
    {
      reportGoal(*goal, GoalStatus::REJECTED, "Trav owns the replaceable next waypoint; cancel it before manual queueing.");
      return;
    }
    const size_t preparing = pending_global_goal_ && pending_global_goal_->via &&
        !pending_global_goal_->reroute ? 1 : 0;
    if (waypoint_queue_.size() + preparing >= static_cast<size_t>(max_pending_waypoints_))
    {
      reportGoal(*goal, GoalStatus::REJECTED, "Waypoint queue is full.");
      return;
    }
    Eigen::Vector3d previous = end_pt_;
    if (!waypoint_queue_.empty())
    {
      const auto &q = waypoint_queue_.back().pose.position;
      previous = Eigen::Vector3d(q.x, q.y, q.z);
    }
    else if (pending_global_goal_ && !pending_global_goal_->reroute)
      previous = pending_global_goal_->goal;
    if ((target - previous).norm() < min_waypoint_separation_)
    {
      reportGoal(*goal, GoalStatus::REJECTED, "Next waypoint is too close to the preceding waypoint.");
      return;
    }
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (newest_goal_)
      {
        reportGoal(*goal, GoalStatus::REJECTED, "A new primary goal is waiting to be processed.");
        return;
      }
    }
    waypoint_queue_.push_back(*goal);
    reportGoal(*goal, GoalStatus::QUEUED, "Waypoint stored in the mission queue.");
    RCLCPP_INFO(node_->get_logger(), "Waypoint queued: size=%zu", waypoint_queue_.size());
  }

  bool EGOReplanFSM::isStaged(const std::optional<GoalPose>& goal) const
  {
    return staged_next_ && goal && *staged_next_ == *goal;
  }

  void EGOReplanFSM::resetStagedWaypoint()
  {
    staged_parent_.reset();
    staged_next_.reset();
    staged_locked_ = false;
  }

  void EGOReplanFSM::cancelStagedWaypoint(const std::string &reason)
  {
    if (!staged_next_) return;
    const auto old = *staged_next_;
    waypoint_queue_.erase(std::remove(waypoint_queue_.begin(), waypoint_queue_.end(), old),
                          waypoint_queue_.end());
    if (pending_global_goal_ && !pending_global_goal_->reroute &&
        isStaged(pending_global_goal_->reported_goal))
    {
      pending_global_goal_.reset();
      prepared_continuation_.reset();
      global_job_superseded_ = global_job_.valid();
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (global_cancel_) global_cancel_->store(true);
    }
    defer_continuation_until_arrival_ = false;
    resetStagedWaypoint();
    reportGoal(old, GoalStatus::CANCELED, reason);
  }

  void EGOReplanFSM::manageNextWaypoint(const ManageNext::Request &request,
                                       ManageNext::Response &response)
  {
    const auto fail = [&](const char *reason) { response.message = reason; };
    px4_offboard_.poll();
    if (request.operation == ManageNext::Request::CANCEL)
    {
      if (staged_parent_ && *staged_parent_ == request.active_goal &&
          isStaged(request.next_goal))
        cancelStagedWaypoint("Trav replaceable continuation canceled.");
      else { fail("No matching staged waypoint."); return; }
      response.accepted = true;
      response.message = "Canceled.";
      return;
    }
    if (!px4_offboard_.ready() || recovering_ || !have_target_ ||
        !active_reported_goal_ || *active_reported_goal_ != request.active_goal ||
        (exec_state_ != EXEC_TRAJ && exec_state_ != REPLAN_TRAJ) ||
        planner_manager_->global_data_.via_waypoint_)
    { fail("Exact active flight is unavailable for staging."); return; }
    if (request.operation == ManageNext::Request::LOCK)
    {
      if (!staged_parent_ || *staged_parent_ != request.active_goal ||
          !isStaged(request.next_goal))
      { fail("No matching staged waypoint to lock."); return; }
      staged_locked_ = true;
      response.accepted = true;
      response.message = "Locked; continuation may now activate.";
      RCLCPP_INFO(node_->get_logger(), "[TRAV_NEXT_LOCKED]");
      return;
    }
    if (request.operation != ManageNext::Request::STAGE)
    { fail("Unknown operation."); return; }
    if (staged_locked_)
    { fail("The current next waypoint is already locked."); return; }
    const auto &p = request.next_goal.pose.position;
    const Eigen::Vector3d target(p.x, p.y, p.z);
    if (request.next_goal.header.frame_id != "map" || !target.allFinite() ||
        (target-end_pt_).norm() < min_waypoint_separation_)
    { fail("Invalid or too-close next waypoint."); return; }
    // Never overwrite manual/other route entries or interfere with rerouting.
    if (strict_route_active_ ||
        std::any_of(waypoint_queue_.begin(), waypoint_queue_.end(),
            [&](const GoalPose& goal){return !isStaged(goal);}) ||
        (pending_global_goal_ && (pending_global_goal_->reroute ||
                                 !isStaged(pending_global_goal_->reported_goal))))
    { fail("An unrelated queue or planner request is active."); return; }
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (newest_goal_ || !pending_stops_.empty())
      { fail("A primary goal or stop is pending."); return; }
    }
    if (isStaged(request.next_goal))
    {
      response.accepted = true;
      response.message = "Already staged.";
      return;
    }
    cancelStagedWaypoint("Trav replaced its staged next waypoint.");
    staged_parent_ = request.active_goal;
    staged_next_ = request.next_goal;
    waypoint_queue_.push_back(request.next_goal);
    reportGoal(request.next_goal, GoalStatus::QUEUED, "Trav replaceable next waypoint staged.");
    response.accepted = true;
    response.message = "Staged; activation gated until lock.";
    RCLCPP_INFO(node_->get_logger(), "[TRAV_NEXT_STAGED] x=%.3f y=%.3f z=%.3f", p.x,p.y,p.z);
  }

  void EGOReplanFSM::dispatchNextWaypoint()
  {
    if (waypoint_queue_.empty() || pending_global_goal_ || global_job_.valid() ||
        planner_manager_->global_data_.via_waypoint_ || !px4_offboard_.ready())
      return;
    const bool running = have_target_ && active_reported_goal_ &&
        (exec_state_ == EXEC_TRAJ || exec_state_ == REPLAN_TRAJ);
    const bool idle = !have_target_ && exec_state_ == WAIT_TARGET;
    if (idle && isStaged(waypoint_queue_.front()) && !staged_locked_) return;
    if ((!running && !idle) || (running && defer_continuation_until_arrival_))
      return;
    if (idle)
      defer_continuation_until_arrival_ = false;
    if (local_cancel_->load())
      return;
    const auto goal = waypoint_queue_.front();
    waypoint_queue_.pop_front();
    const auto &p = goal.pose.position;
    const Eigen::Vector3d target(p.x, p.y, p.z);
    if (running)
      requestGlobalReference({target, false, true, false, goal, end_pt_});
    else
      requestGlobalReference({target, true, true, false, goal});
  }

  void EGOReplanFSM::clearWaypointQueue(const std::string &reason)
  {
    // Clear the owned in-progress job as well as its FIFO entry.
    cancelStagedWaypoint(reason);
    for (const auto &goal : waypoint_queue_)
      reportGoal(goal, GoalStatus::CANCELED, reason);
    waypoint_queue_.clear();
    resetStagedWaypoint();
    defer_continuation_until_arrival_ = false;
  }

  void EGOReplanFSM::deferContinuation(const GlobalRequest &request, const std::string &reason)
  {
    if (strict_route_active_ && request.reported_goal && !have_target_ &&
        exec_state_ == WAIT_TARGET && px4_offboard_.ready() && !local_cancel_->load())
    {
      waypoint_queue_.push_front(*request.reported_goal);
      return;
    }
    if (!request.reported_goal || !have_target_ || !active_reported_goal_ ||
        !px4_offboard_.ready() || local_cancel_->load())
    {
      reportGoal(request.reported_goal, GoalStatus::CANCELED, "Continuation canceled: " + reason);
      return;
    }
    waypoint_queue_.push_front(*request.reported_goal);
    defer_continuation_until_arrival_ = true;
    reportGoal(request.reported_goal, GoalStatus::LOCAL_RETRY,
               "Continuous join failed: " + reason + ". Waypoint retained; EGO will plan it separately after the current segment.");
    RCLCPP_WARN(node_->get_logger(), "Waypoint retained for standalone planning: %s", reason.c_str());
  }

  void EGOReplanFSM::cancelNextWaypoint()
  {
    clearWaypointQueue("Queued waypoint canceled.");
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      for (const auto &queued : newest_route_tail_)
        reportGoal(queued, GoalStatus::CANCELED, "Queued waypoint canceled.");
      newest_route_tail_.clear();
    }
    if (!pending_global_goal_ || !pending_global_goal_->via || pending_global_goal_->reroute)
      return;
    reportGoal(pending_global_goal_->reported_goal, GoalStatus::CANCELED, "Queued waypoint canceled.");
    pending_global_goal_.reset();
    prepared_continuation_.reset();
    if (strict_route_active_ && have_target_)
      displayGlobalReference();
    global_job_superseded_ = global_job_.valid();
    std::lock_guard<std::mutex> lock(goal_input_mutex_);
    if (global_cancel_)
      global_cancel_->store(true);
  }

  void EGOReplanFSM::resetPassageTracking()
  {
    passage_previous_odom_.reset();
    passage_odom_received_.reset();
    passage_min_distance_ = std::numeric_limits<double>::infinity();
    passage_projection_time_ = 0.0;
    passage_projection_initialized_ = false;
  }

  void EGOReplanFSM::resolveWaypointPassage(bool reached, const std::string &detail)
  {
    if (!reached)
      RCLCPP_WARN(node_->get_logger(), "%s", detail.c_str());
    reportGoal(waypoint_being_passed_, reached ? GoalStatus::REACHED : GoalStatus::CANCELED, detail);
    waypoint_being_passed_.reset();
    planner_manager_->global_data_.via_waypoint_.reset();
    resetPassageTracking();
    // A worker fitting the now-obsolete via must not restore it.
    if (pending_global_goal_ && pending_global_goal_->reroute && pending_global_goal_->via)
    {
      pending_global_goal_.reset();
      prepared_continuation_.reset();
      global_job_superseded_ = global_job_.valid();
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (global_cancel_)
        global_cancel_->store(true);
    }
  }

  void EGOReplanFSM::resetActiveGoalDistance()
  {
    active_goal_min_distance_ = std::numeric_limits<double>::infinity();
    active_goal_previous_odom_.reset();
    active_goal_odom_received_.reset();
  }

  std::string EGOReplanFSM::missedWaypointDetail(double distance) const
  {
    return std::string("MISSED intermediate waypoint: closest measured distance ") +
        (std::isfinite(distance) ? std::to_string(distance) + " m" : "unavailable (no valid odometry)") +
        "; tolerance " + std::to_string(waypoint_passage_tolerance_) +
        " m; continuing mission without recovery.";
  }

  void EGOReplanFSM::recordActiveGoalOdometry()
  {
    if (!active_reported_goal_ || !have_target_ || !have_odom_ ||
        !odom_pos_.allFinite() || !px4_offboard_.ready())
    {
      active_goal_previous_odom_.reset();
      active_goal_odom_received_.reset();
      return;
    }
    const auto &p = active_reported_goal_->pose.position;
    const Eigen::Vector3d goal(p.x, p.y, p.z);
    const auto now = std::chrono::steady_clock::now();
    double distance = (odom_pos_ - goal).norm();
    if (active_goal_previous_odom_ && active_goal_odom_received_ &&
        now - *active_goal_odom_received_ <= std::chrono::milliseconds(500))
    {
      const Eigen::Vector3d delta = odom_pos_ - *active_goal_previous_odom_;
      if (delta.squaredNorm() > 1e-10 && delta.norm() <= 1.0)
      {
        const double f = std::clamp((goal - *active_goal_previous_odom_).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
        distance = std::min(distance, (*active_goal_previous_odom_ + f * delta - goal).norm());
      }
    }
    active_goal_previous_odom_ = odom_pos_;
    active_goal_odom_received_ = now;
    active_goal_min_distance_ = std::min(active_goal_min_distance_, distance);
  }

  void EGOReplanFSM::recordWaypointOdometry()
  {
    const auto &via = planner_manager_->global_data_.via_waypoint_;
    if (!via || !have_odom_ || !odom_pos_.allFinite() || !px4_offboard_.ready())
    {
      passage_previous_odom_.reset();
      passage_odom_received_.reset();
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    double distance = (odom_pos_ - *via).norm();
    // Reject interpolation across stale measurements or discontinuous odometry.
    if (passage_previous_odom_ && passage_odom_received_ &&
        now - *passage_odom_received_ <= std::chrono::milliseconds(500))
    {
      const Eigen::Vector3d delta = odom_pos_ - *passage_previous_odom_;
      if (delta.squaredNorm() > 1e-10 && delta.norm() <= 1.0)
      {
        const double f = std::clamp((*via - *passage_previous_odom_).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
        distance = std::min(distance, (*passage_previous_odom_ + f * delta - *via).norm());
      }
    }
    passage_previous_odom_ = odom_pos_;
    passage_odom_received_ = now;
    passage_min_distance_ = std::min(passage_min_distance_, distance);
  }

  void EGOReplanFSM::updateWaypointPassage()
  {
    auto &route = planner_manager_->global_data_;
    const auto &via = route.via_waypoint_;
    if (!via || !have_odom_ || !odom_pos_.allFinite() || !px4_offboard_.ready())
      return;
    if (passage_min_distance_ <= waypoint_passage_tolerance_)
    {
      resolveWaypointPassage(true, "Odometry confirmed passage through this waypoint.");
      return;
    }
    if (!passage_odom_received_ ||
        std::chrono::steady_clock::now() - *passage_odom_received_ > std::chrono::milliseconds(500))
      return;
    const double distance = (odom_pos_ - *via).norm();

    // Project measured odometry locally onto the ordered reference, not the
    // straight start-to-goal chord and not the local target's lookahead.
    const double duration = route.global_duration_;
    if (!route.hasSmoothReference() || duration <= 0.0)
      return;
    const double step = 0.05;
    const double begin = passage_projection_initialized_ ?
        std::max(0.0, passage_projection_time_ - 0.2) : 0.0;
    const double end = passage_projection_initialized_ ?
        std::min(duration, passage_projection_time_ + 1.0) :
        std::min(duration, route.via_time_);
    double best = std::numeric_limits<double>::infinity(), best_time = begin;
    for (double t = begin;; t = std::min(t + step, end))
    {
      const double d = (route.referencePosition(t) - odom_pos_).squaredNorm();
      if (d < best)
      {
        best = d;
        best_time = t;
      }
      if (t >= end)
        break;
    }
    passage_projection_time_ = std::max(passage_projection_time_, best_time);
    passage_projection_initialized_ = true;
    if (passage_projection_time_ <= route.via_time_)
      return;
    double outbound = 0.0;
    Eigen::Vector3d last = route.referencePosition(route.via_time_);
    for (double t = route.via_time_; t < passage_projection_time_;)
    {
      t = std::min(t + step, passage_projection_time_);
      const Eigen::Vector3d p = route.referencePosition(t);
      outbound += (p - last).norm();
      last = p;
    }
    if (outbound >= waypoint_miss_progress_ &&
        distance > passage_min_distance_ + 0.05)
      resolveWaypointPassage(false, missedWaypointDetail(passage_min_distance_));
  }

  void EGOReplanFSM::publishGoalHeartbeat()
  {
    std::lock_guard<std::mutex> lock(goal_feedback_mutex_);
    if (!current_goal_feedback_ || current_goal_feedback_->stage >= GoalStatus::REACHED)
      return;
    auto update = *current_goal_feedback_;
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now() - feedback_stage_started_).count();
    if (seconds >= 3)
    {
      update.detail += " (" + std::to_string(seconds) + " s in this step)";
      goal_status_pub_->publish(update);
    }
  }

  void EGOReplanFSM::reportGoal(const std::optional<geometry_msgs::msg::PoseStamped> &goal,
                                 uint8_t stage, const std::string &detail)
  {
    if (goal)
    {
      GoalStatus update;
      update.goal = *goal;
      update.stage = stage;
      update.detail = detail;
      std::lock_guard<std::mutex> lock(goal_feedback_mutex_);
      const bool same_goal = current_goal_feedback_ && current_goal_feedback_->goal == *goal;
      if (same_goal && stage != GoalStatus::QUEUED &&
          current_goal_feedback_->stage >= GoalStatus::REACHED)
        return;
      if (same_goal || stage == GoalStatus::QUEUED)
      {
        current_goal_feedback_ = update;
        feedback_stage_started_ = std::chrono::steady_clock::now();
      }
      goal_status_pub_->publish(update);
    }
  }

  void EGOReplanFSM::reportDiagnostic(
      const std::optional<geometry_msgs::msg::PoseStamped> &goal, uint8_t stage, const std::string &detail)
  {
    if (!goal || detail.empty())
      return;
    GoalStatus update;
    update.goal = *goal;
    update.stage = stage;
    update.detail = "[DIAG] " + detail;
    std::lock_guard<std::mutex> lock(goal_feedback_mutex_);
    // Diagnostics are events, not state transitions.
    const auto now = std::chrono::steady_clock::now();
    if (last_diagnostic_goal_ == goal && last_diagnostic_ == detail &&
        now - last_diagnostic_time_ < std::chrono::seconds(2))
      return;
    last_diagnostic_goal_ = goal;
    last_diagnostic_ = detail;
    last_diagnostic_time_ = now;
    goal_status_pub_->publish(update);
  }

  void EGOReplanFSM::reportLocalDiagnostics(
      const std::optional<geometry_msgs::msg::PoseStamped> &goal, bool accepted, const std::string &context)
  {
    const auto &events = planner_manager_->localDiagnostics();
    if (events.empty() && accepted)
      return;
    std::string detail = context;
    for (const auto &event : events)
      detail += "\n  - " + event;
    if (!accepted)
      detail += "\n  - Candidate failed: " + (planner_manager_->localPlanningFailure().empty() ?
          std::string("handoff/publication refused or planning canceled") : planner_manager_->localPlanningFailure());
    else
      detail += "\n  - Candidate published.";
    reportDiagnostic(goal, accepted ? GoalStatus::TRAJECTORY_READY :
                                     GoalStatus::LOCAL_RETRY, detail);
  }

  void EGOReplanFSM::reportLocalGoal(uint8_t stage, const std::string &detail)
  {
    if (detail.empty() || detail == last_local_goal_status_)
      return;
    last_local_goal_status_ = detail;
    reportGoal(active_reported_goal_, stage, detail);
  }

  void EGOReplanFSM::finishReportedGoal(uint8_t stage, const std::string &detail)
  {
    reportGoal(active_reported_goal_, stage, detail);
    active_reported_goal_.reset();
    resetActiveGoalDistance();
    joined_waypoint_route_ = false;
    final_arrival_wait_.reset();
    last_local_goal_status_.clear();
    if (stage == GoalStatus::REJECTED || stage == GoalStatus::CANCELED)
    {
      clearWaypointQueue("Mission ended before queued waypoint activation.");
      if (strict_route_active_ && pending_global_goal_ && pending_global_goal_->via &&
          !pending_global_goal_->reroute)
      {
        reportGoal(pending_global_goal_->reported_goal, GoalStatus::CANCELED,
                   "Route stopped before the active waypoint was confirmed.");
        pending_global_goal_.reset();
        prepared_continuation_.reset();
        global_job_superseded_ = global_job_.valid();
      }
      reportGoal(waypoint_being_passed_, GoalStatus::CANCELED, "Mission ended.");
      waypoint_being_passed_.reset();
      planner_manager_->global_data_.via_waypoint_.reset();
      resetPassageTracking();
    }
  }

  bool EGOReplanFSM::canRerouteMission() const
  {
    return !pending_global_goal_ ||
        (pending_global_goal_->via && !pending_global_goal_->reroute);
  }

  void EGOReplanFSM::requestWaypointAwareReroute()
  {
    if (!canRerouteMission())
      return;
    if (pending_global_goal_)
    {
      // Safety rerouting takes priority over an optional continuation.
      // Keep that future waypoint in FIFO order instead of canceling it.
      if (pending_global_goal_->reported_goal)
      {
        waypoint_queue_.push_front(*pending_global_goal_->reported_goal);
        reportGoal(pending_global_goal_->reported_goal, GoalStatus::QUEUED,
                   "Waypoint remains queued while EGO reroutes the active segment.");
      }
      pending_global_goal_.reset();
    }
    requestGlobalReference({end_pt_, false, exact_global_goal_, true, active_reported_goal_,
                            planner_manager_->global_data_.via_waypoint_});
  }

  void EGOReplanFSM::requestGlobalReference(GlobalRequest request)
  {
    // All ordinary goal transitions, including an idle endpoint hold and
    // preset waypoint advances, use the transactional continuation path.
    if (nativeHasPredecessor() && !request.reroute && !request.via && !request.wait_for_stop &&
        exec_state_ != EMERGENCY_STOP)
    {
      request.continuous_replacement = true;
      request.restart = false;
    }
    if (pending_global_goal_ && !pending_global_goal_->reroute)
      reportGoal(pending_global_goal_->reported_goal, GoalStatus::CANCELED, "Replaced by a newer goal.");
    if (request.reroute)
      reportGoal(request.reported_goal, GoalStatus::GLOBAL_SEARCH, "Rechecking the route because this flight segment is blocked.");
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (global_cancel_)
        global_cancel_->store(true);
    }
    global_job_superseded_ = global_job_.valid();
    pending_global_goal_ = std::move(request);
    prepared_continuation_.reset();
    pollGlobalReference();
  }

  void EGOReplanFSM::fallbackReplacement(GlobalRequest request, const std::string &reason)
  {
    // A replacement is not a continuation: never return to the canceled goal.
    // Cancel any old worker and replan from fresh, settled odometry.
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (newest_goal_ || local_cancel_->load())
      {
        reportGoal(request.reported_goal, GoalStatus::CANCELED, "Replaced by a newer goal.");
        return;
      }
      if (global_cancel_)
        global_cancel_->store(true);
    }
    if (!px4_offboard_.ready())
    {
      reportGoal(request.reported_goal, GoalStatus::CANCELED, "PX4 Offboard is not ready.");
      clearWaypointQueue("Replacement canceled.");
      pending_global_goal_.reset();
      prepared_continuation_.reset();
      return;
    }
    reportGoal(request.reported_goal, GoalStatus::LOCAL_RETRY,
               "Continuous replacement unavailable: " + reason + ". Holding, then replanning from rest.");
    RCLCPP_WARN(node_->get_logger(), "Smooth goal replacement fallback: %s", reason.c_str());
    global_job_superseded_ = global_job_.valid();
    prepared_continuation_.reset();
    request.continuous_replacement = false;
    request.wait_for_stop = true;
    request.restart = true;
    pending_global_goal_ = std::move(request);
    replacement_stop_deadline_ = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(final_arrival_timeout_));
    have_target_ = false;
    have_new_target_ = false;
    have_trigger_ = false;
    pending_swarm_publish_.reset();
    joined_waypoint_route_ = false;
    if (!commandReplacementHold())
    {
      reportGoal(pending_global_goal_->reported_goal, GoalStatus::REJECTED,
                 "Replacement stopped: no safe hold position was available.");
      pending_global_goal_.reset();
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "REPLACEMENT_SAFETY");
      return;
    }
    changeFSMExecState(WAIT_TARGET, "REPLACEMENT_HOLD");
  }

  void EGOReplanFSM::pollGlobalReference()
  {
    if (recovering_ || (have_odom_ && px4_offboard_.ready() &&
        inflationStart(planner_manager_->grid_map_, odom_pos_))) return;
    if (prepared_continuation_)
    {
      const auto now = std::chrono::steady_clock::now();
      if (now < next_handoff_attempt_ || exec_state_ == EMERGENCY_STOP)
        return;
      const auto request = *pending_global_goal_;
      if (isStaged(request.reported_goal) && !staged_locked_) return;
      // Release a prepared outbound reference on measured arrival. Waiting
      // for the inbound spline to expire can leave the drone holding inside
      // the arrival radius for several seconds.
      if (strict_route_active_ && request.via && have_target_ &&
          (!have_odom_ || !latest_odom_received_ ||
           now - *latest_odom_received_ > std::chrono::milliseconds(500) ||
           !odom_pos_.allFinite() ||
           (odom_pos_ - *request.via).norm() > waypoint_passage_tolerance_))
        return;
      const char *reason = "route no longer valid";
      if (planner_manager_->validateGlobalReference(*prepared_continuation_, &reason))
      {
        if (activateContinuation(request, *prepared_continuation_))
        {
          reportDiagnostic(request.reported_goal, GoalStatus::TRAJECTORY_READY,
              std::string("[HANDOFF] Accepted on attempt ") +
              std::to_string(handoff_attempts_ + 1) + "/" + std::to_string(handoff_max_attempts_) + ".");
          prepared_continuation_.reset();
          pending_global_goal_.reset();
          return;
        }
        // A safe route can fail to join at one instant, for example when the
        // current spline is near its acceleration limit. Reuse the route and
        // solve from a new execution state while the original spline runs.
        if (!prepared_continuation_)
          return;  // Offboard loss may have cleared the request.
        RCLCPP_WARN(node_->get_logger(), "Continuous join attempt %u failed: %s",
                    handoff_attempts_ + 1, planner_manager_->localPlanningFailure().c_str());
        reportDiagnostic(request.reported_goal, GoalStatus::LOCAL_RETRY,
            "[HANDOFF] Attempt " + std::to_string(handoff_attempts_ + 1) + "/" +
            std::to_string(handoff_max_attempts_) + " failed: " +
            (planner_manager_->localPlanningFailure().empty() ? std::string("handoff preconditions or publication not satisfied") :
             planner_manager_->localPlanningFailure()) + "; previous trajectory retained.");
        if (++handoff_attempts_ < static_cast<unsigned>(handoff_max_attempts_))
        {
          if (handoff_attempts_ == 1)
            reportGoal(request.reported_goal, GoalStatus::LOCAL_RETRY,
                "The route is ready. Waiting for a safe join while following the current segment.");
          next_handoff_attempt_ = now + std::chrono::milliseconds(handoff_retry_interval_ms_);
          return;
        }
        reason = "no continuous local join passed validation";
      }
      const std::string failure = std::string(reason) + "; " + planner_manager_->localPlanningFailure();
      prepared_continuation_.reset();
      pending_global_goal_.reset();
      if (strict_route_active_ && request.via && have_target_)
        displayGlobalReference();
      if (request.continuous_replacement)
        fallbackReplacement(request, failure);
      else if (strict_route_active_ && request.via && exec_state_ == WAIT_TARGET)
      {
        auto next = request;
        next.via.reset();
        next.restart = true;
        requestGlobalReference(std::move(next));
      }
      else
        deferContinuation(request, failure);
      return;
    }

    if (global_job_.valid())
    {
      if (global_job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready ||
          (pending_global_goal_ && !global_job_superseded_ && exec_state_ == EMERGENCY_STOP))
        return;

      GlobalResult result;
      try
      {
        result = global_job_.get();
      }
      catch (const std::exception &error)
      {
        result.failure = std::string("planner worker failed: ") + error.what();
        RCLCPP_ERROR(node_->get_logger(), "%s", result.failure.c_str());
      }
      if (px4_offboard_.poll())
        return;

      if (pending_global_goal_ && !global_job_superseded_ &&
          (!global_cancel_ || !global_cancel_->load()))
      {
        const auto request = *pending_global_goal_;
        pending_global_goal_.reset();
        if (request.reroute && !have_target_ && !request.after_escape)
          return;

        for (const auto &event : result.diagnostics)
          reportDiagnostic(request.reported_goal, GoalStatus::GLOBAL_FIT, "[GLOBAL] " + event);
        const char *reason = result.failure.empty() ? "no valid global B-spline produced" : result.failure.c_str();
        if (result.route && planner_manager_->validateGlobalReference(*result.route, &reason))
        {
          reportDiagnostic(request.reported_goal, GoalStatus::GLOBAL_READY,
              "[GLOBAL] Full reference passed live-map validation; duration=" +
              std::to_string(result.route->global_duration_) + " s.");
          if ((!request.via && !request.continuous_replacement) || request.reroute)
            activateGlobalReference(request, std::move(*result.route));
          else
          {
            pending_global_goal_ = request;
            prepared_continuation_ = std::move(result.route);
            next_handoff_attempt_ = std::chrono::steady_clock::now();
            handoff_attempts_ = 0;
            if (strict_route_active_ && request.via)
            {
              reportGoal(request.reported_goal, GoalStatus::GLOBAL_READY,
                         "Next leg is ready. Holding the waypoint gate until measured arrival.");
              displayGlobalReference();
            }
            return;
          }
        }
        else
        {
          reportDiagnostic(request.reported_goal, GoalStatus::GLOBAL_FIT,
              std::string(result.route ? "[GLOBAL] Live-map validation failed: " :
                                         "[GLOBAL] Search/fitting failed: ") + reason);
          if (request.after_escape && request.reroute)
            finishReportedGoal(GoalStatus::REJECTED, "Could not safely resume after recovery: " + std::string(reason));
          else if (request.continuous_replacement)
            fallbackReplacement(request, reason);
          else if (request.via && !request.reroute)
            deferContinuation(request, reason);
          else
          {
            reportGoal(request.reported_goal, request.reroute ? GoalStatus::LOCAL_RETRY : GoalStatus::REJECTED,
                       std::string(request.reroute ? "Could not find a safe detour. " :
                         "Could not plan a safe route to this goal. ") + reason + ".");
            if (!request.reroute)
              clearWaypointQueue("Mission stopped because a standalone route could not be validated.");
          }
          RCLCPP_WARN(node_->get_logger(), "Global goal (%.3f, %.3f, %.3f) rejected: %s",
                      request.goal.x(), request.goal.y(), request.goal.z(), reason);
        }
      }
    }

    if (!pending_global_goal_)
      return;

    if (pending_global_goal_->wait_for_stop)
    {
      refreshOdometry();
      const auto now = std::chrono::steady_clock::now();
      if (!px4_offboard_.ready() || planner_manager_->grid_map_->getOdomDepthTimeout() ||
          now >= replacement_stop_deadline_)
      {
        reportGoal(pending_global_goal_->reported_goal, GoalStatus::REJECTED,
                   "Replacement stopped: could not confirm a safe, settled odometry state.");
        pending_global_goal_.reset();
        clearWaypointQueue("Replacement mission stopped.");
        return;
      }
      if (!hasFreshHoldOdometry() || odom_vel_.norm() >= 0.1)
        return;
      pending_global_goal_->wait_for_stop = false;
    }
    const auto request = *pending_global_goal_;
    try
    {
      auto map = planner_manager_->grid_map_->planningSnapshot();
      auto swarm = planner_manager_->swarm_trajs_buf_;
      if (request.via || (use_astar_global_ && map->useFreeSpaceOnly()))
        reportGoal(request.reported_goal, GoalStatus::GLOBAL_SEARCH, "Looking for a route through mapped free space.");
      auto cancel = std::make_shared<std::atomic_bool>(false);
      {
        std::lock_guard<std::mutex> lock(goal_input_mutex_);
        if (newest_goal_)
          return;
        global_cancel_ = cancel;
      }
      map->setSearchCancellation(cancel);
      // The active reference already covers the inbound leg. Fit the outbound
      // leg independently so lookahead does not repeat the inbound search.
      const bool outbound_only = strict_route_active_ && request.via && !request.reroute;
      Eigen::Vector3d global_start = outbound_only ? *request.via : odom_pos_;
      Eigen::Vector3d global_velocity = odom_vel_;
      if (outbound_only)
        global_velocity.setZero();
      else if (nativeHasPredecessor())
      {
        auto previous = planner_manager_->local_data_;
        Eigen::Vector3d acceleration;
        if (!sampleNativeCommand(previous, global_start, global_velocity, acceleration))
          throw std::runtime_error(planner_manager_->localPlanningFailure());
        reportDiagnostic(request.reported_goal, GoalStatus::GLOBAL_SEARCH,
            "[NATIVE] Global reference seeded from executing spline/endpoint command.");
      }
      global_job_ = std::async(std::launch::async,
          [this, map = std::move(map), swarm = std::move(swarm), cancel,
           start = global_start, velocity = global_velocity, request, outbound_only, use_astar = use_astar_global_]() mutable {
            GlobalResult result;
            result.route = planner_manager_->buildGlobalReference(map, std::move(swarm), start, velocity,
                request.goal, request.exact, use_astar || outbound_only, result.failure, [&] {
                  if (!cancel->load())
                    reportGoal(request.reported_goal, GoalStatus::GLOBAL_FIT,
                               "Smoothing the route and checking obstacle clearance.");
                }, outbound_only ? std::nullopt : request.via);
            result.diagnostics = planner_manager_->globalDiagnostics();
            return result;
          });
      global_job_superseded_ = false;
      RCLCPP_INFO(node_->get_logger(), "Waiting for a validated global B-spline for (%.3f, %.3f, %.3f)",
                  request.goal.x(), request.goal.y(), request.goal.z());
    }
    catch (const std::exception &error)
    {
      pending_global_goal_.reset();
      if (request.continuous_replacement)
        fallbackReplacement(request, error.what());
      else if (request.via && !request.reroute)
        deferContinuation(request, error.what());
      else
      {
        reportGoal(request.reported_goal, request.reroute ? GoalStatus::LOCAL_RETRY : GoalStatus::REJECTED,
                   std::string("Could not start global planning: ") + error.what());
        if (!request.reroute)
          clearWaypointQueue("Mission stopped because the global planning worker could not start.");
      }
      RCLCPP_ERROR(node_->get_logger(), "Global goal rejected: could not start planning worker: %s", error.what());
    }
  }

  void EGOReplanFSM::activateGlobalReference(const GlobalRequest &request, GlobalTrajData route)
  {
    // A new goal may arrive while the completed spline is being checked
    // against the live map. Commit the handoff in the same order as goal intake.
    std::unique_lock<std::mutex> goal_lock(goal_input_mutex_);
    if (newest_goal_)
    {
      if (!request.reroute)
        reportGoal(request.reported_goal, GoalStatus::CANCELED, "Replaced by a newer goal.");
      return;
    }

    if (!request.reroute)
    {
      // A locked stage entering standalone flight is no longer replaceable.
      if (isStaged(request.reported_goal)) resetStagedWaypoint();
      if (active_reported_goal_)
        finishReportedGoal(GoalStatus::CANCELED, "Replaced by a newer goal.");
      active_reported_goal_ = request.reported_goal;
      if (isStaged(request.reported_goal)) resetStagedWaypoint();
      resetActiveGoalDistance();
    }
    reportLocalGoal(GoalStatus::GLOBAL_READY, "Global route passed validation. Checking the next segment for flight.");

    auto &reference = planner_manager_->global_data_;
    reference = std::move(route);
    final_arrival_wait_.reset();
    if (request.reroute && reference.via_waypoint_)
    {
      passage_projection_time_ = 0.0;
      passage_projection_initialized_ = false;
    }
    exact_global_goal_ = request.exact;
    end_pt_ = reference.referencePosition(reference.global_duration_);
    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    if (!request.reroute && request.reported_goal)
      have_trigger_ = true;

    RCLCPP_INFO(node_->get_logger(), "Validated global B-spline accepted for (%.3f, %.3f, %.3f)",
                end_pt_.x(), end_pt_.y(), end_pt_.z());

    // Internal preset waypoint advances and reroutes keep the goal identity.
    const bool new_goal = !request.reroute &&
        (request.restart || exec_state_ == WAIT_TARGET || exec_state_ == INIT);
    const bool preserve_command = nativeHasPredecessor();
    if (new_goal && preserve_command)
    {
      // The next validated spline carries the new goal identity. Never send
      // /ego/new_goal here: that message clears the trajectory server.
      goal_reference_traj_id_ = planner_manager_->local_data_.traj_id_ + 1;
    }
    else if (new_goal)
    {
      auto &last_traj_id = planner_manager_->local_data_.traj_id_;
      if (px4_offboard_.enabled())
        ++last_traj_id;
      goal_reference_traj_id_ = last_traj_id;

      if (request.restart || px4_offboard_.enabled())
      {
        traj_utils::msg::GoalBoundary goal_notice;
        goal_notice.planner_session = planner_session_;
        goal_notice.trajectory_id = goal_reference_traj_id_;
        new_goal_pub_->publish(goal_notice);
      }
    }

    if (request.restart)
    {
      pending_swarm_publish_.reset();
      if (!preserve_command)
        planner_manager_->local_data_.start_time_ = rclcpp::Time(0, 0, RCL_SYSTEM_TIME);
      flag_escape_emergency_ = true;
      changeFSMExecState(GEN_NEW_TRAJ, "NEW_GOAL");
    }
    else if (exec_state_ == WAIT_TARGET || exec_state_ == INIT)
    {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
      changeFSMExecState(REPLAN_TRAJ, "GLOBAL");
    }

    goal_lock.unlock();

    displayGlobalReference();
  }

  void EGOReplanFSM::displayGlobalReference()
  {
    auto &reference = planner_manager_->global_data_;
    vector<Eigen::Vector3d> global_path;
    constexpr double step_size_t = 0.1;
    for (double t = 0.0; t < reference.global_duration_; t += step_size_t)
      global_path.push_back(reference.referencePosition(t));
    global_path.push_back(end_pt_);
    if (strict_route_active_ && prepared_continuation_ && pending_global_goal_ &&
        pending_global_goal_->via && (*pending_global_goal_->via - end_pt_).norm() < 1e-6)
    {
      auto &outbound = *prepared_continuation_;
      for (double t = step_size_t; t < outbound.global_duration_; t += step_size_t)
        global_path.push_back(outbound.referencePosition(t));
      global_path.push_back(outbound.referencePosition(outbound.global_duration_));
    }
    visualization_->displayGlobalPathList(global_path, 0.1, 0);
  }

  bool EGOReplanFSM::nativeHasPredecessor() const
  {
    return planner_manager_->local_data_.start_time_.nanoseconds() != 0;
  }

  bool EGOReplanFSM::sampleNativeCommand(LocalTrajData &previous, Eigen::Vector3d &p,
                                        Eigen::Vector3d &v, Eigen::Vector3d &a)
  {
    auto &manager = *planner_manager_;
    refreshOdometry();
    previous.start_time_ = px4_offboard_.executionStart(previous.start_time_);
    const auto now = rclcpp::Clock().now();
    if (!px4_offboard_.ready() || manager.grid_map_->getOdomDepthTimeout() ||
        !latest_odom_received_ ||
        std::chrono::steady_clock::now() - *latest_odom_received_ > std::chrono::milliseconds(500) ||
        previous.start_time_.nanoseconds() == 0 || !std::isfinite(previous.duration_) ||
        previous.duration_ <= 0.0 || now < previous.start_time_)
    {
      manager.setLocalPlanningFailure("Native predecessor unavailable or sensing stale; no odometry seed substituted.");
      return false;
    }
    // evaluateLocalCommand clamps to the endpoint and returns zero P derivatives
    // after expiry, matching traj_server's ENDPOINT_HOLD command.
    EGOPlannerManager::evaluateLocalCommand(previous, now, p, v, a);
    if (!p.allFinite() || !v.allFinite() || !a.allFinite())
    {
      manager.setLocalPlanningFailure("Native predecessor command is nonfinite; no odometry seed substituted.");
      return false;
    }
    return true;
  }

  bool EGOReplanFSM::activateContinuation(const GlobalRequest &request, GlobalTrajData route)
  {
    refreshOdometry();
    auto &manager = *planner_manager_;
    auto &live = manager.local_data_;
    if (!px4_offboard_.ready() || live.start_time_.nanoseconds() == 0 || local_cancel_->load() ||
        (exec_state_ != EXEC_TRAJ && exec_state_ != REPLAN_TRAJ && exec_state_ != WAIT_TARGET &&
         exec_state_ != GEN_NEW_TRAJ))
    {
      manager.setLocalPlanningFailure("Handoff preconditions not met: no running command, cancellation or Offboard unavailable.");
      return false;
    }
    if (request.continuous_replacement &&
        (manager.grid_map_->getOdomDepthTimeout() || !latest_odom_received_ ||
         std::chrono::steady_clock::now() - *latest_odom_received_ > std::chrono::milliseconds(500)))
    {
      manager.setLocalPlanningFailure("Cannot join replacement: planner odometry or depth input is stale.");
      return false;
    }
    const auto generation = px4_offboard_.generation();
    auto previous = live;
    manager.resetLocalDiagnostics();
    if (!sampleNativeCommand(previous, start_pt_, start_vel_, start_acc_)) return false;

    const bool replacing = request.continuous_replacement;
    if (!replacing && !request.via)
      return false;
    const bool passed = request.via &&
        (odom_pos_ - *request.via).norm() <= waypoint_passage_tolerance_;
    if (exec_state_ == WAIT_TARGET && !passed && !replacing)
      return false;
    if (passed)
    {
      route.last_progress_time_ = route.via_time_;
      route.via_waypoint_.reset();
    }
    else
    {
      // Reproject the running command onto the new reference. For a
      // replacement there is no old waypoint to preserve.
      const double limit = replacing ? route.global_duration_ : route.via_time_;
      double nearest = std::numeric_limits<double>::infinity();
      for (double t = 0.0;; t = std::min(t + 0.05, limit))
      {
        const double distance = (route.referencePosition(t) - start_pt_).squaredNorm();
        if (distance < nearest)
        {
          nearest = distance;
          route.last_progress_time_ = t;
        }
        if (t >= limit)
          break;
      }
    }

    auto old_route = std::move(manager.global_data_);
    manager.global_data_ = std::move(route);
    const Eigen::Vector3d old_end = end_pt_;
    const Eigen::Vector3d old_target = local_target_pt_, old_velocity = local_target_vel_;
    end_pt_ = manager.global_data_.referencePosition(manager.global_data_.global_duration_);
    getLocalTarget();

    manager.grid_map_->setSearchCancellation(local_cancel_);
    manager.resetLocalDiagnostics();
    const double scale = 1.0;
    const bool planned = manager.reboundReplan(start_pt_, start_vel_, start_acc_,
        local_target_pt_, local_target_vel_, true, false, true, scale, true);
    manager.grid_map_->setSearchCancellation(nullptr);
    const auto previous_goal_id = goal_reference_traj_id_;
    const bool handoff_ready = planned && manager.prepareWaypointHandoff(previous);
    if (handoff_ready && replacing)
      goal_reference_traj_id_ = live.traj_id_;
    // For smooth replacement the validated spline itself carries the new
    // mission ID. A separate new-goal notification would clear the server.
    if (!handoff_ready || !publishLocalSpline(generation))
    {
      reportLocalDiagnostics(request.reported_goal, false, "[LOCAL/HANDOFF] Candidate not activated");
      goal_reference_traj_id_ = previous_goal_id;
      manager.global_data_ = std::move(old_route);
      live = std::move(previous);
      end_pt_ = old_end;
      local_target_pt_ = old_target;
      local_target_vel_ = old_velocity;
      px4_offboard_.poll();
      return false;
    }

    reportLocalDiagnostics(request.reported_goal, true, "[LOCAL/HANDOFF] Candidate activated");
    resetPassageTracking();
    final_arrival_wait_.reset();
    if (!replacing)
    {
      // Carry the closest measured approach from the inbound flight into
      // the via tracker when joining the next waypoint.
      passage_min_distance_ = active_goal_min_distance_;
      passage_previous_odom_ = active_goal_previous_odom_;
      passage_odom_received_ = active_goal_odom_received_;
      waypoint_being_passed_ = std::move(active_reported_goal_);
      if (passed)
      {
        reportGoal(waypoint_being_passed_, GoalStatus::REACHED, "Odometry confirmed passage through this waypoint.");
        waypoint_being_passed_.reset();
      }
    }
    else
    {
      waypoint_being_passed_.reset();
      if (active_reported_goal_ != request.reported_goal)
        reportGoal(active_reported_goal_, GoalStatus::CANCELED, "Replaced by validated native continuation.");
    }
    active_reported_goal_ = request.reported_goal;
    if (isStaged(request.reported_goal)) resetStagedWaypoint();
    resetActiveGoalDistance();
    exact_global_goal_ = request.exact;
    joined_waypoint_route_ = true;
    have_target_ = true;
    have_new_target_ = false;
    have_trigger_ = true;
    last_local_goal_status_.clear();
    changeFSMExecState(EXEC_TRAJ, replacing ? "SMOOTH_NEW_GOAL" : "NEXT_WAYPOINT");
    reportDiagnostic(request.reported_goal, GoalStatus::TRAJECTORY_READY,
        "[NATIVE] Continuous replacement published from predecessor spline P/V/A.");
    reportLocalGoal(GoalStatus::TRAJECTORY_READY, replacing ?
          "New goal is active on a continuous trajectory." :
          "The next waypoint is active on a continuous trajectory.");
    publishSwarmTrajs(false);
    displayGlobalReference();
    return true;
  }

  void EGOReplanFSM::triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    px4_offboard_.poll();
    have_trigger_ = true;
    if (px4_offboard_.enabled() && exec_state_ == WAIT_TARGET && !have_target_ &&
        !pending_global_goal_ && !wps_.empty())
    {
      wp_id_ = 0;
      planNextWaypoint(wps_[wp_id_]);
    }
    RCLCPP_INFO(node_->get_logger(),"[TRIGGER_RECEIVED]");
    init_pt_ = odom_pos_;
  }

  void EGOReplanFSM::waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg, bool explicit_z)
  {
    const auto reject = [&](const std::string &reason) {
      if (explicit_z)
        reportGoal(*msg, GoalStatus::REJECTED, reason);
    };
    if (!have_odom_)
    {
      reject("Waiting for valid drone odometry.");
      RCLCPP_WARN(node_->get_logger(), "Goal ignored: no odometry yet.");
      return;
    }

    const double gx = msg->pose.position.x;
    const double gy = msg->pose.position.y;
    const double gz = msg->pose.position.z;

    if (!std::isfinite(gx) || !std::isfinite(gy) || !std::isfinite(gz))
    {
      reject("The goal coordinates must be finite.");
      RCLCPP_WARN(node_->get_logger(), "Goal ignored: non-finite position.");
      return;
    }

    if (!msg->header.frame_id.empty() && msg->header.frame_id != "map")
      RCLCPP_WARN(node_->get_logger(),
                  "Goal frame is '%s', planner works in 'map'. Position is used as-is.",
                  msg->header.frame_id.c_str());

    // z rule: RViz 2D goal gives z = 0 -> keep the current UAV height.
    const bool z_given = explicit_z || gz > goal_z_valid_min_;
    const double goal_z = z_given ? gz : odom_pos_(2);

    Eigen::Vector3d end_wp(gx, gy, goal_z);

    // reboundReplan() rejects start/target closer than 0.2 m and would retry forever.
    if ((end_wp - odom_pos_).norm() < goal_min_distance_)
    {
      reject("The goal is less than " + std::to_string(goal_min_distance_) + " m from the drone.");
      RCLCPP_WARN(node_->get_logger(), "Goal ignored: closer than %.3f m to the UAV.", goal_min_distance_);
      return;
    }

    RCLCPP_INFO(node_->get_logger(),
                "New goal (%.2f, %.2f, %.2f) [z %s]", gx, gy, goal_z,
                z_given ? "from goal" : "= current UAV height");

    const auto map = planner_manager_->grid_map_;
    const bool exact = explicit_z && use_astar_global_ && map->useFreeSpaceOnly();
    if (recovering_ || (px4_offboard_.ready() && inflationStart(map, odom_pos_))) {
      if (!map->isKnownFreePosition(end_wp)) {
        reject("Recovery requires a mapped free destination.");
        return;
      }
      reportGoal(active_reported_goal_, GoalStatus::CANCELED, "Replaced by a newer goal.");
      active_reported_goal_.reset();
      have_target_ = false;
      requestGlobalReference({end_wp, true, exact, false, explicit_z ? std::optional(*msg) : std::nullopt});
      return;
    }
    if (explicit_z && !exact)
    {
      std::string reason, frontier_status;
      if (previewGoal(livePreviewContext(), *msg, 0.0, reason, frontier_status).poses.empty())
      {
        reject(reason);
        RCLCPP_WARN(node_->get_logger(), "3D goal rejected: %s", reason.c_str());
        return;
      }
    }
    px4_offboard_.poll();
    init_pt_ = odom_pos_;
    if (!explicit_z)
    {
      cancelNextWaypoint();
      reportGoal(waypoint_being_passed_, GoalStatus::CANCELED, "The active route was replaced by a new goal.");
      waypoint_being_passed_.reset();
      planner_manager_->global_data_.via_waypoint_.reset();
    }
    const auto &running = planner_manager_->local_data_;
    const bool smooth_replacement = (nativeHasPredecessor() && px4_offboard_.ready() &&
        exec_state_ != EMERGENCY_STOP) ||
        (explicit_z && have_target_ && px4_offboard_.ready() &&
        (exec_state_ == EXEC_TRAJ || exec_state_ == REPLAN_TRAJ) &&
        running.start_time_.nanoseconds() != 0 &&
        (rclcpp::Clock().now() - running.start_time_).seconds() < running.duration_);
    if (smooth_replacement)
    {
      // Retire the old mission identity but retain its running reference
      // and the safety/replanning FSM until the replacement is validated.
      reportGoal(active_reported_goal_, GoalStatus::CANCELED, "Replaced by a newer goal.");
      active_reported_goal_.reset();
      resetActiveGoalDistance();
      last_local_goal_status_.clear();
      final_arrival_wait_.reset();
      const auto reported = explicit_z ? std::optional<GoalPose>(*msg) : std::nullopt;
      reportGoal(reported, GoalStatus::GLOBAL_SEARCH, "Preparing smooth goal replacement while the current segment runs.");
      requestGlobalReference({end_wp, false, exact, false, reported, std::nullopt, true});
      return;
    }
    if (explicit_z && !have_target_ && exec_state_ == WAIT_TARGET &&
        running.start_time_.nanoseconds() != 0 && px4_offboard_.ready() &&
        odom_vel_.allFinite() && odom_vel_.norm() >= 0.1)
    {
      fallbackReplacement({end_wp, true, exact, false, *msg},
                          "the previous hold has not settled");
      return;
    }
    if (explicit_z && have_target_)
    {
      finishReportedGoal(GoalStatus::CANCELED, "Replaced by a newer goal.");
      have_target_ = false;
      have_new_target_ = false;
      pending_swarm_publish_.reset();
      if (planner_manager_->local_data_.start_time_.nanoseconds() != 0 && px4_offboard_.ready())
      {
        refreshOdometry();
        if (!hasFreshHoldOdometry())
        {
          fallbackReplacement({end_wp, true, exact, false, *msg}, "waiting for fresh odometry after hold");
          return;
        }
        if (!commandReplacementHold())
        {
          reportGoal(*msg, GoalStatus::REJECTED, "New goal stopped: no safe hold position was available.");
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "NEW_GOAL_SAFETY");
          return;
        }
      }
      changeFSMExecState(WAIT_TARGET, "NEW_GOAL_HOLD");
    }
    requestGlobalReference({end_wp, true, exact, false,
                            explicit_z ? std::optional(*msg) : std::nullopt});
  }

  void EGOReplanFSM::odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
  {
    const auto &p = msg->pose.pose.position;
    const auto &v = msg->twist.twist.linear;
    const auto &q = msg->pose.pose.orientation;
    OdometrySample sample{{p.x, p.y, p.z}, {v.x, v.y, v.z},
                          Eigen::Quaterniond(q.w, q.x, q.y, q.z), std::chrono::steady_clock::now()};
    if (!sample.position.allFinite() || !sample.velocity.allFinite() ||
        !sample.orientation.coeffs().allFinite() || sample.orientation.squaredNorm() < 1e-12)
      return;
    std::lock_guard<std::mutex> lock(odometry_mutex_);
    pending_odometry_ = std::move(sample);
  }

  void EGOReplanFSM::refreshOdometry()
  {
    // The receive callback only writes the mailbox. All FSM state, including
    // waypoint progress, stays in the default callback group.
    std::optional<OdometrySample> sample;
    {
      std::lock_guard<std::mutex> lock(odometry_mutex_);
      sample.swap(pending_odometry_);
    }
    if (!sample)
      return;
    odom_pos_ = sample->position;
    odom_vel_ = sample->velocity;
    odom_orient_ = sample->orientation;
    have_odom_ = true;
    latest_odom_received_ = sample->received;
    recordActiveGoalOdometry();
    recordWaypointOdometry();
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
  {
    size_t id = msg->drone_id;
    if ((int)id == planner_manager_->pp_.drone_id)
      return;

    // if (abs((ros::Time::now() - msg->start_time).toSec()) > 0.25)
    rclcpp::Clock clock(RCL_SYSTEM_TIME);  // 确保使用当前节点的时间源
    auto msg_time = rclcpp::Time(msg->start_time, clock.get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Clock type: %d", rclcpp::Clock().now().get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Start time clock type: %d", rclcpp::Time(msg->start_time).get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "msg_time: %d", msg_time.get_clock_type());
    if (abs((rclcpp::Clock().now() - msg_time).seconds()) > 0.25)
    {
      // ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs", msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      RCLCPP_ERROR(node_->get_logger(), "Time difference is too large! Local - Remote Agent %d = %fs",
                   msg->drone_id, (rclcpp::Clock().now() - msg_time).seconds());
      return;
    }

    // 路径缓冲区初始化
    if (planner_manager_->swarm_trajs_buf_.size() <= id)
    {
      for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
      {
        OneTrajDataOfSwarm blank;
        blank.drone_id = -1;
        planner_manager_->swarm_trajs_buf_.push_back(blank);
      }
    }

    /* Test distance to the agent */
    Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
    Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
    Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
    Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
    if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
    {
      planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
      return; // if the current drone is too far to the received agent.
    }

    /* Store data */
    Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t j = 0; j < msg->knots.size(); ++j)
    {
      knots(j) = msg->knots[j];
    }
    for (size_t j = 0; j < msg->pos_pts.size(); ++j)
    {
      pos_pts(0, j) = msg->pos_pts[j].x;
      pos_pts(1, j) = msg->pos_pts[j].y;
      pos_pts(2, j) = msg->pos_pts[j].z;
    }

    planner_manager_->swarm_trajs_buf_[id].drone_id = id;

    // 计算路径持续时间
    if (msg->order % 2)
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
    }
    else
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
    }

    // 生成bspline并存储
    UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
    pos_traj.setKnot(knots);
    planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

    planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

    planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;

    /* Check Collision */
    if (px4_offboard_.ready() && !pending_swarm_publish_ && planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  void EGOReplanFSM::swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
  {

    multi_bspline_msgs_buf_.traj.clear();
    multi_bspline_msgs_buf_ = *msg;

    if (!have_odom_)
    {
      RCLCPP_ERROR(node_->get_logger(), "swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong trajectory size!msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    if (msg->traj[0].order != 3) // only support B-spline order equals 3.
    {
      RCLCPP_ERROR(node_->get_logger(), "Only support B-spline order equals 3.");
      return;
    }

    // Step 1. receive the trajectories
    planner_manager_->swarm_trajs_buf_.clear();
    planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

    // 处理每条路径
    for (size_t i = 0; i < msg->traj.size(); i++)
    {

      Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
      Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
      Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
        continue;
      }

      // 存储路径控制点和节点
      Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
      Eigen::VectorXd knots(msg->traj[i].knots.size());
      for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
      {
        knots(j) = msg->traj[i].knots[j];
      }
      for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
        pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
        pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[i].drone_id = i;

      // 计算路径持续时间
      if (msg->traj[i].order % 2)
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
      }

      // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
      UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
    }

    have_recv_pre_agent_ = true;
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {
    if(new_state==REPLAN_TRAJ) {
      if(pos_call=="PERIODIC" || pos_call=="PROGRESS_WATCHDOG") {
        optional_replan_=true;
        watchdog_replan_=pos_call=="PROGRESS_WATCHDOG";
      } else if(pos_call!="FSM") {optional_replan_=false;watchdog_replan_=false;}
    } else {optional_replan_=false;watchdog_replan_=false;}
    if(new_state==WAIT_TARGET || new_state==EMERGENCY_STOP || new_state==GEN_NEW_TRAJ) {
      progress_window_start_={};last_periodic_check_={};
    }

    if (new_state == EMERGENCY_STOP && exec_state_ != EMERGENCY_STOP)
      reportLocalGoal(GoalStatus::SAFETY_STOP, pos_call == "INVALID_TRAJECTORY" ?
          "Emergency stop triggered by an invalid local trajectory." :
          "Emergency stop triggered by the local safety check.");

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    if (pre_s != int(new_state))
      RCLCPP_INFO(node_->get_logger(),"[STATE_CHANGED] caller=%s previous=%s state=%s",
        pos_call.c_str(),state_str[pre_s].c_str(),state_str[int(new_state)].c_str());
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    static thread_local rclcpp::Clock log_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(node_->get_logger(),log_clock,5000,"[STATUS] state=%s",state_str[int(exec_state_)].c_str());
  }

  void EGOReplanFSM::cancelOffboardGoal()
  {
    recovering_ = false;
    escape_end_.reset();
    if (have_target_)
      RCLCPP_WARN(node_->get_logger(), "Canceling active goal (%.3f, %.3f, %.3f) after Offboard loss",
                  end_pt_.x(), end_pt_.y(), end_pt_.z());
    if (pending_global_goal_ && !pending_global_goal_->reroute)
      reportGoal(pending_global_goal_->reported_goal, GoalStatus::CANCELED, "PX4 Offboard mode lost.");
    finishReportedGoal(GoalStatus::CANCELED, "PX4 Offboard mode lost.");
    reportGoal(waypoint_being_passed_, GoalStatus::CANCELED, "PX4 Offboard mode lost.");
    waypoint_being_passed_.reset();
    planner_manager_->global_data_.via_waypoint_.reset();
    have_target_ = false;
    have_new_target_ = false;
    have_trigger_ = false;
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (newest_goal_)
        reportGoal(*newest_goal_, GoalStatus::CANCELED, "PX4 left Offboard mode.");
      newest_goal_.reset();
      for (const auto &queued : newest_route_tail_)
        reportGoal(queued, GoalStatus::CANCELED, "PX4 left Offboard mode.");
      newest_route_tail_.clear();
      local_cancel_->store(false);
      if (global_cancel_)
        global_cancel_->store(true);
    }
    pending_global_goal_.reset();
    prepared_continuation_.reset();
    pending_swarm_publish_.reset();
    planner_manager_->local_data_.start_time_ = rclcpp::Time(0, 0, RCL_SYSTEM_TIME);
    if (exec_state_ != INIT)
      changeFSMExecState(WAIT_TARGET, "OFFBOARD_LOST");
  }

  void EGOReplanFSM::enqueueStop(StopReply reply)
  {
    std::lock_guard<std::mutex> lock(goal_input_mutex_);
    last_stop_ns_ = rclcpp::Clock().now().nanoseconds();
    pending_stops_.push_back(std::move(reply));
    // Interrupt a running local optimization. The FSM thread owns the hold publication.
    local_cancel_->store(true);
  }

  bool EGOReplanFSM::processStopRequests()
  {
    std::vector<StopReply> replies;
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (pending_stops_.empty())
        return false;
      replies.swap(pending_stops_);
    }
    std_srvs::srv::Trigger::Response response;
    response.success = stopAndHold(response.message);
    for (const auto &reply : replies)
    {
      try { reply(response); }
      catch (const std::exception &error)
      {
        RCLCPP_WARN(node_->get_logger(), "Could not answer stop request: %s", error.what());
      }
    }
    return response.success;
  }

  bool EGOReplanFSM::cancelIfTrackingLost()
  {
    // Both timer callbacks run in the FSM's mutually exclusive group.
    // Sample the executing spline, including its endpoint hold, on the same
    // clock as traj_server. Do not treat a stale odometry sample as a new fix.
    if (!nativeHasPredecessor() || !px4_offboard_.ready() || !hasFreshHoldOdometry())
      return false;
    auto &local = planner_manager_->local_data_;
    const auto start = px4_offboard_.executionStart(local.start_time_);
    const double elapsed = (rclcpp::Clock().now() - start).seconds();
    if (elapsed < 0. || !std::isfinite(local.duration_) || local.duration_ <= 0.)
      return false;
    const auto command = local.position_traj_.evaluateDeBoorT(std::min(elapsed, local.duration_));
    const double error = (command - odom_pos_).norm();
    if (std::isfinite(error) && error <= tracking_error_radius_)
      return false;

    std::ostringstream reason;
    reason << std::fixed << std::setprecision(3);
    if (std::isfinite(error))
      reason << "Tracking error of " << error << " m exceeded the " << tracking_error_radius_ << " m limit.";
    else
      reason << "The trajectory reference is invalid.";
    reason << " Goal canceled. Holding the measured position.";
    std::string message;
    if (!stopAndHold(message, reason.str()))
      return false;
    // The server owns the newly published hold. Neither the failed spline
    // nor that hold may seed a later mission. Keep trajectory IDs monotonic.
    local.start_time_ = rclcpp::Time(0, 0, RCL_SYSTEM_TIME);
    progress_window_start_ = {};
    optional_replan_ = watchdog_replan_ = false;
    RCLCPP_ERROR(node_->get_logger(), "%s", reason.str().c_str());
    return true;
  }

  bool EGOReplanFSM::stopAndHold(std::string &message, const std::string &reason)
  {
    if (!px4_offboard_.ready() || !hasFreshHoldOdometry())
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      if (pending_stops_.empty() && !newest_goal_)
        local_cancel_->store(false);
      message = !px4_offboard_.ready() ? "Stop unavailable: PX4 Offboard is not ready."
                                      : "Stop unavailable: measured odometry is stale.";
      return false;
    }

    recovering_ = false;
    escape_end_.reset();
    {
      std::lock_guard<std::mutex> lock(goal_input_mutex_);
      reportGoal(newest_goal_ ? std::optional<GoalPose>(*newest_goal_) : std::nullopt,
                 GoalStatus::CANCELED, reason);
      newest_goal_.reset();
      for (const auto &goal : newest_route_tail_)
        reportGoal(goal, GoalStatus::CANCELED, reason);
      newest_route_tail_.clear();
      if (global_cancel_)
        global_cancel_->store(true);
      local_cancel_->store(!pending_stops_.empty());
    }
    if (pending_global_goal_ && !pending_global_goal_->reroute)
      reportGoal(pending_global_goal_->reported_goal, GoalStatus::CANCELED, reason);
    pending_global_goal_.reset();
    prepared_continuation_.reset();
    global_job_superseded_ = global_job_.valid();
    pending_swarm_publish_.reset();
    finishReportedGoal(GoalStatus::CANCELED, reason);
    strict_route_active_ = false;
    have_target_ = false;
    have_new_target_ = false;
    have_trigger_ = false;

    const auto q = odom_orient_.normalized();
    const double yaw = std::atan2(2.0 * (q.w()*q.z()+q.x()*q.y()),
                                  1.0 - 2.0 * (q.y()*q.y()+q.z()*q.z()));
    callEmergencyStop(odom_pos_, yaw);
    changeFSMExecState(WAIT_TARGET, "STOP_SERVICE");
    message = "Goal canceled. Holding measured position and heading.";
    return true;
  }

  double EGOReplanFSM::referenceProgress(const Eigen::Vector3d &from,const Eigen::Vector3d &to)
  {
    auto &route=planner_manager_->global_data_;
    if(!route.hasSmoothReference() || !from.allFinite() || !to.allFinite()) return 0;
    if (route.usesFallbackReference())
      return (local_target_pt_ - from).norm() - (local_target_pt_ - to).norm();
    const double begin=std::max(0.0,route.local_reference_start_-replan_progress_horizon_*2);
    const double end=std::min(route.global_duration_,route.local_reference_end_+replan_progress_horizon_);
    if(!std::isfinite(begin) || !std::isfinite(end) || end<=begin) return 0;
    // Ordered polyline approximation, restricted to current local reference neighborhood.
    const int n=static_cast<int>(std::clamp(std::ceil((end-begin)/0.1),1.,512.));
    double arc=0,best0=std::numeric_limits<double>::infinity(),best1=best0,s0=0,s1=0;
    Eigen::Vector3d p=route.referencePosition(begin);
    for(int i=1;i<=n;++i) {
      const Eigen::Vector3d q=route.referencePosition(begin+(end-begin)*i/n), d=q-p;
      const double len=d.norm();
      if(len>1e-8 && std::isfinite(len)) {
        const double a=std::clamp((from-p).dot(d)/(len*len),0.,1.);
        const double b=std::clamp((to-p).dot(d)/(len*len),0.,1.);
        const double e0=(from-p-a*d).squaredNorm(), e1=(to-p-b*d).squaredNorm();
        if(e0<best0) {best0=e0;s0=arc+a*len;}
        if(e1<best1) {best1=e1;s1=arc+b*len;}
        arc+=len;
      }
      p=q;
    }
    return s1-s0;
  }

  bool EGOReplanFSM::safeToRetain(LocalTrajData &old,double elapsed)
  {
    auto &manager=*planner_manager_;
    if(!have_target_ || have_new_target_ || pending_global_goal_ || prepared_continuation_ ||
        local_cancel_->load() || !px4_offboard_.ready() || manager.pp_.drone_id>0 ||
        !manager.grid_map_->useFreeSpaceOnly() || manager.grid_map_->getOdomDepthTimeout() ||
        !latest_odom_received_ || std::chrono::steady_clock::now()-*latest_odom_received_>std::chrono::milliseconds(500) ||
        elapsed<0 || old.duration_-elapsed<std::max(replan_progress_horizon_,native_min_extension_horizon_))
      return false;
    for(const auto &other:manager.swarm_trajs_buf_)
      if(other.drone_id>=0 && other.drone_id!=manager.pp_.drone_id) return false;
    const Eigen::Vector3d expected=old.position_traj_.evaluateDeBoorT(elapsed);
    if(!expected.allFinite() || !odom_pos_.allFinite() ||
       (expected-odom_pos_).norm()>progress_tracking_error_limit_) return false;
    const char *reason="validation failure";
    return manager.validateHandoffWindow(old,elapsed,old.duration_,handoff_validation_budget_ms_,&reason);
  }

  void EGOReplanFSM::monitorProgress(const Eigen::Vector3d &command)
  {
    if(!progress_watchdog_enabled_ && !progress_diagnostics_enabled_) return;
    if(!have_target_ || !latest_odom_received_ ||
       std::chrono::steady_clock::now()-*latest_odom_received_>std::chrono::milliseconds(500)) {
      progress_window_start_={};return;
    }
    const auto now=std::chrono::steady_clock::now();
    if(progress_window_start_==std::chrono::steady_clock::time_point{} || progress_goal_id_!=goal_reference_traj_id_) {
      progress_window_start_=now;progress_goal_id_=goal_reference_traj_id_;
      progress_cmd_start_=command;progress_odom_start_=odom_pos_;return;
    }
    if(std::chrono::duration<double>(now-progress_window_start_).count()<progress_watchdog_window_) return;
    const double cmd=referenceProgress(progress_cmd_start_,command);
    const double measured=referenceProgress(progress_odom_start_,odom_pos_);
    const double error=(command-odom_pos_).norm(), remaining=(end_pt_-odom_pos_).norm();
    if(progress_diagnostics_enabled_) reportDiagnostic(active_reported_goal_,GoalStatus::TRAJECTORY_READY,
        "[PROGRESS] window="+std::to_string(progress_watchdog_window_)+" s; commanded="+std::to_string(cmd)+
        " m; measured="+std::to_string(measured)+" m; tracking error="+std::to_string(error)+
        " m; goal distance="+std::to_string(remaining)+" m");
    progress_window_start_=now;progress_cmd_start_=command;progress_odom_start_=odom_pos_;
    if(progress_watchdog_enabled_ && remaining>std::max(no_replan_thresh_,waypoint_passage_tolerance_) &&
       error<progress_tracking_error_limit_ && cmd<progress_watchdog_min_distance_ &&
       measured<progress_watchdog_min_distance_ && !pending_global_goal_ && !prepared_continuation_ &&
       !have_new_target_ && !planner_manager_->grid_map_->getOdomDepthTimeout()) {
      reportDiagnostic(active_reported_goal_,GoalStatus::LOCAL_RETRY,
          "[PROGRESS] Slow command and measured progress; request fresh polynomial/global seed.");
      changeFSMExecState(REPLAN_TRAJ,"PROGRESS_WATCHDOG");
    }
  }

  bool EGOReplanFSM::periodicReplanNeeded(LocalTrajData &old,double elapsed)
  {
    const auto now=std::chrono::steady_clock::now();
    // Never delay an essential extension near the end of the current segment.
    if(old.duration_-elapsed<=std::max(replan_progress_horizon_,native_min_extension_horizon_)) return true;
    if(last_periodic_check_!=std::chrono::steady_clock::time_point{} &&
       std::chrono::duration<double>(now-last_periodic_check_).count()<replan_thresh_) return false;
    last_periodic_check_=now;
    if(!retain_safe_trajectory_ || !safeToRetain(old,elapsed)) return true;
    const double end=std::min(old.duration_,elapsed+replan_progress_horizon_);
    const double progress=referenceProgress(old.position_traj_.evaluateDeBoorT(elapsed),
                                            old.position_traj_.evaluateDeBoorT(end));
    if(progress<progress_watchdog_min_distance_) return true;
    if(progress_diagnostics_enabled_) reportDiagnostic(active_reported_goal_,GoalStatus::TRAJECTORY_READY,
        "[REPLAN] KEEP_ACTIVE safe remaining spline; predicted progress="+std::to_string(progress)+" m");
    return false;
  }

  bool EGOReplanFSM::retainAfterFailedOptionalReplan()
  {
    auto &old=planner_manager_->local_data_;
    const double elapsed=(rclcpp::Clock().now()-old.start_time_).seconds();
    if(!optional_replan_ || !retain_safe_trajectory_ || !safeToRetain(old,elapsed)) return false;
    reportDiagnostic(active_reported_goal_,GoalStatus::TRAJECTORY_READY,
        "[REPLAN] KEEP_ACTIVE after optional replan failed; old spline remains validated.");
    changeFSMExecState(EXEC_TRAJ,"KEEP_ACTIVE");
    return true;
  }

  void EGOReplanFSM::traceFlight()
  {
    if (!flight_trace_->get_subscription_count() || !have_odom_ || !latest_odom_received_) return;
    auto map = planner_manager_->grid_map_;
    if (!map || map->waitingForOctomap()) return;
    const auto now = std::chrono::steady_clock::now();
    auto age = [now](auto t){ return std::chrono::duration<double>(now-t).count(); };
    const double r = map->getResolution();
    if (!(r>0)) return;
    const auto tree = map->recoveryTree();
    // Bound the diagnostic scan to 21^3 cells per position at most.
    const int n = int(std::min(10., std::ceil(1./r)));
    std::ostringstream out;
    out << std::setprecision(9) << R"({"sample_ns":)" << rclcpp::Clock().now().nanoseconds()
        << R"(,"map_revision":)" << map->planningRevision() << R"(,"resolution_m":)" << r
        << R"(,"map_age_s":)" << age(map_received_) << R"(,"odom_age_s":)" << age(*latest_odom_received_)
        << R"(,"search_radius_m":)" << n*r << R"(,"recovering":)" << recovering_
        << R"(,"speed_mps":)" << odom_vel_.norm();
    auto xyz = [&](const Eigen::Vector3d &p){ out << '[' << p.x() << ',' << p.y() << ',' << p.z() << ']'; };
    auto describe = [&](const Eigen::Vector3d &p, bool nearest){
      out << R"({"xyz":)"; xyz(p);
      out << R"(,"occupied":)" << map->getOccupancy(p) << R"(,"blocked":)" << map->getInflateOccupancy(p)
          << R"(,"unknown":)" << map->isUnseen(p);
      if (tree && map->isInMap(p)) {
        auto cell = tree->search(p.x(),p.y(),p.z());
        if (cell) out << R"(,"octomap_probability":)" << cell->getOccupancy();
      }
      if (nearest && map->isInMap(p)) {
        Eigen::Vector3i base;
        map->posToIndex(p,base);
        double best = n*r;
        std::optional<Eigen::Vector3d> hit;
        for (int x=-n;x<=n;++x) for (int y=-n;y<=n;++y) for (int z=-n;z<=n;++z) {
          const Eigen::Vector3i id = base+Eigen::Vector3i(x,y,z);
          if (map->getOccupancy(id)!=1) continue;
          Eigen::Vector3d center;
          map->indexToPos(id,center);
          const double d = ((p-center).cwiseAbs().array()-.5*r).max(0.).matrix().norm();
          if (d<best) { best=d; hit=center; }
        }
        if (hit) {
          out << R"(,"nearest_voxel":)"; xyz(*hit);
          out << R"(,"clearance_m":)" << best;
        } else out << R"(,"clearance_m":null)";
      }
      out << '}';
    };
    out << R"(,"measured":)"; describe(odom_pos_,true);
    if (last_trace_odom_) { out << R"(,"previous_measured_now":)"; describe(*last_trace_odom_,false); }
    last_trace_odom_ = odom_pos_;
    const auto server_cmd = std::atomic_load(&trace_cmd_);
    if (server_cmd) {
      const auto &p = server_cmd->position;
      const Eigen::Vector3d cmd(p.x,p.y,p.z);
      if (cmd.allFinite()) {
        out << R"(,"trajectory_id":)" << server_cmd->trajectory_id
            << R"(,"command_ns":)" << rclcpp::Time(server_cmd->header.stamp).nanoseconds()
            << R"(,"tracking_error_m":)" << (cmd-odom_pos_).norm() << R"(,"command":)";
        describe(cmd,true);
        if (last_trace_cmd_) { out << R"(,"previous_command_now":)"; describe(*last_trace_cmd_,false); }
        last_trace_cmd_ = cmd;
      }
    }
    out << '}';
    std_msgs::msg::String msg;
    msg.data=out.str();
    flight_trace_->publish(msg);
  }

  double EGOReplanFSM::measuredYaw() const
  {
    const auto q = odom_orient_.normalized();
    return std::atan2(2*(q.w()*q.z()+q.x()*q.y()),1-2*(q.y()*q.y()+q.z()*q.z()));
  }

  bool EGOReplanFSM::inflationStart(const GridMap::Ptr &map, const Eigen::Vector3d &p) const
  {
    return escape_enabled_ && map->useFreeSpaceOnly() && map->isInMap(p) &&
           map->getInflateOccupancy(p) == 1 && !map->isUnseen(p);
  }

  std::optional<Eigen::Vector3d> EGOReplanFSM::escapePoint(
      const GridMap::Ptr &map, const Eigen::Vector3d &p) const
  {
    const auto tree = map->recoveryTree();
    if (!tree || !p.allFinite()) return {};
    EscapeSpace space(*tree, map->recoveryFreeProbability(), escape_limits_.body);
    const auto contacts = space.contacts(p);
    return space.find(p, escape_limits_,
      [&](const auto &q){ return map->recoveryBounds(q, escape_limits_.body); },
      [&](const auto &q){ return map->isKnownFreePosition(q); }, &contacts);
  }

  void EGOReplanFSM::abortEscape(const std::string &reason)
  {
    recovering_ = false;
    escape_end_.reset();
    RCLCPP_WARN(node_->get_logger(), "Inflation recovery stopped: %s", reason.c_str());
    if (pending_global_goal_ && !pending_global_goal_->reroute)
      reportGoal(pending_global_goal_->reported_goal, GoalStatus::REJECTED, reason);
    pending_global_goal_.reset();
    finishReportedGoal(GoalStatus::CANCELED, reason);
    have_target_ = have_new_target_ = false;
    if (px4_offboard_.ready()) {
      // Without fresh feedback, freeze the current command rather than fly
      // back to a stale measured position.
      Eigen::Vector3d hold = odom_pos_;
      auto &local = planner_manager_->local_data_;
      if (!hasFreshHoldOdometry() && nativeHasPredecessor())
        hold = local.position_traj_.evaluateDeBoorT(std::clamp(
          (rclcpp::Clock().now()-local.start_time_).seconds(), 0., local.duration_));
      callEmergencyStop(hold, measuredYaw());
    }
    changeFSMExecState(WAIT_TARGET, "ESCAPE_ABORT");
  }

  bool EGOReplanFSM::handleEscape()
  {
    const auto map = planner_manager_->grid_map_;
    const auto now = std::chrono::steady_clock::now();
    const auto &limits = escape_limits_;
    const auto freshOdom = [&]() {
      return latest_odom_received_ && std::chrono::steady_clock::now() - *latest_odom_received_
          <= std::chrono::duration<double>(limits.odom_timeout);
    };
    if (!recovering_) {
      if ((!have_target_ && !pending_global_goal_) || !have_odom_ || !px4_offboard_.ready() ||
          !inflationStart(map, odom_pos_)) return false;
      // Suspend the global worker, retaining the active mission and its FIFO.
      if (have_target_ && canRerouteMission()) requestWaypointAwareReroute();
      {
        std::lock_guard<std::mutex> lock(goal_input_mutex_);
        if (global_cancel_) global_cancel_->store(true);
      }
      global_job_superseded_ = global_job_.valid();
      prepared_continuation_.reset();
      pending_swarm_publish_.reset();
      recovering_ = true;
      escape_since_ = now;
      changeFSMExecState(WAIT_TARGET, "INFLATION_ESCAPE");
      if (!freshOdom()) {
        abortEscape("Stale odometry at recovery start.");
        return true;
      }
      callEmergencyStop(odom_pos_, measuredYaw());
      reportGoal(pending_global_goal_ ? pending_global_goal_->reported_goal : active_reported_goal_,
                 GoalStatus::GLOBAL_SEARCH, "Inside obstacle clearance. Holding to verify an exit.");
      return true;
    }
    const auto fail = [&](const std::string &why){ abortEscape(why); return true; };
    if (!pending_global_goal_) return fail("Recovery mission canceled.");
    if (!px4_offboard_.ready()) return fail("Offboard lost during recovery.");
    if (!freshOdom() || map->getOdomDepthTimeout() ||
        now-map_received_ > std::chrono::duration<double>(limits.map_timeout))
      return fail("Recovery stopped because map or odometry is stale.");
    const auto tree = map->recoveryTree();
    if (!tree || !planner_manager_->swarm_trajs_buf_.empty())
      return fail("Recovery requires a raw OctoMap and single-vehicle operation.");
    if (!escape_end_ && std::chrono::duration<double>(now-escape_since_).count() >= escape_limits_.timeout)
      return fail("Recovery timed out. Check clearance and tracking.");
    const bool settled = odom_vel_.norm() < limits.settled_velocity;
    EscapeSpace space(*tree, map->recoveryFreeProbability(), escape_limits_.body);
    const auto allowed = [&](const auto &p){ return map->recoveryBounds(p,escape_limits_.body); };
    if (escape_end_) {
      auto &local = planner_manager_->local_data_;
      const auto server_cmd = std::atomic_load(&trace_cmd_);
      const auto wall = rclcpp::Clock().now();
      const double t = (wall-local.start_time_).seconds();
      if (!map->isKnownFreePosition(*escape_end_))
        return fail("Escape endpoint is no longer known free.");
      const auto &contacts = escape_contacts_.value();
      if (!allowed(odom_pos_) || !space.footprintClear(odom_pos_,contacts))
        return fail("New obstacle or unknown space at measured recovery position.");

      // Only the active trajectory server command defines the remaining
      // corridor. Allow the previous hold to drain after publishing the exit.
      if (!server_cmd || server_cmd->trajectory_id != local.traj_id_ ||
          rclcpp::Time(server_cmd->header.stamp, RCL_SYSTEM_TIME) < local.start_time_) {
        if (t >= limits.odom_timeout) return fail("Missing trajectory server recovery command.");
        if (!space.valid(contacts.origin,*escape_end_,allowed,&contacts))
          return fail("Escape corridor blocked before first command.");
        return true;
      }
      const double age = (wall-rclcpp::Time(server_cmd->header.stamp,RCL_SYSTEM_TIME)).seconds();
      if (age < 0 || age > limits.odom_timeout)
        return fail("Stale trajectory server recovery command.");
      const auto &position = server_cmd->position;
      const Eigen::Vector3d command(position.x,position.y,position.z);
      const double error = (command-odom_pos_).norm();
      if (!std::isfinite(error) || error > limits.tracking_error_radius)
        return fail("Escape tracking error " + std::to_string(error) + " m exceeds " +
                    std::to_string(limits.tracking_error_radius) + " m.");
      if (!space.valid(command,*escape_end_,allowed,&contacts))
        return fail("Escape corridor from the commanded position is unsafe.");
      if (t >= local.duration_ + limits.settling_timeout)
        return fail("Escape settling timeout reached.");
      if (t < local.duration_ || (odom_pos_-*escape_end_).norm()>limits.arrival_tolerance) return true;
    }
    if (!settled) return true;
    if (map->isKnownFreePosition(odom_pos_) && space.valid(odom_pos_,odom_pos_,allowed)) {
      recovering_ = false;
      escape_end_.reset();
      callEmergencyStop(odom_pos_, measuredYaw());
      if (pending_global_goal_) {
        pending_global_goal_->continuous_replacement = pending_global_goal_->wait_for_stop = false;
        pending_global_goal_->restart = true;
        pending_global_goal_->after_escape = true;
        have_target_ = have_new_target_ = false;
      }
      RCLCPP_INFO(node_->get_logger(), "Inflation recovery complete. Replanning from measured position.");
      return false;
    }
    if (escape_end_) return true;
    const auto generation = px4_offboard_.generation();
    escape_contacts_ = space.contacts(odom_pos_);
    escape_end_ = space.find(odom_pos_, limits, allowed,
      [&](const auto &q){ return map->isKnownFreePosition(q); }, &*escape_contacts_);
    if (!escape_end_) return fail("No exit with sufficient verified body clearance. Holding.");
    const auto &pp = planner_manager_->pp_;
    const double dt = escapeKnot((*escape_end_-odom_pos_).norm(),
        std::min(pp.max_vel_,escape_limits_.speed), std::min(pp.max_acc_,escape_limits_.acceleration));
    // Bound the initial hold/search separately from the verified motion.
    // Once published, the spline duration plus settling_timeout bounds execution.
    if (!(pp.max_vel_>0 && pp.max_acc_>0 && dt>0 && std::isfinite(dt)) ||
        std::chrono::duration<double>(std::chrono::steady_clock::now()-escape_since_).count() >= limits.timeout)
      return fail("Escape exceeds the configured time or motion limits.");
    Eigen::MatrixXd cp(3,6);
    cp.leftCols(3).colwise() = odom_pos_;
    cp.rightCols(3).colwise() = *escape_end_;
    if (!freshOdom()) return fail("Odometry expired during escape planning.");
    planner_manager_->installEscape(UniformBspline(cp,3,dt));
    if (!publishLocalSpline(generation)) return fail("Escape publication superseded.");
    RCLCPP_INFO(node_->get_logger(), "Verified inflation exit (%.3f, %.3f, %.3f), duration %.2fs",
                escape_end_->x(),escape_end_->y(),escape_end_->z(),3*dt);
    return true;
  }

  void EGOReplanFSM::execFSMCallback()
  {
    exec_timer_->cancel(); // To avoid blockage
    refreshOdometry();
    px4_offboard_.poll();
    if (processStopRequests() || cancelIfTrackingLost())
    {
      exec_timer_->reset();
      return;
    }
    const auto revision = planner_manager_->grid_map_->planningRevision();
    if (revision != escape_revision_) {
      escape_revision_ = revision;
      map_received_ = std::chrono::steady_clock::now();
    }
    refreshPreviewContext();
    processLatestGoal();
    if (handleEscape()) {
      exec_timer_->reset();
      return;
    }
    updateWaypointPassage();
    if (pending_global_goal_ && pending_global_goal_->continuous_replacement)
    {
      const auto &running = planner_manager_->local_data_;
      if (exec_state_ == EMERGENCY_STOP ||
          planner_manager_->grid_map_->getOdomDepthTimeout() ||
          running.start_time_.nanoseconds() == 0)
      {
        const auto request = *pending_global_goal_;
        fallbackReplacement(request, "previous trajectory expired or required emergency stop");
      }
    }
    pollGlobalReference();
    dispatchNextWaypoint();

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        RCLCPP_DEBUG(node_->get_logger(),"[WAITING_FOR_INPUT] odometry");
      if (!have_target_)
        RCLCPP_DEBUG(node_->get_logger(),"[WAITING_FOR_INPUT] goal or trigger");
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (have_odom_ && have_target_ && have_trigger_)
        {
          if (resolveCloseStandaloneGoal())
            break;
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else if (have_target_)
          {
            RCLCPP_ERROR(node_->get_logger(), "Failed to generate the first trajectory!!!");
            reportLocalGoal(GoalStatus::LOCAL_RETRY, planner_manager_->localPlanningFailure());
            changeFSMExecState(SEQUENTIAL_START, "FSM");
          }
        }
        else
        {
          RCLCPP_ERROR(node_->get_logger(), "No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {
      if (resolveCloseStandaloneGoal())
        break;

      bool success = planFromGlobalTraj(10); // zx-todo
      if (success)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
        publishSwarmTrajs(false);
      }
      else if (have_target_)
      {
        reportLocalGoal(GoalStatus::LOCAL_RETRY, planner_manager_->localPlanningFailure());
        if (continously_called_times_ > 200)
        {
          RCLCPP_ERROR(node_->get_logger(), "Planning keeps failing, dropping the goal. Send a new goal.");
          have_target_ = false;
          finishReportedGoal(GoalStatus::REJECTED, "Local planning exhausted its retries.");
          changeFSMExecState(WAIT_TARGET, "GIVEUP");
        }
        else
        {
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        }
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromCurrentTraj(1))
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishSwarmTrajs(false);
      }
      else if (have_target_)
      {
        if(retainAfterFailedOptionalReplan()) break;
        reportLocalGoal(GoalStatus::LOCAL_RETRY, planner_manager_->localPlanningFailure());
        static rclcpp::Time last_route_time(0, 0, RCL_SYSTEM_TIME);
        const rclcpp::Time now_t = rclcpp::Clock().now();
        if (canRerouteMission() && use_astar_global_ &&
            planner_manager_->grid_map_->useFreeSpaceOnly() &&
            continously_called_times_ % 5 == 0 &&
            (now_t - last_route_time).seconds() > 1.0)
        {
          last_route_time = now_t;
          requestWaypointAwareReroute();
        }

        if (!pending_global_goal_ && continously_called_times_ > 200)   // give up instead of retrying forever
        {
          RCLCPP_ERROR(node_->get_logger(), "Replan keeps failing, dropping the goal. Send a new goal.");
          have_target_ = false;
          finishReportedGoal(GoalStatus::REJECTED, "Local planning exhausted its retries.");
          changeFSMExecState(WAIT_TARGET, "GIVEUP");
        }
        else
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      break;
    }

    case EXEC_TRAJ:
    {
      if (!px4_offboard_.ready())
        break;

      auto &start = planner_manager_->local_data_.start_time_;
      start = px4_offboard_.executionStart(start);
      if (last_local_goal_status_ == "Safe local trajectory ready. Waiting for PX4 Offboard mode.")
        reportLocalGoal(GoalStatus::TRAJECTORY_READY, "PX4 Offboard is ready. The flight segment is active.");
      if (pending_swarm_publish_)
      {
        publishSwarmTrajs(*pending_swarm_publish_);
        pending_swarm_publish_.reset();
      }

      static int blk_cnt = 0;
      if (canRerouteMission() && use_astar_global_ &&
          planner_manager_->grid_map_->useFreeSpaceOnly() && ++blk_cnt >= 50)
      {
        blk_cnt = 0;
        if (globalPathBlocked())
        {
          RCLCPP_WARN(node_->get_logger(), "Global path blocked, re-routing");
          requestWaypointAwareReroute();
        }
      }
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = rclcpp::Clock().now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = std::min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);
      monitorProgress(pos);
      if(exec_state_!=EXEC_TRAJ) break;

      /* && (end_pt_ - pos).norm() < 0.5 */
      if (!pending_global_goal_ && (target_type_ == TARGET_TYPE::PRESET_TARGET) &&
          (wp_id_ < waypoint_num_ - 1) &&
          (end_pt_ - pos).norm() < no_replan_thresh_)
      {
        wp_id_++;
        planNextWaypoint(wps_[wp_id_]);
      }
      else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
      {
        if (t_cur > info->duration_ - 1e-2)
        {
          if (target_type_ != TARGET_TYPE::PRESET_TARGET)
          {
            if (planner_manager_->global_data_.via_waypoint_)
              resolveWaypointPassage(passage_min_distance_ <= waypoint_passage_tolerance_,
                  passage_min_distance_ <= waypoint_passage_tolerance_ ?
                    "Odometry confirmed passage through this waypoint." :
                    missedWaypointDetail(passage_min_distance_));
            if (staged_next_ && !staged_locked_)
              cancelStagedWaypoint("Inbound trajectory ended before Trav locked its next waypoint.");
            const bool more_waypoints = !waypoint_queue_.empty() ||
                (pending_global_goal_ && pending_global_goal_->via && !pending_global_goal_->reroute);
            const bool fresh_odom = have_odom_ && latest_odom_received_ &&
                std::chrono::steady_clock::now() - *latest_odom_received_ <= std::chrono::milliseconds(500);
            const double arrival_distance = fresh_odom && odom_pos_.allFinite() ?
                (odom_pos_ - end_pt_).norm() : std::numeric_limits<double>::infinity();
            const double closest_distance = std::min(active_goal_min_distance_, arrival_distance);
            const double completion_distance = more_waypoints && !strict_route_active_ ? closest_distance : arrival_distance;
            if (active_reported_goal_ && completion_distance > waypoint_passage_tolerance_)
            {
              if (more_waypoints && !strict_route_active_)
              {
                const std::string warning = missedWaypointDetail(closest_distance);
                RCLCPP_WARN(node_->get_logger(), "%s", warning.c_str());
                reportGoal(active_reported_goal_, GoalStatus::CANCELED, warning);
                active_reported_goal_.reset();
                resetActiveGoalDistance();
                joined_waypoint_route_ = false;
                last_local_goal_status_.clear();
                final_arrival_wait_.reset();
              }
              else
              {
                const auto now = std::chrono::steady_clock::now();
                if (!final_arrival_wait_)
                  final_arrival_wait_ = now;
                if (std::chrono::duration<double>(now - *final_arrival_wait_).count() < final_arrival_timeout_)
                  goto force_return;
                finishReportedGoal(GoalStatus::REJECTED, "Trajectory ended, but odometry did not confirm arrival at the active waypoint.");
              }
            }
            else
              finishReportedGoal(GoalStatus::REACHED, "Odometry confirmed arrival at the destination.");
          }
          have_target_ = false;
          have_trigger_ = false;
          if (pending_global_goal_ && pending_global_goal_->via && !pending_global_goal_->reroute &&
              !strict_route_active_)
          {
            auto next = *pending_global_goal_;
            next.via.reset();
            next.restart = true;
            pending_global_goal_.reset();
            requestGlobalReference(std::move(next));
          }

          if (!pending_global_goal_ && target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;
            planNextWaypoint(wps_[wp_id_]);
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
        }
        else if ((end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_ &&
                 periodicReplanNeeded(*info,t_cur))
        {
          changeFSMExecState(REPLAN_TRAJ, "PERIODIC");
        }
      }
      else if (t_cur > replan_thresh_ && periodicReplanNeeded(*info,t_cur))
      {
        changeFSMExecState(REPLAN_TRAJ, "PERIODIC");
      }

      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(have_target_ ? GEN_NEW_TRAJ : WAIT_TARGET, "FSM");
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = rclcpp::Clock().now();
    data_disp_pub_->publish(data_disp_);

  force_return:;
    // exec_timer_.start();
    if (exec_timer_ && exec_timer_->is_canceled())
    {
      // 取消状态下无需重新创建，可以复用现有计时器
      exec_timer_->reset();
    }
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
  {
    // callReboundReplan samples the predecessor on each attempt. Only
    // initialize from measured state when the native predecessor is absent.
    if (!nativeHasPredecessor())
    {
      start_pt_ = odom_pos_;
      start_vel_ = odom_vel_;
      start_acc_.setZero();
    }

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times && have_target_ && !local_cancel_->load(); i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {

    auto *info = &planner_manager_->local_data_;
    const auto elapsed = [info] {
      return (rclcpp::Clock().now() - info->start_time_).seconds();
    };
    const auto replan_from_odometry = [this, trial_times] {
      reportDiagnostic(active_reported_goal_, GoalStatus::LOCAL_RETRY,
          "[REPLAN] Previous spline expired or has insufficient samples; restarting local planning from odometry.");
      RCLCPP_INFO(node_->get_logger(), "Previous local spline has expired or has insufficient samples. Replanning from odometry.");
      return planFromGlobalTraj(trial_times);
    };

    const double t_cur = elapsed();
    if (nativeHasPredecessor())
    {
      // Geometry may need a fresh seed when the old spline ends or when the
      // destination changes. Its P/V/A boundary still comes from the command.
      if (callReboundReplan(watchdog_replan_, false)) return true;
      if (callReboundReplan(true,false)) return true;
      for (int i=0;i<trial_times && have_target_ && !local_cancel_->load();++i)
        if (callReboundReplan(true,true)) return true;
      return false;
    }
    if (!planner_manager_->canReuseLocalTrajectory(t_cur))
      return replan_from_odometry();

    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    bool success = callReboundReplan(watchdog_replan_, false);

    if (!success)
    {
      if (have_target_ && !planner_manager_->canReuseLocalTrajectory(elapsed()))
        return replan_from_odometry();

      reportDiagnostic(active_reported_goal_, GoalStatus::LOCAL_RETRY,
          "[REPLAN] Previous-spline initialization failed: " + planner_manager_->localPlanningFailure() +
          "; retry with polynomial/global-geometry initialization.");
      success = callReboundReplan(true, false);
      if (!success)
      {
        reportDiagnostic(active_reported_goal_, GoalStatus::LOCAL_RETRY,
            "[REPLAN] Polynomial/global-geometry attempt failed: " + planner_manager_->localPlanningFailure() +
            "; retry randomized initialization.");
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  void EGOReplanFSM::checkCollisionCallback()
  {
    refreshOdometry();
    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;
    
    px4_offboard_.poll();
    if (cancelIfTrackingLost()) return;
    if (recovering_ || (have_odom_ && have_target_ && px4_offboard_.ready() &&
        inflationStart(map, odom_pos_))) {
      handleEscape();
      return;
    }
    if (!px4_offboard_.ready() || pending_swarm_publish_ ||
        exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      reportDiagnostic(active_reported_goal_, GoalStatus::SAFETY_STOP, "[SAFETY] Odometry/depth input timed out; emergency stop.");
      RCLCPP_ERROR(node_->get_logger(), "Depth Lost! EMERGENCY_STOP");

      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    const double t_cur = (rclcpp::Clock().now() - info->start_time_).seconds();
    if (t_cur > info->duration_)
      return;
    const double fraction_end = info->duration_ * planner_manager_->getCollisionCheckFraction();
    const double end = t_cur < fraction_end ? fraction_end : info->duration_;
    const double speed_bound = info->velocity_traj_.getMaxControlPointNorm();
    if (!std::isfinite(end) || !std::isfinite(t_cur) || !std::isfinite(speed_bound))
    {
      changeFSMExecState(EMERGENCY_STOP, "INVALID_TRAJECTORY");
      return;
    }
    const double time_step = std::min(0.01, 0.5 * map->getResolution() / std::max(speed_bound, 1e-6));
    const double CLEARANCE = planner_manager_->getSwarmClearance();

    for (double t = std::max(0.0, t_cur);; t = std::min(t + time_step, end))
    {
      const Eigen::Vector3d position = info->position_traj_.evaluateDeBoorT(t);
      bool occ = !position.allFinite() || map->getInflateOccupancy(position);

      for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
      {
        if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        auto &other = planner_manager_->swarm_trajs_buf_.at(id);
        const double other_time = (info->start_time_ - other.start_time_).seconds() + t;
        if (other_time < 0.0 || other_time > other.duration_)
          continue;
        const double dist = (position - other.position_traj_.evaluateDeBoorT(other_time)).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {
        reportDiagnostic(active_reported_goal_, GoalStatus::LOCAL_RETRY,
            "[SAFETY] Predicted trajectory collision/invalid point in " + std::to_string(t - t_cur) +
            " s at (" + std::to_string(position.x()) + ", " + std::to_string(position.y()) +
            ", " + std::to_string(position.z()) + "); attempting local avoidance.");

        optional_replan_=false; watchdog_replan_=false;
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (!have_target_)
            return;  // Offboard cancellation already reset the FSM.
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            reportDiagnostic(active_reported_goal_, GoalStatus::SAFETY_STOP,
                "[SAFETY] Local avoidance failed; predicted collision inside emergency horizon. Reason: " +
                planner_manager_->localPlanningFailure());
            RCLCPP_WARN(node_->get_logger(), "Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);

            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            RCLCPP_WARN(node_->get_logger(), "current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
      if (t >= end)
        break;
    }
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    if (px4_offboard_.poll() || local_cancel_->load() || !have_target_ || !planner_manager_->global_data_.hasSmoothReference())
      return false;
    const auto offboard_generation = px4_offboard_.generation();
    auto &manager = *planner_manager_;
    auto &route = manager.global_data_;
    auto &local = manager.local_data_;
    std::optional<LocalTrajData> previous;
    Eigen::Vector3d old_target, old_velocity;
    if (nativeHasPredecessor() ||
        (px4_offboard_.ready() && (exec_state_ == REPLAN_TRAJ || exec_state_ == EXEC_TRAJ) &&
         local.start_time_.nanoseconds() != 0 &&
         (rclcpp::Clock().now() - local.start_time_).seconds() < local.duration_))
    {
      previous = local;
      old_target = local_target_pt_;
      old_velocity = local_target_vel_;
    }
    const double progress = route.last_progress_time_;
    const double previous_ref_start=route.local_reference_start_, previous_ref_end=route.local_reference_end_;
    const auto previous_mapping=route.local_knot_reference_times_;
    const auto restore=[&] {
      if(previous) local=*previous;
      route.last_progress_time_=progress;
      route.local_reference_start_=previous_ref_start;route.local_reference_end_=previous_ref_end;
      route.local_knot_reference_times_=previous_mapping;
      local_target_pt_=old_target;local_target_vel_=old_velocity;
    };
    manager.resetLocalDiagnostics();
    double seed_elapsed=-1.0;
    if(previous) {
      if (!sampleNativeCommand(*previous,start_pt_,start_vel_,start_acc_))
        return false;
      const auto sample_time=rclcpp::Clock().now();
      seed_elapsed=(sample_time-previous->start_time_).seconds();
      reportDiagnostic(active_reported_goal_, GoalStatus::GLOBAL_READY,
          "[NATIVE] Local seed from predecessor spline/endpoint hold, not odometry.");
    }
    getLocalTarget();

    auto map = planner_manager_->grid_map_;
    map->setSearchCancellation(local_cancel_);
    const double scale = 1.0;
    bool plan_and_refine_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
            (have_new_target_ || flag_use_poly_init || !previous || !manager.canReuseLocalTrajectory(seed_elapsed)),
            flag_randomPolyTraj, !watchdog_replan_, scale, previous.has_value(), seed_elapsed);
    map->setSearchCancellation(nullptr);
    if (previous && (!plan_and_refine_success || !manager.prepareWaypointHandoff(*previous)))
    {
      restore();
      plan_and_refine_success = false;
    }
    if (px4_offboard_.poll())
      return false;
    if (local_cancel_->load())
    {
      if (previous && plan_and_refine_success)
      {
        restore();
      }
      manager.setLocalPlanningFailure("Local candidate superseded before publication.");
      return false;
    }
    if(plan_and_refine_success && previous && optional_replan_ && progress_candidate_check_enabled_ &&
       !have_new_target_ && !pending_global_goal_ && !prepared_continuation_) {
      const auto switch_time=local.start_time_;
      const double old_elapsed=(switch_time-previous->start_time_).seconds();
      if(safeToRetain(*previous,(rclcpp::Clock().now()-previous->start_time_).seconds()) &&
         old_elapsed>=0.0 && previous->duration_-old_elapsed>=replan_progress_horizon_) {
        const double old_end=std::min(previous->duration_,old_elapsed+replan_progress_horizon_);
        const double horizon=std::min(replan_progress_horizon_,local.duration_);
        const double old_progress=referenceProgress(previous->position_traj_.evaluateDeBoorT(old_elapsed),
                                                      previous->position_traj_.evaluateDeBoorT(old_end));
        const double new_progress=referenceProgress(local.position_traj_.evaluateDeBoorT(0),
                                                      local.position_traj_.evaluateDeBoorT(horizon));
        if(progress_diagnostics_enabled_) reportDiagnostic(active_reported_goal_,GoalStatus::GLOBAL_READY,
            "[REPLAN] old progress="+std::to_string(old_progress)+" m; new="+std::to_string(new_progress)+" m");
        if(old_progress>1e-4 && new_progress<replan_min_progress_ratio_*old_progress) {
          restore();
          reportLocalDiagnostics(active_reported_goal_,false,"[LOCAL] Optional replacement vetoed");
          reportDiagnostic(active_reported_goal_,GoalStatus::TRAJECTORY_READY,
              "[REPLAN] KEEP_ACTIVE; optional candidate would reduce forward progress.");
          return true;
        }
      }
    }
    if(plan_and_refine_success) have_new_target_ = false;

    RCLCPP_DEBUG(node_->get_logger(),"[REFINE_RESULT] success=%d",static_cast<int>(plan_and_refine_success));

    const auto diagnostic_goal = active_reported_goal_ ? active_reported_goal_ :
        (pending_global_goal_ ? pending_global_goal_->reported_goal : std::nullopt);
    if (plan_and_refine_success && !publishLocalSpline(offboard_generation))
    {
      if (previous)
      {
        restore();
        manager.setLocalPlanningFailure("Local publication refused.");
      }
      reportLocalDiagnostics(diagnostic_goal, false, "[LOCAL] Publication refused");
      px4_offboard_.poll();
      return false;
    }
    reportLocalDiagnostics(diagnostic_goal, plan_and_refine_success,
        std::string("[LOCAL] ") +
        (flag_randomPolyTraj ? "Randomized initialization requested" :
         (flag_use_poly_init ? "Polynomial/global geometry initialization" : "Previous-spline initialization")));

    if (plan_and_refine_success)
      reportLocalGoal(GoalStatus::TRAJECTORY_READY, px4_offboard_.ready() ?
          "A safe flight segment is ready and was sent to the trajectory controller." : "Safe local trajectory ready. Waiting for PX4 Offboard mode.");

    return plan_and_refine_success;
  }

  bool EGOReplanFSM::publishLocalSpline(uint64_t offboard_generation)
  {
    auto info = &planner_manager_->local_data_;

    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.planner_session = planner_session_;
    bspline.traj_id = info->traj_id_;
    bspline.goal_reference_traj_id = goal_reference_traj_id_;
    // Keep the existing message schema; future-time activation is no longer supported.
    bspline.scheduled_handoff = false;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();

    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    /* 1. publish traj to traj_server */
    bool published = false;
    return px4_offboard_.publishIfCurrent(offboard_generation, recovering_, [&] {
          std::lock_guard<std::mutex> lock(goal_input_mutex_);
          if (!newest_goal_ && pending_stops_.empty())
          {
            bspline_pub_->publish(bspline);
            published = true;
          }
        }) && published;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
  {
    if (!px4_offboard_.ready())
    {
      pending_swarm_publish_ = startup_pub;
      return;
    }

    auto info = &planner_manager_->local_data_;

    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.planner_session = planner_session_;
    bspline.traj_id = info->traj_id_;
    bspline.goal_reference_traj_id = goal_reference_traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();

    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      // swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
      swarm_trajs_pub_->publish(multi_bspline_msgs_buf_);
    }

    broadcast_bspline_pub_->publish(bspline);
  }

  nav_msgs::msg::Path EGOReplanFSM::previewGoal(const PreviewContext &context, const GoalPose &goal,
                                              double tolerance, std::string &rejection_reason,
                                              std::string &frontier_status, uint8_t *suggestion_type,
                                              SearchAltitude altitude, bool *no_route_in_band)
  {
    using namespace std::chrono_literals;
    auto map = context.map;
    if (!map)
    {
      rejection_reason = "Waiting for EGO’s first map snapshot. Try again shortly.";
      return {};
    }
    Eigen::Vector3d search_start = context.odometry.value_or(Eigen::Vector3d::Zero());
    bool recovering_start = false;
    const bool known_free_only = map->useFreeSpaceOnly();
    const bool global_astar = use_astar_global_ && known_free_only;
    if (goal.header.frame_id != "map")
      rejection_reason = "The goal must be in the map frame. Set RViz Fixed Frame to map.";
    else if (!context.odometry || !context.odometry->allFinite())
      rejection_reason = "Waiting for valid drone odometry.";
    else if (!altitude.valid())
      rejection_reason = "Altitude bounds must be finite with min_z below max_z.";
    else if (!altitude.contains(search_start.z()) || !altitude.contains(goal.pose.position.z))
      rejection_reason = "The drone and goal must both be inside the requested altitude range.";
    else if (altitude.enabled && !global_astar)
      rejection_reason = "Altitude-restricted previews require global known-free path search.";
    else if (map->waitingForOctomap())
      rejection_reason = "Waiting for a usable full OctoMap.";
    else if (!map->isInMap((*context.odometry)))
      rejection_reason = "The drone's current position is outside the planner map bounds.";
    else if (map->getInflateOccupancy((*context.odometry)) > 0 &&
             (!known_free_only || !map->isUnseen((*context.odometry))))
    {
      const auto exit = inflationStart(map, search_start) ? escapePoint(map, search_start) : std::nullopt;
      if (!exit || !altitude.contains(exit->z()))
        rejection_reason = "Drone inside obstacle clearance. No verified exit available.";
      else {
        search_start = *exit;
        recovering_start = true;
      }
    }
    if (!rejection_reason.empty())
      return {};

    const auto &p = goal.pose.position;
    const Eigen::Vector3d requested(p.x, p.y, p.z);
    if (!requested.allFinite())
    {
      rejection_reason = "The goal coordinates must be finite.";
      return {};
    }

    const auto now = std::chrono::steady_clock::now();
    const auto timeout = node_->get_parameter("fsm/goal_preview_timeout_ms").as_int();
    const auto deadline = now + std::chrono::milliseconds(std::max<int64_t>(1, timeout));
    std::vector<Eigen::Vector3d> path;
    bool search_limit_hit = false;
    using Response = ego_planner_interfaces::srv::PreviewGoal::Response;
    const bool allow_offer = suggestion_type && tolerance > 0.0;
    std::vector<Eigen::Vector3d> nearby_centers;
    const bool blocked_boundary = global_astar && map->usesGlobalOctree() &&
        map->blockedGlobalGoalBoundary(requested, allow_offer ? &nearby_centers : nullptr);
    if (!map->isInMap(requested))
      rejection_reason = "The point is outside the planner map bounds.";
    else if (blocked_boundary)
      rejection_reason = "The exact goal touches an unknown or blocked voxel boundary.";
    else if (map->getOccupancy(requested) > 0)
      rejection_reason = "The goal voxel is occupied in the map. Move the marker into free space.";
    else if (known_free_only ? map->isUnseen(requested) : map->isUnknown(requested))
      rejection_reason = "The goal voxel is unscanned. Move the marker into mapped free space.";
    else if (map->getInflateOccupancy(requested) > 0)
      rejection_reason = "The goal voxel is inside inflated obstacle clearance. Move the marker farther from the obstacle.";
    else if ((requested - (*context.odometry)).norm() < goal_min_distance_)
      rejection_reason = "The goal is less than " + std::to_string(goal_min_distance_) + " m from the drone.";
    else if (global_astar && !map->searchFreePath(search_start, requested, path, true, deadline, &search_limit_hit, nullptr, altitude))
    {
      path.clear();
      if (altitude.enabled && no_route_in_band && !search_limit_hit && !map->searchCanceled() &&
          std::chrono::steady_clock::now() < deadline)
        *no_route_in_band = true;
      rejection_reason = search_limit_hit ?
          "The route search reached its time or node limit before verifying a path." :
          altitude.enabled ? "No known-free route was found inside the requested altitude range." :
          "The goal voxel is free, but no connected known-free route was found from the drone.";
    }

    // A single pose confirms the destination alone in local planning mode.
    if (!global_astar && rejection_reason.empty())
      path.push_back(requested);

    if (blocked_boundary && allow_offer)
    {
      for (const auto &center : nearby_centers)
      {
        if (map->searchCanceled() || std::chrono::steady_clock::now() >= deadline)
          break;
        if ((center - requested).norm() <= tolerance && (center - (*context.odometry)).norm() >= goal_min_distance_ &&
            map->searchFreePath(search_start, center, path, true, deadline, &search_limit_hit, nullptr, altitude))
        {
          *suggestion_type = Response::SUGGESTION_VOXEL_CENTER;
          break;
        }
      }
    }

    // Only explicit goal previews can offer substitutes. Keep exact checks,
    // minimum-distance rejections and the existing boundary offer unchanged.
    if (allow_offer && std::isfinite(tolerance) && path.empty() && !rejection_reason.empty() &&
        (requested - *context.odometry).norm() >= goal_min_distance_ &&
        node_->get_parameter("fsm/goal_suggestion_search_free_voxels").as_bool())
    {
      const auto limit = node_->get_parameter("fsm/goal_suggestion_max_candidates").as_int();
      const double dz = node_->get_parameter("fsm/goal_suggestion_max_z_difference").as_double();
      if (limit < 1 || limit > 1000 || !std::isfinite(dz) || dz < 0)
        throw std::invalid_argument("Invalid goal suggestion limits");

      // Clip in world coordinates before converting potentially huge tolerances
      // to indices. Retain only the closest K, with deterministic tie order.
      Eigen::Vector3d origin, size;
      map->getRegion(origin, size);
      const Eigen::Vector3d extent(tolerance, tolerance, std::min(tolerance, dz));
      const Eigen::Vector3d low = (requested - extent).cwiseMax(origin);
      const Eigen::Vector3d high = (requested + extent).cwiseMin(origin + size);
      std::multimap<double, Eigen::Vector3d> nearest;
      const auto expired = [&] {
        return map->searchCanceled() || std::chrono::steady_clock::now() >= deadline;
      };
      if ((low.array() <= high.array()).all())
      {
        Eigen::Vector3i first, last;
        map->posToIndex(low, first);
        map->posToIndex(high, last);
        map->boundIndex(first);
        map->boundIndex(last);
        for (int x = first.x(); x <= last.x() && !expired(); ++x)
          for (int y = first.y(); y <= last.y() && !expired(); ++y)
            for (int z = first.z(); z <= last.z(); ++z)
            {
              Eigen::Vector3d center;
              map->indexToPos(Eigen::Vector3i(x, y, z), center);
              const double d2 = (center - requested).squaredNorm();
              if (!altitude.contains(center.z()) || d2 > tolerance * tolerance || std::abs(center.z() - requested.z()) > dz + 1e-9 ||
                  (nearest.size() == size_t(limit) && d2 >= nearest.rbegin()->first) ||
                  (center - *context.odometry).norm() < goal_min_distance_ ||
                  !map->isKnownFreePosition(center) || map->getOccupancy(center) > 0)
                continue;
              nearest.emplace(d2, center);
              if (nearest.size() > size_t(limit))
                nearest.erase(std::prev(nearest.end()));
            }
      }
      for (const auto &entry : nearest)
      {
        if (expired()) break;
        std::vector<Eigen::Vector3d> route;
        const auto &center = entry.second;
        if (map->searchFreePath(search_start, center, route, true, deadline, &search_limit_hit, nullptr, altitude) &&
            !route.empty() && (route.back() - center).norm() < 1e-5)
        {
          path = std::move(route);
          *suggestion_type = Response::SUGGESTION_VOXEL_CENTER;
          break;
        }
      }
    }

    if (!rejection_reason.empty() && path.empty())
    {
      if (!(tolerance > 0.0))
        return {};
      if (map->searchCanceled() || std::chrono::steady_clock::now() >= deadline)
      {
        frontier_status = "The preview time limit expired before a frontier could be checked.";
        return {};
      }
      if (!context.frontiers || context.frontiers->header.frame_id != "map" ||
          now - context.frontier_received > 3s)
      {
        frontier_status = "No recent OctoMap frontier data is available.";
        return {};
      }

      std::vector<Eigen::Vector3d> candidates;
      for (const auto &pose : context.frontiers->poses)
      {
        const auto &c = pose.position;
        const Eigen::Vector3d center(c.x, c.y, c.z);
        if (!center.allFinite() || !altitude.contains(center.z()) || !map->isInMap(center))
          continue;
        const bool free = known_free_only ? map->isKnownFreePosition(center) :
            !map->isUnknown(center) && map->getOccupancy(center) == 0 && map->getInflateOccupancy(center) == 0;
        if (free && (center - requested).norm() <= tolerance &&
            (center - (*context.odometry)).norm() >= goal_min_distance_)
          candidates.push_back(center);
      }
      if (candidates.empty())
      {
        frontier_status = "No frontier center passed the known-free and minimum-distance checks.";
        return {};
      }
      std::sort(candidates.begin(), candidates.end(), [&](const auto &a, const auto &b) {
        return (a - requested).squaredNorm() < (b - requested).squaredNorm();
      });
      bool frontier_limit_hit = false;
      for (const auto &candidate : candidates)
      {
        if (!global_astar)
        {
          path.push_back(candidate);
          // Existing goal tools show the rejection reason beside the suggestion.
          rejection_reason += " Route unverified for the proposed frontier in local planning mode.";
          break;
        }
        if (map->searchCanceled() || std::chrono::steady_clock::now() >= deadline)
          break;
        if (map->searchFreePath(search_start, candidate, path, true, deadline, &search_limit_hit, nullptr, altitude))
          break;
        frontier_limit_hit |= search_limit_hit;
      }
      if (path.empty())
      {
        frontier_status = frontier_limit_hit || map->searchCanceled() || std::chrono::steady_clock::now() >= deadline ?
            "The frontier search reached its time or node limit before finding an alternative." :
            "No frontier center was connected to the drone through known free space.";
        return {};
      }
    }

    if (suggestion_type && !rejection_reason.empty() && *suggestion_type == Response::SUGGESTION_NONE)
      *suggestion_type = Response::SUGGESTION_FRONTIER;

    nav_msgs::msg::Path plan;
    plan.header.frame_id = "map";
    plan.header.stamp = node_->now();
    if (recovering_start) {
      path.insert(path.begin(), search_start);
      path.insert(path.begin(), *context.odometry);
    }
    for (const auto &point : path)
    {
      if (!altitude.contains(point.z()))
      {
        rejection_reason = "The preview exceeded the requested altitude range.";
        return {};
      }
      geometry_msgs::msg::PoseStamped waypoint;
      waypoint.header = plan.header;
      waypoint.pose.position.x = point.x();
      waypoint.pose.position.y = point.y();
      waypoint.pose.position.z = point.z();
      waypoint.pose.orientation.w = 1.0;
      plan.poses.push_back(waypoint);
    }
    return plan;
  }

  bool EGOReplanFSM::globalPathBlocked()
  {
    auto &gd = planner_manager_->global_data_;
    auto map = planner_manager_->grid_map_;
    double travelled = 0.0;
    Eigen::Vector3d last = odom_pos_;
    for (double t = gd.last_progress_time_; t < gd.global_duration_ && travelled < planning_horizen_; t += 0.05)
    {
      const Eigen::Vector3d p = gd.referencePosition(t);
      travelled += (p - last).norm();
      last = p;
      if ((p - odom_pos_).norm() < 0.3)
        continue;   // ignore the voxels around the body
      if (map->getInflateOccupancy(p) != 0)
        return true;
    }
    return false;
  }

  bool EGOReplanFSM::hasFreshHoldOdometry() const
  {
    return latest_odom_received_ &&
        std::chrono::steady_clock::now() - *latest_odom_received_ <= std::chrono::milliseconds(200);
  }

  bool EGOReplanFSM::resolveCloseStandaloneGoal()
  {
    if (!have_target_ || !active_reported_goal_ || target_type_ == TARGET_TYPE::PRESET_TARGET ||
        strict_route_active_ || pending_global_goal_ || !waypoint_queue_.empty() ||
        waypoint_being_passed_ || planner_manager_->global_data_.via_waypoint_ ||
        !px4_offboard_.ready() || !hasFreshHoldOdometry() || !odom_pos_.allFinite() ||
        (odom_pos_ - end_pt_).norm() >= EGOPlannerManager::min_local_plan_distance)
      return false;

    const auto &map = planner_manager_->grid_map_;
    const auto is_safe = [&](const Eigen::Vector3d &position) {
      return map->useFreeSpaceOnly() ? map->isKnownFreePosition(position) :
          map->isInMap(position) && map->getInflateOccupancy(position) == 0;
    };
    const auto &goal = active_reported_goal_->pose.position;
    const Eigen::Vector3d requested(goal.x, goal.y, goal.z);
    const bool reached = !map->getOdomDepthTimeout() && odom_vel_.norm() < settled_velocity_threshold_ &&
        (requested - odom_pos_).norm() <= waypoint_passage_tolerance_ &&
        is_safe(odom_pos_) && is_safe(requested);
    if (!commandReplacementHold())
      return false;
    have_target_ = false;
    have_trigger_ = false;
    have_new_target_ = false;
    finishReportedGoal(reached ? GoalStatus::REACHED : GoalStatus::REJECTED,
        reached ? "Odometry confirmed safe arrival at the nearby goal." :
        "Goal became too close for a local trajectory without confirmed safe arrival. Holding position.");
    changeFSMExecState(WAIT_TARGET, "CLOSE_GOAL");
    return true;
  }

  bool EGOReplanFSM::commandReplacementHold()
  {
    refreshOdometry();
    auto &active = planner_manager_->local_data_;
    const auto now = rclcpp::Clock().now();
    Eigen::Vector3d last_command = Eigen::Vector3d::Constant(
        std::numeric_limits<double>::quiet_NaN());
    if (active.start_time_.nanoseconds() != 0 && std::isfinite(active.duration_) && active.duration_ > 0.0)
    {
      const auto start = px4_offboard_.executionStart(active.start_time_);
      last_command = active.position_traj_.evaluateDeBoorT(
          std::clamp((now - start).seconds(), 0.0, active.duration_));
    }

    const double odometry_age = latest_odom_received_ ?
        std::chrono::duration<double>(std::chrono::steady_clock::now() - *latest_odom_received_).count() :
        std::numeric_limits<double>::infinity();
    const bool fresh = hasFreshHoldOdometry();
    const auto &map = planner_manager_->grid_map_;
    if (!fresh && (!last_command.allFinite() || !map->isKnownFreePosition(last_command)))
    {
      RCLCPP_WARN(node_->get_logger(),
          "[HOLD] odometry age=%.3f s; last command is unavailable or no longer known free.", odometry_age);
      return false;
    }

    const Eigen::Vector3d hold = fresh ? odom_pos_ : last_command;
    RCLCPP_INFO(node_->get_logger(), "[HOLD] source=%s odometry_age=%.3f s position=(%.3f, %.3f, %.3f) command_step=%.3f m",
        fresh ? "fresh_odometry" : "last_safe_command", odometry_age,
        hold.x(), hold.y(), hold.z(), (hold - last_command).norm());
    return callEmergencyStop(hold);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos, std::optional<double> hold_yaw)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.planner_session = planner_session_;
    bspline.traj_id = info->traj_id_;
    if (hold_yaw)
    {
      // A single yaw point on this constant spline is a measured-heading hold.
      goal_reference_traj_id_ = info->traj_id_;
      bspline.yaw_pts.push_back(*hold_yaw);
    }
    bspline.goal_reference_traj_id = goal_reference_traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);

    return true;
  }

  void EGOReplanFSM::getLocalTarget()
  {
    auto &route = planner_manager_->global_data_;
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = route.last_progress_time_;
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = route.referencePosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // Important cornor case!
        for (; t < planner_manager_->global_data_.global_duration_; t += t_step)
        {
          Eigen::Vector3d pos_t_temp = route.referencePosition(t);
          double dist_temp = (pos_t_temp - start_pt_).norm();
          if (dist_temp < planning_horizen_)
          {
            pos_t = pos_t_temp;
            dist = (pos_t - start_pt_).norm();
            RCLCPP_DEBUG(node_->get_logger(),"[LOCAL_TARGET_CORNER_CASE]");
            break;
          }
        }
      }

      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    if (t >= planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = route.hasGridRoute() ? route.referencePosition(route.global_duration_) : end_pt_;
      route.last_progress_time_ = dist_min_t;
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else if (route.usesFallbackReference())
    {
      local_target_vel_.setZero();
    }
    else
    {
      local_target_vel_ = route.referenceVelocity(std::min(t, route.global_duration_));
      if (route.hasSmoothReference() && planner_manager_->adaptiveGlobalSplineEnabled())
      {
        const double limit = planner_manager_->pp_.max_vel_;
        local_target_vel_ = local_target_vel_.cwiseMax(-limit).cwiseMin(limit);
      }
    }

    route.local_reference_start_ = dist_min_t;
    route.local_reference_end_ = std::min(t, route.global_duration_);

    // free-space-only: pull the local target back only if it is in UNSEEN space
    auto map = planner_manager_->grid_map_;
    if (map->useFreeSpaceOnly() && map->isUnseen(local_target_pt_))
    {
      Eigen::Vector3d dir = start_pt_ - local_target_pt_;
      const double len = dir.norm();
      if (len > 1e-3)
      {
        dir /= len;
        const double res = map->getResolution();
        for (double d = res; d < len; d += res)
        {
          Eigen::Vector3d p = local_target_pt_ + dir * d;
          if (map->getInflateOccupancy(p) == 0)
          {
            local_target_pt_ = p;
            local_target_vel_.setZero();
            break;
          }
        }
      }
    }
  }

} // namespace ego_planner
