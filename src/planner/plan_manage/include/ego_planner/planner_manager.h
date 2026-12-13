#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <functional>
#include <string>
#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <traj_utils/msg/data_disp.hpp>
#include <plan_env/grid_map.h>
#include <plan_env/obj_predictor.h>
#include <traj_utils/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/planning_visualization.h>

namespace ego_planner
{

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  class EGOPlannerManager
  {
    // SECTION stable
  public:
    static constexpr double min_local_plan_distance = 0.20;

    EGOPlannerManager();
    ~EGOPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                       Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, bool flag_polyInit, bool flag_randomPolyTraj, bool allow_global_reference = true,
                       double knot_scale = 1.0, bool hot_start = false, double previous_seed_elapsed = -1.0);
    bool canReuseLocalTrajectory(double elapsed);
    void installEscape(const UniformBspline &spline) {
      updateTrajInfo(spline, rclcpp::Clock().now());
    }
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    std::optional<GlobalTrajData> buildGlobalReference(
        const GridMap::Ptr &map, SwarmTrajData swarm,
        const Eigen::Vector3d &start, const Eigen::Vector3d &velocity,
        const Eigen::Vector3d &goal, bool exact, bool use_astar, std::string &failure,
        const std::function<void()> &on_fit,
        const std::optional<Eigen::Vector3d> &via = std::nullopt);
    bool prepareWaypointHandoff(const LocalTrajData &previous);
    // Scheduled mode validates a finished candidate without editing controls.
    bool validateHandoffWindow(LocalTrajData &trajectory, double begin, double end,
                               double budget_ms, const char **reason);
    static void evaluateLocalCommand(LocalTrajData &trajectory, const rclcpp::Time &time,
                                     Eigen::Vector3d &position, Eigen::Vector3d &velocity,
                                     Eigen::Vector3d &acceleration);
    const std::string &localPlanningFailure() const { return local_planning_failure_; }
    void resetLocalDiagnostics() { local_diagnostics_.clear(); local_planning_failure_.clear(); }
    void setLocalPlanningFailure(const std::string &reason) { local_planning_failure_ = reason; }
    const std::vector<std::string> &localDiagnostics() const { return local_diagnostics_; }
    const std::vector<std::string> &globalDiagnostics() const { return global_diagnostics_; }
    bool validateGlobalReference(GlobalTrajData &route, const char **reason);

    bool adaptiveGlobalSplineEnabled() const { return global_spline_adaptive_enabled_; }

    void initPlanModules(rclcpp::Node::SharedPtr &node, PlanningVisualization::Ptr vis = NULL);

    void deliverTrajToOptimizer(void) { bspline_optimizer_->setSwarmTrajs(&swarm_trajs_buf_); };

    void setDroneIdtoOpt(void) { bspline_optimizer_->setDroneId(pp_.drone_id); global_optimizer_->setDroneId(pp_.drone_id); }

    double getSwarmClearance(void) { return bspline_optimizer_->getSwarmClearance(); }

    double getCollisionCheckFraction() const { return bspline_optimizer_->getCollisionCheckFraction(); }
    bool checkCollision(int drone_id);
    

    PlanParameters pp_;
    LocalTrajData local_data_;
    GlobalTrajData global_data_;
    GridMap::Ptr grid_map_;
    fast_planner::ObjPredictor::Ptr obj_predictor_;    
    SwarmTrajData swarm_trajs_buf_;

  private:
    /* main planning algorithms & modules */
    double localKnotInterval() const;
    PlanningVisualization::Ptr visualization_;

    // ros::Publisher obj_pub_; //zx-todo 

    BsplineOptimizer::Ptr bspline_optimizer_, global_optimizer_;

    bool global_spline_adaptive_enabled_ = true;
    double global_spline_sample_spacing_ = 0.25;
    int global_spline_max_samples_ = 128;
    double global_spline_turn_weight_ = 1.0;
    int global_spline_retime_retries_ = 2;
    int global_spline_budget_ms_ = 15;

    bool local_progress_cost_enabled_ = true;
    double local_progress_horizon_ = 2.0, local_progress_weight_ = 1.0, local_progress_fraction_ = 0.6;
    bool local_skip_feasible_refinement_ = true, local_qp_repair_enabled_ = true;
    bool local_adaptive_knot_enabled_ = true, local_preserve_global_timing_ = true;
    bool local_use_global_geometry_seed_ = true;
    bool local_preserve_previous_timing_ = true, local_adaptive_start_enabled_ = true;
    double local_max_knot_interval_ = 0.65, local_endpoint_tolerance_ = 0.25;
    double local_validation_budget_ms_ = 30.0, local_qp_budget_ms_ = 20.0;
    int local_max_spans_ = 128, local_qp_iterations_ = 2000;
    bool validateLocalCandidate(UniformBspline &spline, const Eigen::Vector3d &target,
                                const char **reason);
    int adaptiveSpans(double duration, int spans, const vector<Eigen::Vector3d> &derivatives) const;
    int local_refine_retime_retries_ = 2;
    std::string local_retime_mode_ = "interior";
    std::string local_feasibility_mode_ = "exact_extrema";
    bool checkLocalFeasibility(UniformBspline &spline, double &ratio,
                               std::string *decision = nullptr);
    std::string localFeasibilityDetails(UniformBspline &spline);
    std::string local_planning_failure_;
    // Separate storage for the local executor and the single global worker.
    std::vector<std::string> local_diagnostics_, global_diagnostics_;

    int continous_failures_count_{0};

    bool sampleTrackingReference(std::vector<Eigen::Vector3d> &points);
    bool validateGlobalSpline(GridMap &map, UniformBspline &spline, double begin, double end,
                              std::chrono::steady_clock::time_point deadline, const char **reason = nullptr);
    bool optimizeGlobalSpline(GridMap &map, GlobalTrajData &route, const vector<Eigen::Vector3d> &points,
                              const vector<Eigen::Vector3d> &derivatives, GlobalTrajData::SplineFit fit,
                              std::chrono::steady_clock::time_point deadline, std::string &failure);
    bool fitGlobalSeeds(GridMap &map, GlobalTrajData &route, const vector<Eigen::Vector3d> &seed,
                        const vector<double> &seed_times, const vector<Eigen::Vector3d> &derivatives,
                        std::string &failure);
    bool fitSegmentSpline(GridMap &map, GlobalTrajData &route, const vector<Eigen::Vector3d> &points,
                          const vector<double> &point_times, std::chrono::steady_clock::time_point deadline,
                          std::string &failure);
    bool fitGlobalRoute(GridMap &map, GlobalTrajData &route,
                        const Eigen::Vector3d &start, const Eigen::Vector3d &velocity,
                        const vector<Eigen::Vector3d> &waypoints,
                        const vector<Eigen::Vector3d> &raw_route, std::string &failure,
                        const std::optional<Eigen::Vector3d> &via);
    bool sampleGridRoute(const Eigen::Vector3d &start, const Eigen::Vector3d &end,
                         vector<Eigen::Vector3d> &samples);

    void updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now);

    void reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio, Eigen::MatrixXd &ctrl_pts, double &dt,
                        double &time_inc);

    bool refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points,
                        const Eigen::Vector3d &start_position, const Eigen::Vector3d &target);

    // !SECTION stable

    // SECTION developing

  public:
    typedef unique_ptr<EGOPlannerManager> Ptr;

    // !SECTION
  };
} // namespace ego_planner

#endif
