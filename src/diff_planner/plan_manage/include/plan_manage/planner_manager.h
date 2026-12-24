#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_
#include <optimizer/guide8_body.hpp>

#include <stdlib.h>
#include <functional>
#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <optimizer/trajectory_optimizer.h>
#include <traj_utils/DataDisp.h>
#include <std_msgs/String.h>
#include <plan_env/grid_map.h>
#include <plan_manage/observed_ring.hpp>
#include <traj_utils/plan_container.hpp>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <traj_utils/planning_visualization.h>
#include <optimizer/poly_traj_utils.hpp>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PositionCommand.h>

namespace diff_planner
{

  struct MaplessCollisionWitness
  {
    bool valid{false};
    double trajectory_time_sec{0.0};
    Eigen::Vector3d obstacle_point{Eigen::Vector3d::Zero()};
    Eigen::Vector3d body_position{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d body_rotation{Eigen::Matrix3d::Identity()};
    double box_surface_distance{0.0};
  };

  struct MaplessVerificationFailure
  {
    const char *reason{nullptr};
    double time_sec{0.0};
    double checked_through_sec{-1.0};
    bool outside_fov{false};
    Eigen::Vector3d ray_probe{Eigen::Vector3d::Zero()};
    bool has_ray_hit{false};
    Eigen::Vector3d ray_hit{Eigen::Vector3d::Zero()};
    bool braking_probe{false};
    bool incomplete_observation{false};
  };

  struct MaplessBrakingPreview
  {
    double speed_limit{std::numeric_limits<double>::infinity()};
    double time_sec{0.0};
    double first_limited_time_sec{std::numeric_limits<double>::infinity()};
    double scan_stamp{0.0};
    bool checked{false};
  };

  // Optional references to the sensor messages read by one verification call.
  struct MaplessVerificationTrace
  {
    double now{0.0}, start_time{0.0};
    double command_stamp{0.0}, command_yaw{0.0}, command_rate{0.0};
    bool emergency_hold{false};
    std::vector<double> ray_stamps, odom_stamps;
  };

  // Optional evidence from the actual activation path. Kept separate from the
  // earlier candidate check so a replay can distinguish a good proposal from
  // a trajectory that really passed the handoff gate.
  struct MaplessActivationTrace
  {
    bool attempted{false}, old_prefix_checked{false}, old_prefix_passed{false};
    bool candidate_checked{false}, candidate_passed{false}, committed{false};
    double planned_switch_time{0.0}, first_schedule_check_time{0.0};
    double validation_start_time{0.0}, activation_time{0.0};
    double old_prefix_from{0.0}, old_prefix_horizon{0.0};
    double position_delta{0.0}, velocity_delta{0.0}, acceleration_delta{0.0};
    MaplessVerificationTrace old_prefix, candidate;
  };

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  class DiffPlannerManager
  {
    // SECTION stable
  public:
    DiffPlannerManager();
    ~DiffPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    void initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis = NULL);
    bool computeInitState(
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt,
        const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
        const bool flag_randomPolyTraj, const double &ts, poly_traj::MinJerkOpt &initMJO,
        double planned_switch_time = 0.0);
    bool reboundReplan(
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const Eigen::Vector3d &end_pt,
        const Eigen::Vector3d &end_vel, const bool flag_polyInit,
        const bool flag_randomPolyTraj, const bool touch_goal,
        const double planned_switch_time = 0.0, double *observation_yaw = nullptr,
        bool observation_continuation = false, bool observation_look_supported = false,
        bool early_side_gate = false);
    bool planGlobalTrajWaypoints(
        const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
        const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    void getLocalTarget(
        const double planning_horizen,
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &global_end_pt,
        Eigen::Vector3d &local_target_pos, Eigen::Vector3d &local_target_vel,
        bool &touch_goal);
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    bool commitMaplessBraking(double planned_switch_time);
    bool commitMaplessShortRecovery(const Eigen::Matrix3d &start, const Eigen::Vector3d &goal,
                                    bool observation_look_supported = false);
    bool checkCollision(int drone_id);
    bool setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal,
                            const double planned_switch_time = 0.0, bool require_full_observation = false,
                            MaplessActivationTrace *activation_trace = nullptr,
                            bool extended_preview = false, double braking_preview_s = 0.0,
                            double look_yaw = std::numeric_limits<double>::quiet_NaN(),
                            bool check_known_hits_to_end = false);
    double lastMaplessSwitchWaitSeconds() const { return mapless_switch_wait_s_; }
    void markMaplessEmergencyHold();
    bool isMaplessMode() const { return mapless_mode_; }
    bool maplessEmergencyHoldActive() const { return mapless_emergency_hold_latched_; }
    bool maplessObservationApproachActive() const
    {
      return mapless_ring_approach_active_ || mapless_viewpoint_active_ || mapless_route_prefix_active_;
    }
    bool maplessUnfinishedBypass(const Eigen::Vector3d &position, double now, int trajectory_id) const
    {
      const double age = now - mapless_route_intent_stamp_;
      return trajectory_id > 0 && trajectory_id == mapless_verified_bypass_id_ &&
          mapless_route_intent_active_ && age >= 0.0 && age <= 8.0 &&
          (mapless_route_intent_has_exit_
              ? (position - mapless_route_intent_exit_).dot(mapless_route_intent_tangent_) < -0.15
              : (position - mapless_route_intent_obstacle_).dot(mapless_route_intent_tangent_) <=
                  0.5 * mapless_body_x_ + mapless_clearance_ + 0.20);
    }
    bool maplessCorridorActive() const { return mapless_route_intent_has_exit_; }
    bool maplessLearnedPrefixActive() const { return mapless_route_prefix_active_; }
    bool maplessAdaptiveBrakingEnabled() const { return mapless_adaptive_braking_; }
    bool maplessBrakingActive() const { return mapless_braking_active_; }
    bool maplessMovingLookEnabled() const { return mapless_moving_look_trial_; }
    double maplessActiveLookYaw() const { return mapless_active_look_yaw_; }
    bool maplessHasAlignedLookScan(double after_stamp) const;
    void rememberMaplessBrakingProbe(const MaplessVerificationFailure &failure);
    void clearMaplessBrakingProbe() { mapless_pending_look_stamp_ = 0.0; }
    void clearMaplessLateralRecovery() { mapless_have_lateral_origin_ = false; }
    // Timestamp of the newest accepted point-cloud observation. Used by the
    // mapless FSM to avoid solving repeatedly against an unchanged scan.
    double latestMaplessCloudStamp() const;
    bool beginFiveFrameStartupReview(int trajectory_id, double now);
    void finishFiveFrameStartupReview() { five_frame_review_active_ = false; }
    bool maplessTurnClearOfObservedReturns(const Eigen::Vector3d &center) const;
    bool verifyMaplessTrajectory(const poly_traj::Trajectory &trajectory,
                                 double start_time, double from_t = 0.0,
                                 double prefix_horizon = -1.0,
                                 bool check_initial_state = true,
                                 bool *observed_obstacle = nullptr,
                                 MaplessCollisionWitness *collision_witness = nullptr,
                                 bool require_full_observation = false,
                                 MaplessVerificationFailure *failure = nullptr,
                                 MaplessVerificationTrace *trace = nullptr,
                                 bool check_braking_through_prefix = false,
                                 bool check_known_hits_to_end = false,
                                 double braking_preview_s = 0.0,
                                 double look_yaw = std::numeric_limits<double>::quiet_NaN(),
                                 MaplessBrakingPreview *braking_preview = nullptr,
                                 bool preparing_candidate = false,
                                 double shared_observation_time = -1.0) const;
    inline double getSwarmClearance(void) { return ploy_traj_opt_->get_swarm_clearance_(); }
    inline int getCpsNumPrePiece(void) { return ploy_traj_opt_->get_cps_num_prePiece_(); }
    // inline PtsChk_t getPtsCheck(void) { return ploy_traj_opt_->get_pts_check_(); }

    PlanParameters pp_;
    GridMap::Ptr grid_map_;
    TrajContainer traj_;

  private:
    friend struct MaplessReplanReplay;
    friend struct FieldReplay;
    struct OfflineAudit {
      bool guided = false, solved = false;
      poly_traj::Trajectory candidate;
      std::function<bool(const Eigen::Vector3d&)> field_support;
      std::vector<Eigen::Vector3d> dense, guides, sampled;
      double inference_ms=0, geometry_ms=0, solve_ms=0;
      int probes = 0;
      double max_reach = 0;
    };
    OfflineAudit *offline_ = nullptr;
    PlanningVisualization::Ptr visualization_;

    enum class NeuralConstraintStatus { INFERENCE_ERROR, NO_PROPOSAL, CLEAR, CONSTRAINTS, GUIDE_ONLY };
    struct ObservedCloudFrame
    {
      double stamp{0.0};
      std::string frame_id;
      std::vector<std::array<float, 3>> points;
    };
    struct ObservedRay
    {
      std::array<float, 3> endpoint{};
      std::uint8_t state{2}; // 0: explicit no-return, 1: first hit, 2: unknown/invalid
    };
    struct ObservedRayFrame
    {
      struct Hit
      {
        Eigen::Vector3d position;
        std::size_t ray_order;
      };
      double stamp{0.0};
      std::string frame_id;
      std::uint32_t width{0}, height{0};
      std::vector<ObservedRay> rays;
      std::vector<Hit> hits_by_x;
      bool has_no_return{false};
    };
    struct ObservedPoseFrame
    {
      double stamp{0.0};
      std::string frame_id;
      std::array<double, 7> pose{}; // xyz, qx, qy, qz, qw
      std::array<double, 3> linear_velocity_world{};
      bool has_linear_velocity{false};
    };
    struct OpeningVerificationSnapshot
    {
      double now;
      std::deque<std::shared_ptr<const ObservedRayFrame>> rays;
      std::deque<ObservedPoseFrame> odometry;
      double command_stamp, command_yaw, command_rate;
      bool have_odometry;
    };
    static thread_local const OpeningVerificationSnapshot *opening_verification_snapshot_;
    std::deque<ObservedCloudFrame> neural_cloud_history_;
    std::deque<std::shared_ptr<const ObservedRayFrame>> mapless_ray_history_;
    std::deque<ObservedPoseFrame> mapless_odom_history_;
    mutable std::mutex neural_cloud_mutex_;
    // Sensor snapshots keep updating while the original single-threaded FSM
    // callback performs MINCO optimization and the activation-time safety gate.
    ros::CallbackQueue mapless_sensor_queue_;
    std::unique_ptr<ros::AsyncSpinner> mapless_sensor_spinner_;
    ros::Subscriber neural_cloud_sub_, neural_odom_sub_, mapless_ray_sub_;
    ros::Subscriber mapless_command_sub_;
    double mapless_command_stamp_{0.0}, mapless_command_yaw_{0.0}, mapless_command_yaw_rate_{0.0};
    double mapless_yaw_lookahead_s_{1.0};
    double neural_odom_yaw_{0.0}, neural_odom_stamp_{0.0};
    std::string neural_odom_frame_;
    bool neural_have_odom_{false};
    bool mapless_mode_{false}, mapless_no_return_is_free_{false};
    bool mapless_emergency_hold_latched_{false};
    bool mapless_braking_active_{false};
    bool mapless_ring_approach_active_{false};
    bool mapless_viewpoint_active_{false};
    bool mapless_ring_approach_attempted_{false};
    Eigen::Vector3d mapless_ring_approach_center_{Eigen::Vector3d::Zero()};
    double mapless_ring_approach_attempt_stamp_{0.0};
    // Hysteresis for a verified side choice around the currently obstructing
    // surface. It is committed only after the trajectory manager accepts the
    // candidate, and is cleared after passing the obstacle or aging out.
    int mapless_verified_bypass_id_{-1};
    std::vector<Eigen::Vector3d> cached_world_guide_;
    Eigen::Vector3d cached_guide_origin_;
    Eigen::Vector3d cached_guide_target_;
    double cached_guide_stamp_{0.0};
    bool cached_guide_touch_goal_{false};
    bool mapless_route_intent_active_{false};
    bool mapless_route_intent_has_exit_{false};
    bool mapless_cleared_corridor_{false};
    Eigen::Vector3d mapless_route_intent_obstacle_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d mapless_route_intent_tangent_{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d mapless_route_intent_side_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d mapless_route_intent_exit_{Eigen::Vector3d::Zero()};
    double mapless_route_intent_stamp_{0.0};
    double mapless_sensor_max_range_{5.0}, mapless_observation_max_age_{0.2};
    double mapless_ray_history_max_age_{0.65};
    int mapless_ray_pixel_stride_{4};
    double mapless_panoramic_fov_deg_{0.0};
    int mapless_panoramic_narrow_width_{160}, mapless_panoramic_height_{120};
    double mapless_sample_step_{0.05}, mapless_verification_horizon_{2.0};
    double mapless_replan_period_s_{0.0};
    bool mapless_rolling_entry_trial_{false};
    bool mapless_adaptive_braking_{false};
    bool mapless_curve_braking_{false};
    bool mapless_pipelined_replan_{false};
    bool mapless_observed_side_retry_{false};
    bool mapless_route_prefix_active_{false};
    bool mapless_benchmark_timing_{false};
    double mapless_adaptive_speed_limit_{std::numeric_limits<double>::infinity()};
    double mapless_adaptive_scan_stamp_{0.0};
    unsigned mapless_adaptive_clear_scans_{0};
    void updateMaplessSpeedLimit(const MaplessBrakingPreview &preview, bool verified);
    bool mapless_moving_look_trial_{false};
    double mapless_lateral_recovery_max_m_{0.0};
    double mapless_terminal_recovery_max_m_{0.0};
    bool mapless_have_lateral_origin_{false};
    bool mapless_forward_viewpoint_{false};
    double mapless_vertical_fov_deg_{63.58};
    Eigen::Vector3d mapless_lateral_origin_{Eigen::Vector3d::Zero()};
    bool mapless_motion_aligned_yaw_{false};
    bool mapless_route_reuse_trial_{false};
    poly_traj::Trajectory mapless_deferred_route_;
    double mapless_deferred_route_stamp_{0.0};
    bool mapless_deferred_route_touch_goal_{false};
    void deferMaplessRoute(const poly_traj::Trajectory &route, bool touch_goal);
    bool rebuildDeferredMaplessRoute(const Eigen::Matrix3d &head, const Eigen::Vector3d &target,
                                    bool touch_goal, poly_traj::MinJerkOpt &result);
    double mapless_active_look_yaw_{std::numeric_limits<double>::quiet_NaN()};
    Eigen::Vector3d mapless_pending_look_probe_{Eigen::Vector3d::Zero()};
    double mapless_pending_look_stamp_{0.0};
    const Eigen::Vector3d *recentMaplessBrakingProbe(bool observation_look_supported) const;
    // Current rays must cover the next sensing interval. Farther UNKNOWN
    // samples are revisited as new scans arrive; hit points stay hard checked.
    double mapless_rolling_observation_horizon_{0.10};
    double mapless_max_plan_distance_{0.0}, mapless_clearance_{0.1};
    // Target body-surface margin for MOCHA planes derived from a failed
    // point-cloud witness. The independent gate separately enforces mapless_clearance_.
    // Search target sits slightly beyond the independent 0.10 m hard gate so
    // MOCHA's sampled plane solve does not repeatedly return 0.098-0.099 m.
    double mapless_collision_repair_buffer_{0.12};
    double mapless_ceiling_m_{-1.0};
    double mapless_ground_z_{-std::numeric_limits<double>::infinity()};
    double mapless_route_ceiling_m_{std::numeric_limits<double>::infinity()};
    bool mapless_filter_distant_planes_{false};
    bool mapless_prefer_learned_guidance_{true};
    bool mapless_geometry_detours_{false};
    double mapless_position_mismatch_tolerance_{0.25};
    double mapless_velocity_mismatch_tolerance_{0.75};
    double mapless_switch_position_tolerance_{0.15};
    double mapless_switch_velocity_tolerance_{0.35};
    double mapless_switch_acceleration_tolerance_{1.5};
    double mapless_switch_wait_s_{0.0};
    double mapless_body_x_{guide8_body::x}, mapless_body_y_{guide8_body::y}, mapless_body_z_{guide8_body::z};
    double mapless_body_probe_ahead_{0.50};
    double camera_cx_{321.04638671875}, camera_cy_{243.44969177246094};
    double camera_fx_{387.229248046875}, camera_fy_{387.229248046875};
    std::string neural_inference_host_{"172.17.0.1"};
    int neural_inference_port_{18377};
    double neural_state_threshold_{0.5}, neural_slot_threshold_{0.5};
    std::uint64_t neural_inference_calls_{0};

    void neuralCloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg);
    void neuralOdomCallback(const nav_msgs::OdometryConstPtr &msg);
    void maplessRayCallback(const sensor_msgs::PointCloud2ConstPtr &msg);
    void maplessCommandCallback(const quadrotor_msgs::PositionCommandConstPtr &msg);
    bool solveMaplessBraking(double planned_switch_time, poly_traj::MinJerkOpt &solution,
                             double &cost);
    struct ShortRecovery
    {
      poly_traj::MinJerkOpt trajectory;
      ConstraintPoints planes;
      double cost{0.0}, yaw{0.0}, progress{0.0}, obstacle_approach{0.0};
      double look_yaw{std::numeric_limits<double>::quiet_NaN()};
      bool lateral{false};
      bool terminal{false};
    };
    void rememberMaplessLateralRecovery(const ShortRecovery &recovery);
    bool solveMaplessShortRecovery(const Eigen::Matrix3d &start, const Eigen::Vector3d &goal,
                                   const Eigen::Vector3d &view_target, bool touch_goal,
                                   double deadline, ShortRecovery &result, bool allow_final_goal = false,
                                   const MaplessCollisionWitness *blocking_witness = nullptr,
                                   const Eigen::Vector3d *look_probe = nullptr);
    bool planObservedRing(const poly_traj::Trajectory &reference, const MaplessCollisionWitness &witness,
                          double latest_finish, bool allow_approach, poly_traj::MinJerkOpt &result,
                          double &cost, bool &is_approach, ObservedRing &fitted_ring);
    NeuralConstraintStatus buildNeuralConstraints(const poly_traj::Trajectory &initial,
                                                  const Eigen::MatrixXd &constraint_points,
                                                  const Eigen::Vector3d &origin,
                                                  ConstraintPoints &constraints,
                                                  std::vector<ConstraintPoints> &alternate_constraints,
                                                  std::vector<Eigen::Vector3d> &world_guide,
                                                  double plan_stamp_sec, bool touch_goal,
                                                  double inference_deadline_sec, bool cache_enabled,
                                                  bool &guide_reused);

    TrajectoryOptimizer::Ptr ploy_traj_opt_;

    // Optional, read-only records for pairing MINCO initial curves with the
    // original map-based optimizer's result during offline teacher collection.
    ros::Publisher teacher_record_pub_;
    bool teacher_record_enabled_{false};
    bool teacher_stage_record_enabled_{false};
    std::string teacher_scene_id_;
    std::uint64_t teacher_replan_id_{0};
    double teacher_map_inflation_{-1.0};
    double teacher_obstacle_clearance_{-1.0};
    double teacher_obstacle_clearance_soft_{-1.0};

    int continous_failures_count_{0};
    bool startup_trajectory_published_{false};
    double five_frame_review_deadline_{0.0};
    int five_frame_review_id_{-1};
    bool five_frame_review_active_{false};
    std::size_t last_successful_cloud_frames_{0};

  public:
    typedef unique_ptr<DiffPlannerManager> Ptr;

    // !SECTION
  };
} // namespace diff_planner

#endif
