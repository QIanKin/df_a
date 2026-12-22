#include <optimizer/guide8_trace.hpp>
// dc8566bb0aaefd7550b4b5342ac2fb99d416fca04c62339b7dae8858dfa05469
#include <cstring>
#include <cstdlib>

#include <plan_manage/diff_replan_fsm.h>
#include <plan_manage/mapless_activation_contract.hpp>
#include <traj_utils/ObservationTraj.h>
#include <cmath>

namespace diff_planner
{

  static bool rolling131(){
    static const bool on=std::getenv("DF_P131_ROLL") && !std::strcmp(std::getenv("DF_P131_ROLL"),"1");
    return on;
  }
  void DiffReplanFSM::init(ros::NodeHandle &nh)
  {
    node_ = nh;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;
    flag_escape_emergency_ = true;
    mandatory_stop_ = false;

    /*  fsm param  */
    nh.param("fsm/flight_type", target_type_, -1);
    ROS_INFO("P131_FSM rolling=%d",int(rolling131()));
    nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizen_, -1.0);
    nh.param("fsm/emergency_time", emergency_time_, 1.0);
    nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    nh.param("fsm/ground_height_measurement", enable_ground_height_measurement_, false);
    nh.param("fsm/mondify_final_goal", mondify_final_goal_, true);
    nh.param("fsm/enable_stuck_detect", enable_stuck_detect_, true);
    nh.param("mapless/initial_planning_latency_s", mapless_plan_latency_estimate_s_, 0.25);
    nh.param("mapless/early_handoff", mapless_early_handoff_, false);
    nh.param("mapless/handoff_observation_lead_s", mapless_handoff_observation_lead_s_, 0.15);
    if (!std::isfinite(mapless_handoff_observation_lead_s_) ||
        mapless_handoff_observation_lead_s_ < 0.0 || mapless_handoff_observation_lead_s_ > 0.60)
      throw std::invalid_argument("mapless/handoff_observation_lead_s must be between 0 and 0.60");
    nh.param("mapless/observation_retry_s", mapless_observation_retry_s_, 0.0);
    if (!std::isfinite(mapless_observation_retry_s_) || mapless_observation_retry_s_ < 0.0)
      throw std::invalid_argument("mapless/observation_retry_s must be finite and nonnegative");

    nh.param("fsm/waypoint_num", waypoint_num_, -1);
    for (int i = 0; i < waypoint_num_; i++)
    {
      nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
    }


    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new DiffPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);
    if (planner_manager_->isMaplessMode() &&
        (!std::isfinite(mapless_plan_latency_estimate_s_) || mapless_plan_latency_estimate_s_ <= 0.0))
      throw std::invalid_argument("mapless/initial_planning_latency_s must be finite and positive");

    have_trigger_ = !flag_realworld_experiment_;
    no_replan_thresh_ = 0.5 * emergency_time_ * planner_manager_->pp_.max_vel_;

    /* initialize  Anomaly Detection Parameters */
    last_local_target_pos_.setZero();
    last_target_change_time_ = ros::Time::now().toSec();
    replan_fail_count_ = 0;
    last_mapless_plan_cloud_stamp_ = 0.0;
    mapless_plan_attempted_ = false;
    TARGET_STUCK_TIME = 1.5 * planning_horizen_ / planner_manager_->pp_.max_vel_;
    need_hover_stop_ = false;

    /* callback */
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &DiffReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &DiffReplanFSM::checkCollisionCallback, this);

    odom_sub_ = nh.subscribe("odom_world", 1, &DiffReplanFSM::odometryCallback, this);
    mandatory_stop_sub_ = nh.subscribe("mandatory_stop", 1, &DiffReplanFSM::mandatoryStopCallback, this);

    /* Use MINCO trajectory to minimize the message size in wireless communication */
    broadcast_ploytraj_pub_ = nh.advertise<traj_utils::MINCOTraj>("planning/broadcast_traj_send", 10);
    broadcast_ploytraj_sub_ = nh.subscribe<traj_utils::MINCOTraj>("planning/broadcast_traj_recv", 100,
                                                                  &DiffReplanFSM::RecvBroadcastMINCOTrajCallback,
                                                                  this,
                                                                  ros::TransportHints().tcpNoDelay());

    poly_traj_pub_ = nh.advertise<traj_utils::PolyTraj>("planning/trajectory", 10);
    data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("planning/data_display", 100);
    heartbeat_pub_ = nh.advertise<std_msgs::Empty>("planning/heartbeat", 10);
    ground_height_pub_ = nh.advertise<std_msgs::Float64>("/ground_height_measurement", 10);
    if (planner_manager_->isMaplessMode())
    {
      const std::string server = "/drone_" + std::to_string(planner_manager_->pp_.drone_id) + "_traj_server";
      mapless_emergency_hold_pub_ = nh.advertise<geometry_msgs::PointStamped>(server + "/emergency_hold", 1, true);
      mapless_hold_yaw_pub_ = nh.advertise<quadrotor_msgs::PositionCommand>(server + "/hold_yaw", 1);
      mapless_yaw_observation_pub_ = nh.advertise<geometry_msgs::PointStamped>("yaw_observation", 1);
      if (planner_manager_->maplessMovingLookEnabled())
        mapless_observation_traj_pub_ = nh.advertise<traj_utils::ObservationTraj>(server + "/observation_trajectory", 1);
    }

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      waypoint_sub_ = nh.subscribe("/goal", 1, &DiffReplanFSM::waypointCallback, this);
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &DiffReplanFSM::triggerCallback, this);

      ROS_INFO("Wait for 2 second.");
      int count = 0;
      while (ros::ok() && count++ < 2000)
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      readGivenWpsAndPlan();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void DiffReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    exec_timer_.stop(); // To avoid blockage
    std_msgs::Empty heartbeat_msg;
    heartbeat_pub_.publish(heartbeat_msg);

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 500)
    {
      fsm_num = 0;
      printFSMExecState();
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return; // return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return; // return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm or single drone with drone_id = 0
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (!planner_manager_->isMaplessMode() && !mondify_final_goal_ &&
            planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
        {
          ROS_WARN("Final goal in obstacle, unsafe. Emergency stop.");
          need_hover_stop_ = true;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
        }
        else
        {
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            replan_fail_count_ = 0;
            changeFSMExecState(EXEC_TRAJ, "FSM");
          }
          else
          {
            if (planner_manager_->isMaplessMode() && !mapless_plan_attempted_)
              break; // No fresh scan: retain the target and do not count a solver failure.
            if (!planner_manager_->isMaplessMode())
            {
              replan_fail_count_++;
            }
            else
              ROS_WARN_THROTTLE(1.0, "Mapless initial plan rejected; holding at the start and retaining the goal for the next scan");
            if (!planner_manager_->isMaplessMode())
              changeFSMExecState(SEQUENTIAL_START, "FSM"); // Upstream state refresh remains unchanged.
          }
        }
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      if (!planner_manager_->isMaplessMode() && !mondify_final_goal_ &&
          planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
      {
        ROS_WARN("Final goal in obstacle, unsafe. Emergency stop.");
        need_hover_stop_ = true;
        flag_escape_emergency_ = true;
        changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
      }
      else
      {
        bool success = planFromGlobalTraj(10); // zx-todo
        if (success)
        {
          replan_fail_count_ = 0;
          changeFSMExecState(EXEC_TRAJ, "FSM");
          flag_escape_emergency_ = true;
        }
        else
        {
          if (planner_manager_->isMaplessMode() && !mapless_plan_attempted_)
            break;
          if (!planner_manager_->isMaplessMode())
            replan_fail_count_++;
          else
            ROS_WARN_THROTTLE(1.0, "Mapless global replan rejected; retaining the goal and waiting for a new scan");
          if (!planner_manager_->isMaplessMode())
            changeFSMExecState(GEN_NEW_TRAJ, "FSM"); // Upstream state refresh remains unchanged.
        }
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromLocalTraj(1))
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        if (planner_manager_->isMaplessMode() && !mapless_plan_attempted_)
          break;
        if (planner_manager_->maplessBrakingActive())
        {
          changeFSMExecState(EXEC_TRAJ, "MAPLESS_BRAKING");
          break;
        }
        if (!planner_manager_->isMaplessMode())
          replan_fail_count_++;
        else
          ROS_WARN_THROTTLE(1.0, "Mapless local replan failed; preserving the active trajectory only while its independent safety check passes");
        if (!planner_manager_->isMaplessMode())
          changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->traj_.local_traj;
      double t_cur = ros::Time::now().toSec() - info->start_time;
      t_cur = min(info->duration, t_cur);
      Eigen::Vector3d pos = info->traj.getPos(t_cur);
      bool touch_the_goal = ((local_target_pt_ - final_goal_).norm() < 1e-2);

      const PtsChk_t *chk_ptr = &planner_manager_->traj_.local_traj.pts_chk;
      const bool mapless = planner_manager_->isMaplessMode();
      const bool close_to_current_traj_end = mapless
          ? info->duration - t_cur < std::max(0.20, mapless_plan_latency_estimate_s_ + 0.11)
          : (!chk_ptr->empty() && !chk_ptr->back().empty() && chk_ptr->back().back().first - t_cur < emergency_time_);
      // Begin computing before the usual replanning time so the expected
      // handoff, rather than the start of inference, lands near that time.
      double replan_start_time = mapless
          ? std::max(0.05, replan_thresh_ - mapless_plan_latency_estimate_s_)
          : replan_thresh_;
      if (planner_manager_->maplessCorridorActive())
        replan_start_time = std::min(replan_start_time, 0.30);
      const bool observation_approach = planner_manager_->maplessObservationApproachActive();
      const bool braking = planner_manager_->maplessBrakingActive();

      if (!planner_manager_->isMaplessMode() && planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
      {
        if (!mondify_final_goal_)
        {
          ROS_WARN("Final goal in obstacle, unsafe. Emergency stop.");
          need_hover_stop_ = true;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
        }
        else if (mondifyInCollisionFinalGoal())
        {
          ROS_WARN("Successfully modified final_goal in EXEC_TRAJ !!!");
          changeFSMExecState(REPLAN_TRAJ, "mondify_FSM");
        }
      }
      else if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
               (wpt_id_ < waypoint_num_ - 1) &&
               (final_goal_ - pos).norm() < no_replan_thresh_) // case 2: assign the next waypoint
      {
        wpt_id_++;
        planNextWaypoint(wps_[wpt_id_], true);
      }
      else if ((t_cur > info->duration - 1e-2) && touch_the_goal) // case 3: the final waypoint reached
      {
        have_target_ = false;
        have_trigger_ = false;
        if (target_type_ == TARGET_TYPE::PRESET_TARGET)
        {
          // prepare for next round
          wpt_id_ = 0;
          planNextWaypoint(wps_[wpt_id_], true);
        }

        /* The navigation task completed */
        changeFSMExecState(WAIT_TARGET, "FSM");
      }
      else if (observation_approach || braking)
      {
        // The goal is still active when an observation or braking segment
        // ends. Replan from odometry once its actual endpoint is reached.
        const Eigen::Vector3d approach_endpoint = info->traj.getPos(info->duration);
        if (t_cur >= info->duration - 0.01 && odom_vel_.norm() < 0.12 &&
            (odom_pos_ - approach_endpoint).norm() < 0.12)
        {
          if (observation_approach)
          {
            const Eigen::Vector3d approach_start = info->traj.getPos(0.0);
            const double executed_distance = (odom_pos_ - approach_start).norm();
            if (executed_distance >= 0.5 * (approach_endpoint - approach_start).norm())
              last_target_change_time_ = ros::Time::now().toSec();
          }
          ROS_INFO("Mapless %s reached its endpoint; replanning from odometry",
                   braking ? "braking segment" : "observation approach");
          changeFSMExecState(GEN_NEW_TRAJ, braking ? "MAPLESS_BRAKING" : "MAPLESS_OBSERVATION");
        }
        else if (rolling131() && braking && t_cur>=0.05 && t_cur<=0.12 &&
                 info->duration-t_cur>mapless_plan_latency_estimate_s_+0.08 &&
                 !planner_manager_->maplessEmergencyHoldActive() &&
                 planner_manager_->latestMaplessCloudStamp()>std::max(info->start_time,last_mapless_plan_cloud_stamp_)){
          static thread_local int brake131=-1;
          if(brake131!=info->traj_id){
            brake131=info->traj_id;
            ROS_INFO("P131_BRAKE_RETRY id=%d",brake131);
            if(planFromLocalTraj(1)){
              replan_fail_count_=0;
              ROS_INFO("P131_BRAKE_ACCEPT old=%d",brake131);
              break;
            }
          }
        }
        else if (braking && t_cur > 0.12 && info->duration - t_cur > mapless_plan_latency_estimate_s_ + 0.08)
          changeFSMExecState(REPLAN_TRAJ, "MAPLESS_BRAKING");
        else if (observation_approach && !braking && !close_to_current_traj_end)
        {
          const bool aligned_scan = info->traj_id != mapless_look_retried_traj_id_ &&
              planner_manager_->maplessHasAlignedLookScan(
                  std::max(info->start_time + 0.12, last_mapless_plan_cloud_stamp_ + 0.05));
          const double latest_scan = planner_manager_->latestMaplessCloudStamp();
          const bool learned_prefix = planner_manager_->maplessLearnedPrefixActive();
          const double observation_interval = mapless_observation_retry_s_ > 0.0
              ? std::max(0.05, mapless_observation_retry_s_) : std::max(0.05, replan_thresh_);
          const double scan_interval_s = learned_prefix ? 0.15 : observation_interval;
          const double retry_after_s = learned_prefix ? std::min(0.20, replan_start_time)
              : std::min(observation_interval, replan_start_time);
          const bool scheduled_retry = t_cur > retry_after_s &&
              latest_scan >= last_mapless_plan_cloud_stamp_ + scan_interval_s;
          // Fresh scans may support a normal route before this verified stop
          // ends. If the handoff fails, keep following the observation move.
          // One extra opportunity per observation segment. Never plan on the same
          // scan, during emergency hold, or past the existing close-to-end guard.
          static thread_local int tried131=-1;
          const double remaining131=info->duration-t_cur;
          const bool extra131=rolling131() && !aligned_scan && !scheduled_retry &&
              tried131!=info->traj_id && !planner_manager_->maplessEmergencyHoldActive() &&
              t_cur>=0.12 && remaining131<=mapless_plan_latency_estimate_s_+0.55 &&
              latest_scan>=last_mapless_plan_cloud_stamp_+0.05 && latest_scan>=info->start_time+0.10;
          if (latest_scan > last_mapless_plan_cloud_stamp_ && (aligned_scan || scheduled_retry || extra131))
          {
            if(extra131){
              tried131=info->traj_id;
              ROS_INFO("P131_RETRY id=%d remaining=%.4f",tried131,remaining131);
            }
            if (aligned_scan)
            {
              mapless_look_retried_traj_id_ = info->traj_id;
              ROS_INFO("Mapless moving observation acquired an aligned scan: trajectory_id=%d", info->traj_id);
            }
            ROS_INFO("Mapless trying a rolling handoff during an observation move");
            if (planFromLocalTraj(1, true))
            {
              if(extra131) ROS_INFO("P131_ACCEPT old=%d",tried131);
              if (planner_manager_->maplessLearnedPrefixActive())
                ROS_INFO("Mapless switched to a learned prefix before the observation stop");
              else
                ROS_INFO("Mapless resumed normal planning before the observation stop");
              break;
            }
          }
        }
      }
      else if (mapless && std::getenv("DF_EARLY_BYPASS_PLAN") &&
               std::strcmp(std::getenv("DF_EARLY_BYPASS_PLAN"), "1") == 0 &&
               have_target_ && !have_new_target_ && !touch_the_goal &&
               !close_to_current_traj_end && !planner_manager_->maplessEmergencyHoldActive() &&
               info->traj_id != mapless_prefix_checked_id_ &&
               t_cur >= std::max(0.10, replan_start_time - 0.12) && t_cur < replan_start_time &&
               planner_manager_->maplessUnfinishedBypass(pos, ros::Time::now().toSec(), info->traj_id))
      {
        const double extra = std::min(0.12, replan_start_time - t_cur);
        const double horizon = extra + std::max(0.12, mapless_plan_latency_estimate_s_) + 0.12;
        if (extra >= 0.04 && info->duration - t_cur >= horizon + 0.08)
        {
          const int old_id = info->traj_id;
          mapless_prefix_checked_id_ = old_id;
          MaplessVerificationFailure failure;
          const bool old_clear = planner_manager_->verifyMaplessTrajectory(info->traj, info->start_time,
              t_cur, horizon, true, nullptr, nullptr, true, &failure, nullptr, true);
          ROS_INFO("DF_EARLY_BYPASS trigger id=%d old_clear=%d lead_s=%.3f reason=%s",
                   old_id, old_clear, extra, failure.reason ? failure.reason : "none");
          if (old_clear)
          {
            const bool result = planFromLocalTraj(1, false, extra);
            const int new_id = planner_manager_->traj_.local_traj.traj_id;
            ROS_INFO("DF_EARLY_BYPASS outcome old_id=%d new_id=%d accepted=%d braking=%d",
                     old_id, new_id, result, planner_manager_->maplessBrakingActive());
            if (result)
              break;
          }
        }
      }
      else if (t_cur > replan_start_time || (!touch_the_goal && close_to_current_traj_end)) // case 3: time to perform next replan
      {
        // Simulation experiment: defer one periodic replan if the actual active
        // polynomial was rechecked through the new planning/braking window.
        // The independent collision timer still runs and can replan immediately.
        const char *keep_trial = std::getenv("DF_KEEP_VERIFIED_BYPASS");
        const double now = ros::Time::now().toSec();
        bool keep = false;
        if (mapless && keep_trial && std::strcmp(keep_trial, "1") == 0 &&
            have_target_ && !have_new_target_ && !close_to_current_traj_end &&
            !planner_manager_->maplessEmergencyHoldActive() &&
            planner_manager_->maplessUnfinishedBypass(pos, now, info->traj_id))
        {
          if (mapless_prefix_checked_id_ == info->traj_id)
            keep = now < mapless_prefix_keep_until_;
          else
          {
            mapless_prefix_checked_id_ = info->traj_id;
            mapless_prefix_keep_until_ = 0.0;
            constexpr double additional_exec_sec = 0.30;
            const double horizon = additional_exec_sec +
                std::max(0.12, mapless_plan_latency_estimate_s_) + 0.12;
            if (t_cur >= 0.0 && info->duration - t_cur >= horizon + 0.08)
            {
              MaplessVerificationFailure failure;
              keep = planner_manager_->verifyMaplessTrajectory(info->traj, info->start_time,
                  t_cur, horizon, true, nullptr, nullptr, true, &failure,
                  nullptr, true);
              if (keep)
                mapless_prefix_keep_until_ = now + additional_exec_sec;
              ROS_INFO("DF_KEEP_ACTIVE_PREFIX id=%d kept=%d hold_s=%.2f horizon_s=%.3f reason=%s",
                       info->traj_id, keep, additional_exec_sec, horizon,
                       failure.reason ? failure.reason : "none");
            }
          }
        }
        if (!keep)
          changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      // An accepted observation move deliberately keeps the same local goal.
      // Let it finish while odometry follows the bounded, verified segment.
      // The independent safety timer continues to check it while it runs.
      const bool following_observation = observation_approach &&
          t_cur < info->duration - 0.01 && (odom_pos_ - pos).norm() < 0.12;
      if (enable_stuck_detect_ && !following_observation)
      {
        /* Avoid getting stuck wandering around large obstacles */
        static bool baseline_initialized = false;
        if (touch_the_goal)
        {
          static double last_proj_len = 0.0;
          static Eigen::Vector3d baseline_origin = odom_pos_;
          static Eigen::Vector3d last_goal_when_baseline = final_goal_;
          if (!baseline_initialized || (last_goal_when_baseline - final_goal_).norm() > 0.1)
          {
            baseline_origin = odom_pos_;
            last_goal_when_baseline = final_goal_;
            last_proj_len = 0.0;
            baseline_initialized = true;
          }
          Eigen::Vector3d cur_pos = odom_pos_;
          Eigen::Vector3d global2cur = cur_pos - baseline_origin;
          Eigen::Vector3d proj_pos = projectPointToLineSegment(baseline_origin, final_goal_, cur_pos);
          double proj_len = (proj_pos - baseline_origin).norm();
          if (proj_len - last_proj_len < TARGET_STUCK_THRESH)
          {
            if (ros::Time::now().toSec() - last_target_change_time_ > TARGET_STUCK_TIME)
            {
              ROS_WARN("Drone stuck! Obstacle too large and near final goal. Emergency stop.");
              need_hover_stop_ = true;
              flag_escape_emergency_ = true;
              changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
            }
          }
          else
          {
            last_proj_len = proj_len;
            last_target_change_time_ = ros::Time::now().toSec();
          }

          if (global2cur.norm() > planning_horizen_ * M_SQRT2)
          {
            ROS_WARN("Drone stuck! The drone flew too far out of its way . Emergency stop.");
            need_hover_stop_ = true;
            flag_escape_emergency_ = true;
            changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
          }
        }
        else
        {
          baseline_initialized = false;
          if ((local_target_pt_ - last_local_target_pos_).norm() < TARGET_STUCK_THRESH)
          {
            if (ros::Time::now().toSec() - last_target_change_time_ > TARGET_STUCK_TIME)
            {
              ROS_WARN("Drone stuck! Obstacle too large. Emergency stop.");
              need_hover_stop_ = true;
              flag_escape_emergency_ = true;
              changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
            }
          }
          else
          {
            last_local_target_pos_ = local_target_pt_;
            last_target_change_time_ = ros::Time::now().toSec();
          }
        }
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
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          last_target_change_time_ = ros::Time::now().toSec();
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        }
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          ROS_INFO("Exiting EMERGENCY_STOP. Switching to WAIT_TARGET. Need a new target point !!!");
          need_hover_stop_ = false;
          have_target_ = false;
          have_trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT"); 
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }
    finishProcess();
    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);

  force_return:;
    exec_timer_.start();
  }
  void DiffReplanFSM::finishProcess()
  {
    if (replan_fail_count_ > MAX_REPLAN_FAIL_COUNT)
    {
      ROS_WARN("replan fail too much. Emergency stop.");
      replan_fail_count_ = 0; 
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }
  }

  void DiffReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]"
         << "Drone:" << planner_manager_->pp_.drone_id << ", from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  void DiffReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "\r[FSM]: state: " + state_str[int(exec_state_)] << ", Drone:" << planner_manager_->pp_.drone_id;

    // some warnings
    if (!have_odom_ || !have_target_ || !have_trigger_ || (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_))
    {
      cout << ". Waiting for ";
    }
    if (!have_odom_)
    {
      cout << "odom,";
    }
    if (!have_target_)
    {
      cout << "target,";
    }
    if (!have_trigger_)
    {
      cout << "trigger,";
    }
    if (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_)
    {
      cout << "prev traj,";
    }

    cout << endl;
  }

  std::pair<int, DiffReplanFSM::FSM_EXEC_STATE> DiffReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void DiffReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {
    // check ground height by the way
    if (enable_ground_height_measurement_)
    {
      double height;
      measureGroundHeight(height);
    }

    /* --------- collision check data ---------- */
    LocalTrajData *info = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    const double t_cur = ros::Time::now().toSec() - info->start_time;
    PtsChk_t pts_chk = info->pts_chk;

    if (exec_state_ == WAIT_TARGET || exec_state_ ==  EMERGENCY_STOP || info->traj_id <= 0)
      return;

    if (planner_manager_->isMaplessMode())
    {
      // The server was asked to cancel this polynomial. Keep the previous
      // trajectory ID for publication ordering, but never recheck the old
      // path as active while waiting for a certified recovery trajectory.
      if (planner_manager_->maplessEmergencyHoldActive())
        return;
      const double checked_t = std::max(0.0, std::min(info->duration, t_cur));
      // Reserve time for another observation and the next safety callback in
      // addition to the measured planning and handoff time.
      const char *margin_trial = std::getenv("DF_HANDOFF_MARGIN_TRIAL");
      const bool earlier_margin_preview = margin_trial && std::strcmp(margin_trial, "1") == 0 &&
          !planner_manager_->maplessObservationApproachActive() && info->traj.getVel(checked_t).norm() >= 0.45;
      // Budget another scan at cruising speed so the advisory replan can
      // begin while the currently executing bend still has room to react.
      const double handoff_lead = mapless_plan_latency_estimate_s_ +
          mapless_handoff_observation_lead_s_ + (earlier_margin_preview ? 0.10 : 0.0);
      constexpr double fresh_scan_interval = 0.10;
      const bool preview_handoff = mapless_early_handoff_ && have_target_ &&
          exec_state_ == EXEC_TRAJ && !planner_manager_->maplessBrakingActive() &&
          t_cur >= 0.05 && info->duration - checked_t > mapless_plan_latency_estimate_s_ + 0.15 &&
          planner_manager_->latestMaplessCloudStamp() >= last_mapless_plan_cloud_stamp_ + fresh_scan_interval;
      MaplessVerificationFailure failure;
      MaplessBrakingPreview preview;
      if (!planner_manager_->verifyMaplessTrajectory(info->traj, info->start_time, checked_t,
              -1.0, true, nullptr, nullptr, false, &failure, nullptr, false, false, 0.0,
              std::numeric_limits<double>::quiet_NaN(), preview_handoff ? &preview : nullptr))
      {
        ROS_WARN_THROTTLE(0.5,
            "Mapless active trajectory failed %.3fs ahead: %s (checked prefix %.3fs)",
            failure.time_sec - checked_t, failure.reason ? failure.reason : "unspecified rejection",
            std::max(0.0, failure.checked_through_sec - checked_t));
        if (planFromLocalTraj())
        {
          changeFSMExecState(EXEC_TRAJ, "MAPLESS_SAFETY");
        }
        else
        {
          // No new route or fully checked braking trajectory was committed.
          ROS_ERROR("No certified mapless continuation; stopping and retaining the active goal for recovery");
          planner_manager_->rememberMaplessBrakingProbe(failure);
          const double time_since_restart = ros::Time::now().toSec() - mapless_restart_stamp_;
          if (have_target_ && mapless_restart_stamp_ > 0.0 && time_since_restart >= 0.0 &&
              time_since_restart <= 1.0 && (odom_pos_ - mapless_restart_position_).norm() <= 0.35)
          {
            mapless_short_recovery_pending_ = true;
            ROS_INFO("Mapless restart stopped after %.3fs; next fresh scan will try a verified short recovery",
                     time_since_restart);
          }
          mapless_restart_stamp_ = 0.0;
          // A failed sensor check cancels the active polynomial. The ordinary
          // fail-safe transition may replan toward the same goal once stopped.
          // Explicit external stops still retain their existing behavior.
          need_hover_stop_ = !have_target_;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "MAPLESS_SAFETY");
        }
        return;
      }

      // Keep the upstream multi-agent check; mapless mode replaces only static
      // map occupancy, not collision checks against other active vehicles.
      for (size_t i = 0; i < pts_chk.size(); ++i)
      {
        for (const auto &sample : pts_chk[i])
        {
          if (sample.first <= checked_t || sample.first > checked_t + planner_manager_->pp_.planning_horizen_)
            continue;
          for (size_t id = 0; id < planner_manager_->traj_.swarm_traj.size(); ++id)
          {
            const auto &other = planner_manager_->traj_.swarm_traj[id];
            if (other.drone_id != static_cast<int>(id) || other.drone_id == planner_manager_->pp_.drone_id)
              continue;
            const double other_t = sample.first + info->start_time - other.start_time;
            if (other_t <= 0.0 || other_t >= other.duration)
              continue;
            const double allowed = planner_manager_->getSwarmClearance() + other.des_clearance;
            if ((sample.second - other.traj.getPos(other_t)).norm() < allowed)
            {
              ROS_WARN("Mapless prefix conflicts with another drone; requesting a replan");
              if (!planFromLocalTraj())
                changeFSMExecState(REPLAN_TRAJ, "MAPLESS_SWARM_SAFETY");
              else
                changeFSMExecState(EXEC_TRAJ, "MAPLESS_SWARM_SAFETY");
              return;
            }
          }
        }
      }

      if (have_target_ && exec_state_ == EXEC_TRAJ && !have_new_target_ &&
          !planner_manager_->maplessBrakingActive() &&
          planner_manager_->beginFiveFrameStartupReview(info->traj_id, ros::Time::now().toSec()))
      {
        const int old_id = info->traj_id;
        ROS_INFO("DF_FIVE_REVIEW_BEGIN old_id=%d", old_id);
        const bool accepted = planFromLocalTraj(1, true);
        planner_manager_->finishFiveFrameStartupReview();
        ROS_INFO("DF_FIVE_REVIEW_END old_id=%d accepted=%d active_id=%d",
                 old_id, accepted, planner_manager_->traj_.local_traj.traj_id);
        return;
      }

      if (preview_handoff && preview.first_limited_time_sec <= handoff_lead &&
          preview.scan_stamp >= last_mapless_plan_cloud_stamp_ + fresh_scan_interval)
      {
        // Use the rolling continuation path so an unsuccessful advisory
        // attempt leaves the current trajectory and its safety checks active.
        // Both sides of any actual switch are still checked at commit time.
        ROS_INFO("Mapless early handoff: trajectory_id=%d braking margin limited in %.3fs (lead %.3fs)",
                 info->traj_id, preview.first_limited_time_sec, handoff_lead);
        if (earlier_margin_preview &&
            preview.first_limited_time_sec > handoff_lead - 0.10)
          ROS_INFO("DF_HANDOFF_MARGIN_EARLY old_id=%d left_s=%.3f lead_s=%.3f",
                   info->traj_id, preview.first_limited_time_sec, handoff_lead);
        const bool accepted = planFromLocalTraj(1, true);
        ROS_INFO("Mapless early handoff result: accepted=%d trajectory_id=%d",
                 accepted, planner_manager_->traj_.local_traj.traj_id);
      }

      // All static-space checks above are point-cloud/depth based. Do not fall
      // through to the GridMap timeout or occupancy loop below.
      return;
    }

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      ROS_ERROR("Depth Lost! EMERGENCY_STOP");
      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    double t_temp = t_cur; // t_temp will be changed in the next function!
    int i_start = info->traj.locatePieceIdx(t_temp);

    if (i_start >= (int)pts_chk.size())
    {
      return;
    }
    size_t j_start = 0;
    for (; i_start < (int)pts_chk.size(); ++i_start)
    {
      for (j_start = 0; j_start < pts_chk[i_start].size(); ++j_start)
      {
        if (pts_chk[i_start][j_start].first > t_cur)
        {
          goto find_ij_start;
        }
      }
    }
  find_ij_start:;

    const bool touch_the_end = ((local_target_pt_ - final_goal_).norm() < 1e-2);
    size_t i_end = touch_the_end ? pts_chk.size() : pts_chk.size() * 3 / 4;
    for (size_t i = i_start; i < i_end; ++i)
    {
      for (size_t j = j_start; j < pts_chk[i].size(); ++j)
      {

        double t = pts_chk[i][j].first;
        Eigen::Vector3d p = pts_chk[i][j].second;

        bool dangerous = false;
        dangerous |= map->getInflateOccupancy(p);

        for (size_t id = 0; id < planner_manager_->traj_.swarm_traj.size(); id++)
        {
          if ((planner_manager_->traj_.swarm_traj.at(id).drone_id != (int)id) ||
              (planner_manager_->traj_.swarm_traj.at(id).drone_id == planner_manager_->pp_.drone_id))
          {
            continue;
          }

          double t_X = t + (info->start_time - planner_manager_->traj_.swarm_traj.at(id).start_time);
          if (t_X > 0 && t_X < planner_manager_->traj_.swarm_traj.at(id).duration)
          {
            Eigen::Vector3d swarm_pridicted = planner_manager_->traj_.swarm_traj.at(id).traj.getPos(t_X);
            double dist = (p - swarm_pridicted).norm();
            double allowed_dist = planner_manager_->getSwarmClearance() + planner_manager_->traj_.swarm_traj.at(id).des_clearance;
            if (dist < allowed_dist)
            {
              ROS_WARN("swarm distance between drone %d and drone %d is %f, too close!",
                       planner_manager_->pp_.drone_id, (int)id, dist);
              dangerous = true;
              break;
            }
          }
        }

        if (dangerous)
        {
          /* Handle the collided case immediately */
          if (planFromLocalTraj()) // Make a chance
          {
            ROS_INFO("Plan success when detect collision. %f", t / info->duration);
            changeFSMExecState(EXEC_TRAJ, "SAFETY");
            return;
          }
          else
          {
            if (t - t_cur < emergency_time_) // 0.8s of emergency time
            {
              ROS_WARN("Emergency stop! time=%f", t - t_cur);
              changeFSMExecState(EMERGENCY_STOP, "SAFETY");
            }
            else
            {
              ROS_WARN("current traj in collision, replan.");
              changeFSMExecState(REPLAN_TRAJ, "SAFETY");
            }
            return;
          }
          break;
        }
      }
      j_start = 0;
    }
  }

  bool DiffReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {
    if (planner_manager_->isMaplessMode())
    {
      // In mapless operation the independent checker may reject a synthetic
      // zero-PVA trajectory because it cannot certify its full visibility
      // horizon. Do not leave the old polynomial running in that case: latch
      // the trajectory server's immediate position hold. This is an emergency
      // braking request, not a free-space certificate or a real-aircraft
      // braking guarantee.
      geometry_msgs::PointStamped hold_msg;
      const double odom_age = (ros::Time::now() - odom_stamp_).toSec();
      if (have_odom_ && !odom_stamp_.isZero() && std::isfinite(odom_age) &&
          odom_age >= 0.0 && odom_age <= 0.2 && !odom_frame_id_.empty() && stop_pos.allFinite())
      {
        hold_msg.header.stamp = odom_stamp_;
        hold_msg.header.frame_id = odom_frame_id_;
        hold_msg.point.x = stop_pos.x();
        hold_msg.point.y = stop_pos.y();
        hold_msg.point.z = stop_pos.z();
      }
      else
      {
        // A zero stamp tells traj_server to retain its last valid setpoint;
        // never turn a missing odometry sample into an implicit origin target.
        hold_msg.header.stamp = ros::Time(0);
      }
      planner_manager_->markMaplessEmergencyHold();
      mapless_emergency_hold_pub_.publish(hold_msg);
      ROS_ERROR("Mapless emergency: requested cancellation and position hold; controller receipt is not acknowledged");
      return true;
    }

    if (!planner_manager_->EmergencyStop(stop_pos))
    {
      // Do not serialize/publish the previous or uninitialized local
      // trajectory when the independent mapless gate rejected the stop.
      ROS_ERROR("Emergency-stop trajectory was not certified; refusing to publish an invalid trajectory");
      return false;
    }

    traj_utils::PolyTraj poly_msg;
    traj_utils::MINCOTraj MINCO_msg;
    polyTraj2ROSMsg(poly_msg, MINCO_msg);
    diag::log("T18",poly_msg.traj_id);
    poly_traj_pub_.publish(poly_msg);
    broadcast_ploytraj_pub_.publish(MINCO_msg);
    return true;
  }

  bool DiffReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj,
                                       double planned_switch_time, bool observation_continuation, bool early_side_gate)
  {
    const ros::Time planning_started = ros::Time::now();
    const bool mapless = planner_manager_->isMaplessMode();
    if (!mapless && mondify_final_goal_ && mondifyInCollisionFinalGoal())
    {
      ROS_WARN("Successfully modified final_goal in callReboundReplan !!!");
    }
    auto &global = planner_manager_->traj_.global_traj;
    const double committed_target_time = global.glb_t_of_lc_tgt;
    const double previous_target_time = global.last_glb_t_of_lc_tgt;
    Eigen::Vector3d proposed_target, proposed_velocity;
    bool proposed_touch_goal;
    planner_manager_->getLocalTarget(
        planning_horizen_, start_pt_, final_goal_,
        proposed_target, proposed_velocity, proposed_touch_goal);
    if (!mapless)
    {
      local_target_pt_ = proposed_target;
      local_target_vel_ = proposed_velocity;
      touch_goal_ = proposed_touch_goal;
    }

    bool allow_yaw_scan = false;
    if (mapless && planned_switch_time == 0.0 && start_vel_.norm() < 0.10 &&
        (!mapless_yaw_scan_attempted_ || (start_pt_ - mapless_yaw_scan_position_).norm() >= 0.4))
    {
      // This experiment is enabled explicitly by the simulation collector.
      // Upstream's realworld_experiment parameter also controls goal triggering
      // in simulation, so it cannot distinguish the two execution contexts.
      node_.getParamCached("mapless/simulation_yaw_observation", allow_yaw_scan);
    }
    double observation_yaw = std::numeric_limits<double>::quiet_NaN();
    const int old_id = planner_manager_->traj_.local_traj.traj_id;
    bool plan_success = planner_manager_->reboundReplan(
        start_pt_, start_vel_, start_acc_,
        proposed_target, proposed_velocity,
        (have_new_target_ || flag_use_poly_init),
        flag_randomPolyTraj, proposed_touch_goal, planned_switch_time,
        allow_yaw_scan ? &observation_yaw : nullptr, observation_continuation,
        mapless_observation_traj_pub_ && mapless_observation_traj_pub_.getNumSubscribers() > 0, early_side_gate);

    const bool retained = mapless && plan_success && old_id > 0 &&
                          old_id == planner_manager_->traj_.local_traj.traj_id;
    if (mapless)
    {
      if (plan_success && !retained)
      {
        // A sensor-verified approach can end short of the nominal target.
        const auto &accepted = planner_manager_->traj_.local_traj;
        local_target_pt_ = accepted.traj.getPos(accepted.duration);
        local_target_vel_ = accepted.traj.getVel(accepted.duration);
        touch_goal_ = proposed_touch_goal && (local_target_pt_ - final_goal_).norm() < 1e-2;
      }
      if (!plan_success || retained || planner_manager_->maplessObservationApproachActive() ||
          planner_manager_->maplessBrakingActive())
      {
        // getLocalTarget advances the cursor for warm-starting the solve.
        // A rejected or temporary stop-and-observe segment does not reach it.
        global.glb_t_of_lc_tgt = committed_target_time;
        global.last_glb_t_of_lc_tgt = previous_target_time;
      }

      // Waiting for the agreed handoff is not computation time. Including it
      // would increase the next predicted delay after every successful wait.
      const double observed_latency = (ros::Time::now() - planning_started).toSec() -
          planner_manager_->lastMaplessSwitchWaitSeconds();
      if (planned_switch_time > 0.0 && std::isfinite(observed_latency) && observed_latency > 0.0)
      {
        // Track the recent upper envelope: underpredicting causes a candidate
        // to be initialized too early, while overprediction is caught by the
        // commit-time PVA gate and is safer than an unmeasured switch.
        mapless_plan_latency_estimate_s_ = std::max(
            0.05, std::max(0.8 * mapless_plan_latency_estimate_s_, observed_latency) + 0.02);
        ROS_DEBUG_THROTTLE(2.0, "Mapless planning latency estimate: %.3fs (observed %.3fs)",
                           mapless_plan_latency_estimate_s_, observed_latency);
      }
    }

    have_new_target_ = false;

    if (plan_success && !retained)
      publishLocalTrajectory();
    else if (!plan_success && allow_yaw_scan && std::isfinite(observation_yaw))
    {
      callEmergencyStop(odom_pos_);
      mapless_yaw_scan_started_ = ros::Time::now();
      mapless_yaw_settled_stamp_ = ros::Time(0);
      mapless_yaw_scan_position_ = odom_pos_;
      mapless_yaw_target_ = observation_yaw;
      mapless_yaw_scan_active_ = mapless_yaw_scan_attempted_ = true;
      ROS_INFO("Mapless yaw observation started target_rad=%.3f", observation_yaw);
    }

    return plan_success;
  }

  void DiffReplanFSM::publishLocalTrajectory()
  {
    traj_utils::PolyTraj poly_msg;
    traj_utils::MINCOTraj minco_msg;
    polyTraj2ROSMsg(poly_msg, minco_msg);
    diag::log("T18",poly_msg.traj_id);
    const double look_yaw = planner_manager_->maplessActiveLookYaw();
    if (std::isfinite(look_yaw))
    {
      traj_utils::ObservationTraj observation;
      observation.trajectory = std::move(poly_msg);
      observation.look_yaw = look_yaw;
      mapless_observation_traj_pub_.publish(observation);
    }
    else
      poly_traj_pub_.publish(poly_msg);
    broadcast_ploytraj_pub_.publish(minco_msg);
  }

  bool DiffReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) //zx-todo
  {
    const bool mapless = planner_manager_->isMaplessMode();
    if (mapless && updateMaplessYawScan())
    {
      mapless_plan_attempted_ = false;
      return false;
    }
    if (mapless && ros::Time::now().toSec() < next_mapless_stationary_attempt_s_)
    {
      mapless_plan_attempted_ = false;
      return false;
    }
    if (!beginMaplessPlanAttempt())
      return false;

    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    if (mapless)
    {
      const bool recovering_from_stop = planner_manager_->maplessEmergencyHoldActive() ||
          planner_manager_->maplessBrakingActive() || planner_manager_->maplessObservationApproachActive();
      const bool short_recovery_pending =
          mapless_short_recovery_pending_ && planner_manager_->maplessEmergencyHoldActive();
      if (short_recovery_pending)
        mapless_short_recovery_pending_ = false;
      // On a fresh scan, give the network and its certified prefix the
      // first attempt. A scheduled yaw scan already owns the hold command.
      bool accepted = (!short_recovery_pending || planner_manager_->maplessAdaptiveBrakingEnabled()) &&
          callReboundReplan(true, false);
      if (!accepted && short_recovery_pending && !mapless_yaw_scan_active_)
      {
        Eigen::Matrix3d start;
        start << start_pt_, start_vel_, start_acc_;
        accepted = planner_manager_->commitMaplessShortRecovery(start, final_goal_,
            mapless_observation_traj_pub_ && mapless_observation_traj_pub_.getNumSubscribers() > 0);
        if (accepted)
        {
          const auto &trajectory = planner_manager_->traj_.local_traj;
          local_target_pt_ = trajectory.traj.getPos(trajectory.duration);
          local_target_vel_ = trajectory.traj.getVel(trajectory.duration);
          touch_goal_ = (local_target_pt_ - final_goal_).norm() < 1e-2;
          have_new_target_ = false;
          publishLocalTrajectory();
        }
        else
        {
          ROS_INFO("Mapless short recovery rejected; next eligible scan will use normal replanning");
        }
      }
      if (accepted && recovering_from_stop)
      {
        mapless_restart_stamp_ = planner_manager_->traj_.local_traj.start_time;
        mapless_restart_position_ = start_pt_;
      }
      // A stationary vehicle in the same scene can receive many essentially
      // identical scans. Slow retries after rejection while keeping the goal.
      next_mapless_stationary_attempt_s_ = accepted ? 0.0 : ros::Time::now().toSec() + 0.35;
      return accepted;
    }

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool DiffReplanFSM::planFromLocalTraj(const int trial_times, bool observation_continuation, double extra_switch_lead_s)
  {

    if (!beginMaplessPlanAttempt())
      return false;

    LocalTrajData *info = &planner_manager_->traj_.local_traj;
    const double now = ros::Time::now().toSec();
    double t_cur = now - info->start_time;

    if (planner_manager_->isMaplessMode())
    {
      if (info->traj_id <= 0 || !std::isfinite(now) || !std::isfinite(info->start_time) ||
          !std::isfinite(info->duration) || info->duration <= 0.0)
      {
        ROS_WARN_THROTTLE(1.0, "Mapless local replan has no valid active trajectory to predict from");
        return false;
      }
      double predicted_switch_offset = 0.0;
      if (!maplessPredictedSwitchOffset(
              now, info->start_time, info->duration,
              mapless_plan_latency_estimate_s_ + extra_switch_lead_s, 0.03, predicted_switch_offset))
      {
        ROS_WARN_THROTTLE(1.0, "Mapless replan rejected: active trajectory has insufficient remaining time for the estimated planning delay");
        return false;
      }
      const double old_t = std::max(0.0, t_cur);
      constexpr double end_guard = 0.03;
      const auto covers_switch = [&](double offset, double guard, MaplessVerificationFailure &failure) {
        const double horizon = offset - old_t + guard;
        // Cover the predicted velocity/braking envelope at the switch even
        // if it lies past the regular rolling face-ray window.
        return offset > old_t && planner_manager_->verifyMaplessTrajectory(
            info->traj, info->start_time, old_t, horizon, true, nullptr, nullptr, false, &failure,
            nullptr, true);
      };
      MaplessVerificationFailure failure;
      if (!covers_switch(predicted_switch_offset, end_guard, failure))
      {
        const double earlier_offset = failure.checked_through_sec - end_guard;
        const double remaining_at_check = info->start_time + earlier_offset - ros::Time::now().toSec();
        constexpr double minimum_solve_and_commit_sec = 0.12;
        MaplessVerificationFailure earlier_failure;
        constexpr double minimum_brake_plan_sec = 0.045;
        const bool earlier_is_covered = earlier_offset < predicted_switch_offset &&
            remaining_at_check >= minimum_solve_and_commit_sec &&
            covers_switch(earlier_offset, end_guard, earlier_failure);
        if (!earlier_is_covered)
        {
          // The braking polynomial is itself fully checked, so the old path
          // only needs to be covered until that polynomial takes over.
          constexpr double brake_guard = 0.005;
          const double brake_offset = failure.checked_through_sec - brake_guard;
          if (!observation_continuation && brake_offset > old_t && brake_offset <= predicted_switch_offset &&
              info->start_time + brake_offset - ros::Time::now().toSec() >= minimum_brake_plan_sec &&
              covers_switch(brake_offset, brake_guard, earlier_failure) &&
              planner_manager_->commitMaplessBraking(info->start_time + brake_offset))
          {
            const auto &accepted = planner_manager_->traj_.local_traj;
            local_target_pt_ = accepted.traj.getPos(accepted.duration);
            local_target_vel_ = accepted.traj.getVel(accepted.duration);
            touch_goal_ = false;
            publishLocalTrajectory();
            return true;
          }
          ROS_WARN_THROTTLE(0.5,
              "Mapless handoff blocked: %s; old prefix %.3fs, requested switch %.3fs",
              failure.reason ? failure.reason : "no positive handoff window",
              std::max(0.0, failure.checked_through_sec - old_t), predicted_switch_offset - old_t);
          return false;
        }
        predicted_switch_offset = earlier_offset;
        ROS_INFO("Mapless moved handoff earlier to %.3fs within the rechecked old prefix",
                 predicted_switch_offset - old_t);
      }
      t_cur = predicted_switch_offset;
    }
    else
    {
      // Keep upstream behavior unchanged outside mapless mode.
    }

    start_pt_ = info->traj.getPos(t_cur);
    start_vel_ = info->traj.getVel(t_cur);
    start_acc_ = info->traj.getAcc(t_cur);

    const double planned_switch_time = planner_manager_->isMaplessMode()
                                          ? info->start_time + t_cur : 0.0;
    const char *gate_trial = std::getenv("DF_EARLY_SIDE_GATE");
    const bool early_side_gate = extra_switch_lead_s > 0.0 &&
        gate_trial && std::strcmp(gate_trial, "1") == 0;
    bool success = callReboundReplan(false, false, planned_switch_time, observation_continuation, early_side_gate);

    if (planner_manager_->isMaplessMode())
      return success;

    if (!success)
    {
      success = callReboundReplan(true, false);
      if (!success)
      {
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

  bool DiffReplanFSM::beginMaplessPlanAttempt()
  {
    mapless_plan_attempted_ = false;
    if (!planner_manager_->isMaplessMode())
      return true;

    const double cloud_stamp = planner_manager_->latestMaplessCloudStamp();
    if (!std::isfinite(cloud_stamp) || cloud_stamp <= last_mapless_plan_cloud_stamp_ + 1e-9)
      return false;

    last_mapless_plan_cloud_stamp_ = cloud_stamp;
    mapless_plan_attempted_ = true;
    return true;
  }

  bool DiffReplanFSM::updateMaplessYawScan()
  {
    if (!mapless_yaw_scan_active_)
      return false;
    const ros::Time now = ros::Time::now();
    const double cloud = planner_manager_->latestMaplessCloudStamp();
    const double age = (now - odom_stamp_).toSec();
    if (mandatory_stop_ || !have_target_ || !planner_manager_->maplessEmergencyHoldActive() ||
        (now - mapless_yaw_scan_started_).toSec() > 2.5 || age < 0.0 || age > 0.2 ||
        odom_vel_.norm() >= 0.10 || (odom_pos_ - mapless_yaw_scan_position_).norm() > 0.05 ||
        !planner_manager_->maplessTurnClearOfObservedReturns(mapless_yaw_scan_position_))
    {
      mapless_yaw_scan_active_ = false;
      ROS_INFO("Mapless yaw observation stopped without a confirmed scan");
      return false;
    }

    if (std::isfinite(odom_yaw_) && std::abs(std::remainder(odom_yaw_ - mapless_yaw_target_, 2.0 * M_PI)) < 0.10)
    {
      if (mapless_yaw_settled_stamp_.isZero())
        mapless_yaw_settled_stamp_ = odom_stamp_;
      if (cloud > mapless_yaw_settled_stamp_.toSec() + 0.08)
      {
        mapless_yaw_scan_active_ = false;
        next_mapless_stationary_attempt_s_ = 0.0;
        geometry_msgs::PointStamped observation;
        observation.header.stamp = mapless_yaw_settled_stamp_ + ros::Duration(0.08);
        observation.header.frame_id = odom_frame_id_;
        observation.point.x = odom_pos_.x();
        observation.point.y = odom_pos_.y();
        observation.point.z = odom_pos_.z();
        mapless_yaw_observation_pub_.publish(observation);
        ROS_INFO("Mapless yaw observation confirmed cloud=%.9f yaw_rad=%.3f", cloud, odom_yaw_);
        return false;
      }
    }
    else
      mapless_yaw_settled_stamp_ = ros::Time(0);

    quadrotor_msgs::PositionCommand command;
    command.header.stamp = now;
    command.yaw = mapless_yaw_target_;
    mapless_hold_yaw_pub_.publish(command);
    return true;
  }

    bool DiffReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp, bool flag_2replan)
  {
    bool success = false;
    std::vector<Eigen::Vector3d> one_pt_wps;
    one_pt_wps.push_back(next_wp);
    success = planner_manager_->planGlobalTrajWaypoints(
        odom_pos_, odom_vel_, Eigen::Vector3d::Zero(),
        one_pt_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    // visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);
    if (success)
    {
      mapless_yaw_scan_active_ = mapless_yaw_scan_attempted_ = false;
      final_goal_ = next_wp;
      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->traj_.global_traj.duration / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->traj_.global_traj.traj.getPos(i * step_size_t);
      }
      have_target_ = true;
      have_new_target_ = true;
      next_mapless_stationary_attempt_s_ = 0.0;
      mapless_restart_stamp_ = 0.0;
      mapless_short_recovery_pending_ = false;
      planner_manager_->clearMaplessBrakingProbe();
      planner_manager_->clearMaplessLateralRecovery();
      /*** FSM ***/
      if (exec_state_ != WAIT_TARGET && flag_2replan && exec_state_ != EMERGENCY_STOP)
      {
        ros::Time start_time = ros::Time::now();
        ros::Duration timeout(0.5); 
        while (exec_state_ != EXEC_TRAJ)
        {
          ros::spinOnce();
          ros::Duration(0.001).sleep();
          if (ros::Time::now() - start_time > timeout)
          {
            ROS_WARN("Timeout waiting for state to change to EXEC_TRAJ.");
            return false; 
          }
        }
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }
      else if(exec_state_ == EMERGENCY_STOP)
      {
        return true;
      }
      // visualization_->displayGoalPoint(final_goal_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
       visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }
    return success;
  }

  bool DiffReplanFSM::mondifyInCollisionFinalGoal()
  {
    if (planner_manager_->isMaplessMode())
      return false; // the remote goal is a reference, not a locally observable free-space claim
    if (planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
    {
      Eigen::Vector3d orig_goal = final_goal_;
      double t_step = planner_manager_->grid_map_->getResolution() / planner_manager_->pp_.max_vel_;
      for (double t = planner_manager_->traj_.global_traj.duration; t > 0; t -= t_step)
      {
        Eigen::Vector3d pt = planner_manager_->traj_.global_traj.traj.getPos(t);
        if (!planner_manager_->grid_map_->getInflateOccupancy(pt))
        {
          for (int i = 6; i > 0; i--)
          {
            if (t - i * t_step > 0)
            {
              Eigen::Vector3d pt_tmp = planner_manager_->traj_.global_traj.traj.getPos(t - i * t_step);
              if (!planner_manager_->grid_map_->getInflateOccupancy(pt_tmp))
              {
                pt = pt_tmp;
                break;
              }
            }
          }
          if (planNextWaypoint(pt, false)) // final_goal_=pt inside if success
          {
            ROS_INFO("Current in-collision waypoint (%.3f, %.3f %.3f) has been modified to (%.3f, %.3f %.3f)",
                     orig_goal(0), orig_goal(1), orig_goal(2), final_goal_(0), final_goal_(1), final_goal_(2));
            return true;
          }
        }

        if (t <= t_step)
        {
          ROS_ERROR("Can't find any collision-free point on global traj.");
        }
      }
    }

    return false;
  }

  void DiffReplanFSM::waypointCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    if (!end_wp.allFinite())
    {
      ROS_WARN("Ignoring non-finite goal");
      return;
    }
    if (!planner_manager_->isMaplessMode() && planner_manager_->grid_map_->getInflateOccupancy(end_wp) == -1)
    {
      ROS_WARN("The goal is outside the safe fence, ignore this goal!");
      return;
    }
    ROS_INFO("Received goal: %f, %f, %f", end_wp(0), end_wp(1), end_wp(2));
    if (planNextWaypoint(end_wp, true))
    {
      last_target_change_time_ = ros::Time::now().toSec();
      have_trigger_ = true;
    }
  }

  void DiffReplanFSM::readGivenWpsAndPlan()
  {
    if (waypoint_num_ <= 0)
    {
      ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];
    }

    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    // plan first global waypoint
    wpt_id_ = 0;
    planNextWaypoint(wps_[wpt_id_], true);
  }

  void DiffReplanFSM::mandatoryStopCallback(const std_msgs::Empty &msg)
  {
    mapless_yaw_scan_active_ = false;
    mandatory_stop_ = true;
    ROS_ERROR("Received a mandatory stop command!");
    if (planner_manager_->isMaplessMode())
      flag_escape_emergency_ = true;
    changeFSMExecState(EMERGENCY_STOP, "Mandatory Stop");
    enable_fail_safe_ = false;
  }

  void DiffReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    if (planner_manager_->isMaplessMode() &&
        (!std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
         !std::isfinite(msg->pose.pose.position.z) || !std::isfinite(msg->twist.twist.linear.x) ||
         !std::isfinite(msg->twist.twist.linear.y) || !std::isfinite(msg->twist.twist.linear.z) ||
         msg->header.stamp.isZero() || (have_odom_ && msg->header.stamp <= odom_stamp_)))
      return;
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    odom_stamp_ = msg->header.stamp;
    const auto &q = msg->pose.pose.orientation;
    const Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
    odom_yaw_ = std::numeric_limits<double>::quiet_NaN();
    if (orientation.coeffs().allFinite() && orientation.norm() > 1e-8)
    {
      const Eigen::Matrix3d rotation = orientation.normalized().toRotationMatrix();
      odom_yaw_ = std::atan2(rotation(1, 0), rotation(0, 0));
    }
    odom_frame_id_ = msg->header.frame_id;
    have_odom_ = true;
  }

  void DiffReplanFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << endl;
  }

  void DiffReplanFSM::RecvBroadcastMINCOTrajCallback(const traj_utils::MINCOTrajConstPtr &msg)
  {
    const size_t recv_id = (size_t)msg->drone_id;
    if ((int)recv_id == planner_manager_->pp_.drone_id) // myself
      return;

    if (msg->drone_id < 0)
    {
      ROS_ERROR("drone_id < 0 is not allowed in a swarm system!");
      return;
    }
    if (msg->order != 5)
    {
      ROS_ERROR("Only support trajectory order equals 5 now!");
      return;
    }
    if (msg->duration.size() != (msg->inner_x.size() + 1))
    {
      ROS_ERROR("WRONG trajectory parameters.");
      return;
    }
    if (planner_manager_->traj_.swarm_traj.size() > recv_id &&
        planner_manager_->traj_.swarm_traj[recv_id].drone_id == (int)recv_id &&
        msg->start_time.toSec() - planner_manager_->traj_.swarm_traj[recv_id].start_time <= 0)
    {
      ROS_WARN("Received drone %d's trajectory out of order or duplicated, abandon it.", (int)recv_id);
      return;
    }

    ros::Time t_now = ros::Time::now();
    if (abs((t_now - msg->start_time).toSec()) > 0.25)
    {

      if (abs((t_now - msg->start_time).toSec()) < 10.0) // 10 seconds offset, more likely to be caused by unsynced system time.
      {
        ROS_WARN("Time stamp diff: Local - Remote Agent %d = %fs",
                 msg->drone_id, (t_now - msg->start_time).toSec());
      }
      else
      {
        ROS_ERROR("Time stamp diff: Local - Remote Agent %d = %fs, swarm time seems not synchronized, abandon!",
                  msg->drone_id, (t_now - msg->start_time).toSec());
        return;
      }
    }

    /* Fill up the buffer */
    if (planner_manager_->traj_.swarm_traj.size() <= recv_id)
    {
      for (size_t i = planner_manager_->traj_.swarm_traj.size(); i <= recv_id; i++)
      {
        LocalTrajData blank;
        blank.drone_id = -1;
        blank.start_time = 0.0;
        planner_manager_->traj_.swarm_traj.push_back(blank);
      }
    }

    if ( msg->start_time.toSec() <= planner_manager_->traj_.swarm_traj[recv_id].start_time ) // This must be called after buffer fill-up
    {
      ROS_WARN("Old traj received, ignored.");
      return;
    }

    /* Parse and store data */

    int piece_nums = msg->duration.size();
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << msg->start_p[0], msg->start_v[0], msg->start_a[0],
        msg->start_p[1], msg->start_v[1], msg->start_a[1],
        msg->start_p[2], msg->start_v[2], msg->start_a[2];
    tailState << msg->end_p[0], msg->end_v[0], msg->end_a[0],
        msg->end_p[1], msg->end_v[1], msg->end_a[1],
        msg->end_p[2], msg->end_v[2], msg->end_a[2];
    Eigen::MatrixXd innerPts(3, piece_nums - 1);
    Eigen::VectorXd durations(piece_nums);
    for (int i = 0; i < piece_nums - 1; i++)
      innerPts.col(i) << msg->inner_x[i], msg->inner_y[i], msg->inner_z[i];
    for (int i = 0; i < piece_nums; i++)
      durations(i) = msg->duration[i];
    poly_traj::MinJerkOpt MJO;
    MJO.reset(headState, tailState, piece_nums);
    MJO.generate(innerPts, durations);

    /* Ignore the trajectories that are far away */
    Eigen::MatrixXd cps_chk = MJO.getInitConstraintPoints(5); // K = 5, such accuracy is sufficient
    bool far_away = true;
    for (int i = 0; i < cps_chk.cols(); ++i)
    {
      if ((cps_chk.col(i) - odom_pos_).norm() < planner_manager_->pp_.planning_horizen_ * 4 / 3) // close to me that can not be ignored
      {
        far_away = false;
        break;
      }
    }
    if (!far_away || !have_recv_pre_agent_) // Accept a far traj if no previous agent received
    {
      poly_traj::Trajectory trajectory = MJO.getTraj();
      planner_manager_->traj_.swarm_traj[recv_id].traj = trajectory;
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = recv_id;
      planner_manager_->traj_.swarm_traj[recv_id].traj_id = msg->traj_id;
      planner_manager_->traj_.swarm_traj[recv_id].start_time = msg->start_time.toSec();
      planner_manager_->traj_.swarm_traj[recv_id].duration = trajectory.getTotalDuration();
      planner_manager_->traj_.swarm_traj[recv_id].start_pos = trajectory.getPos(0.0);
      planner_manager_->traj_.swarm_traj[recv_id].des_clearance = msg->des_clearance;

      /* Check Collision */
      if (planner_manager_->checkCollision(recv_id))
      {
        changeFSMExecState(REPLAN_TRAJ, "SWARM_CHECK");
      }

      /* Check if receive agents have lower drone id */
      if (!have_recv_pre_agent_)
      {
        if ((int)planner_manager_->traj_.swarm_traj.size() >= planner_manager_->pp_.drone_id)
        {
          for (int i = 0; i < planner_manager_->pp_.drone_id; ++i)
          {
            if (planner_manager_->traj_.swarm_traj[i].drone_id != i)
            {
              break;
            }

            have_recv_pre_agent_ = true;
          }
        }
      }
    }
    else
    {
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = -1; // Means this trajectory is invalid
    }
  }

  void DiffReplanFSM::polyTraj2ROSMsg(traj_utils::PolyTraj &poly_msg, traj_utils::MINCOTraj &MINCO_msg)
  {

    auto data = &planner_manager_->traj_.local_traj;
    Eigen::VectorXd durs = data->traj.getDurations();
    int piece_num = data->traj.getPieceNum();

    poly_msg.drone_id = planner_manager_->pp_.drone_id;
    poly_msg.traj_id = data->traj_id;
    poly_msg.start_time = ros::Time(data->start_time);
    poly_msg.order = 5; // todo, only support order = 5 now.
    poly_msg.duration.resize(piece_num);
    poly_msg.coef_x.resize(6 * piece_num);
    poly_msg.coef_y.resize(6 * piece_num);
    poly_msg.coef_z.resize(6 * piece_num);
    for (int i = 0; i < piece_num; ++i)
    {
      poly_msg.duration[i] = durs(i);

      poly_traj::CoefficientMat cMat = data->traj.getPiece(i).getCoeffMat();
      int i6 = i * 6;
      for (int j = 0; j < 6; j++)
      {
        poly_msg.coef_x[i6 + j] = cMat(0, j);
        poly_msg.coef_y[i6 + j] = cMat(1, j);
        poly_msg.coef_z[i6 + j] = cMat(2, j);
      }
    }

    MINCO_msg.drone_id = planner_manager_->pp_.drone_id;
    MINCO_msg.traj_id = data->traj_id;
    MINCO_msg.start_time = ros::Time(data->start_time);
    MINCO_msg.order = 5; // todo, only support order = 5 now.
    MINCO_msg.duration.resize(piece_num);
    MINCO_msg.des_clearance = planner_manager_->getSwarmClearance();
    Eigen::Vector3d vec;
    vec = data->traj.getPos(0);
    MINCO_msg.start_p[0] = vec(0), MINCO_msg.start_p[1] = vec(1), MINCO_msg.start_p[2] = vec(2);
    vec = data->traj.getVel(0);
    MINCO_msg.start_v[0] = vec(0), MINCO_msg.start_v[1] = vec(1), MINCO_msg.start_v[2] = vec(2);
    vec = data->traj.getAcc(0);
    MINCO_msg.start_a[0] = vec(0), MINCO_msg.start_a[1] = vec(1), MINCO_msg.start_a[2] = vec(2);
    vec = data->traj.getPos(data->duration);
    MINCO_msg.end_p[0] = vec(0), MINCO_msg.end_p[1] = vec(1), MINCO_msg.end_p[2] = vec(2);
    vec = data->traj.getVel(data->duration);
    MINCO_msg.end_v[0] = vec(0), MINCO_msg.end_v[1] = vec(1), MINCO_msg.end_v[2] = vec(2);
    vec = data->traj.getAcc(data->duration);
    MINCO_msg.end_a[0] = vec(0), MINCO_msg.end_a[1] = vec(1), MINCO_msg.end_a[2] = vec(2);
    MINCO_msg.inner_x.resize(piece_num - 1);
    MINCO_msg.inner_y.resize(piece_num - 1);
    MINCO_msg.inner_z.resize(piece_num - 1);
    Eigen::MatrixXd pos = data->traj.getPositions();
    for (int i = 0; i < piece_num - 1; i++)
    {
      MINCO_msg.inner_x[i] = pos(0, i + 1);
      MINCO_msg.inner_y[i] = pos(1, i + 1);
      MINCO_msg.inner_z[i] = pos(2, i + 1);
    }
    for (int i = 0; i < piece_num; i++)
      MINCO_msg.duration[i] = durs[i];
  }

  bool DiffReplanFSM::measureGroundHeight(double &height)
  {
    if (planner_manager_->isMaplessMode())
      return false; // no elevation map is constructed in mapless mode
    if (planner_manager_->traj_.local_traj.pts_chk.size() < 3) // means planning have not started
    {
      return false;
    }

    auto traj = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    ros::Time t_now = ros::Time::now();

    double forward_t = 2.0 / planner_manager_->pp_.max_vel_; //2.0m
    double traj_t = (t_now.toSec() - traj->start_time) + forward_t;
    if (traj_t <= traj->duration)
    {
      Eigen::Vector3d forward_p = traj->traj.getPos(traj_t);

      double reso = map->getResolution();
      for (;; forward_p(2) -= reso)
      {
        int ret = map->getOccupancy(forward_p);
        if (ret == -1) // reach map bottom
        {
          return false;
        }
        if (ret == 1) // reach the ground
        {
          height = forward_p(2);

          std_msgs::Float64 height_msg;
          height_msg.data = height;
          ground_height_pub_.publish(height_msg);

          return true;
        }
      }
    }

    return false;
  }
  Eigen::Vector3d DiffReplanFSM::projectPointToLineSegment(const Eigen::Vector3d& a,
                                                          const Eigen::Vector3d& b,
                                                          const Eigen::Vector3d& p)
  {
      double t = 0.0;
      Eigen::Vector3d ab = b - a;
      double ab2 = ab.squaredNorm();   
      double ab_norm = ab.norm();
      if (ab2 < 1e-8)                  
      {
        t = 0.0;
        return a;
      }
      t = (p - a).dot(ab) / ab2;       
      if (t < 0.0)                     
      {
        t = 0.0;
        return a;
      }
      else if (t > 1.0)                
      {
        t = 1.0;
        return b;
      }
      return a + t * ab;
  }
} // namespace diff_planner
