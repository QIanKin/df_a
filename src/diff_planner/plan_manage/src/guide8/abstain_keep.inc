      const char *keep_trial = std::getenv("DF_ABSTAIN_KEEP");
      if (keep_trial && std::strcmp(keep_trial, "1") == 0 && below_route_gate &&
          inference_status == NeuralConstraintStatus::NO_PROPOSAL && nominal_witness.valid &&
          preparing_moving_candidate && !touch_goal && !observation_continuation &&
          !maplessBrakingActive() && !maplessObservationApproachActive() &&
          !mapless_emergency_hold_latched_)
      {
        const auto &active = traj_.local_traj;
        const double now = ros::Time::now().toSec();
        const double from = now - active.start_time;
        const double horizon = std::max(mapless_verification_horizon_,
            planned_switch_time - now + mapless_replan_period_s_);
        const bool enough = active.traj_id > 0 && from >= 0.0 &&
            active.duration - from >= horizon && now < mapless_candidate_deadline;
        MaplessVerificationFailure failure;
        MaplessBrakingPreview preview;
        const bool passed = enough &&
            active.traj.getVel(from).head<2>().norm() >= 0.30 &&
            verifyMaplessTrajectory(active.traj, active.start_time, from, horizon, true,
                nullptr, nullptr, true, &failure, nullptr, true, false, horizon,
                mapless_active_look_yaw_, &preview);
        const bool retained = passed && preview.checked &&
            (!std::isfinite(preview.speed_limit) ||
             preview.speed_limit >= active.traj.getVel(from).head<2>().norm() - .10) &&
            ros::Time::now().toSec() < mapless_candidate_deadline;
        ROS_INFO("DF_ABSTAIN_KEEP active=%d pass=%d retained=%d horizon=%.3f cap=%.3f reason=%s",
                 active.traj_id, passed, retained, horizon, preview.speed_limit,
                 failure.reason ? failure.reason : !enough ? "insufficient old path or time" :
                 !passed ? "old path is too slow" : !retained ? "braking preview or deadline" : "none");
        if (retained)
          return true;
      }
