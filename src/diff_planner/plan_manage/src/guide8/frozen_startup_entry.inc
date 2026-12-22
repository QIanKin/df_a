        const char *entry_trial = std::getenv("DF_FROZEN_ENTRY");
        if (entry_trial && std::strcmp(entry_trial, "1") == 0 && !verified &&
            !touch_goal && !observation_continuation && !mapless_emergency_hold_latched_ &&
            traj_.local_traj.traj_id > 0 && world_guide.size() == 8 && learned_witness.valid &&
            learned_verification_failure.time_sec <= 2.10 &&
            learned_verification_failure.reason &&
            std::strcmp(learned_verification_failure.reason,
                "first-return point is inside required whole-body clearance") == 0 &&
            ros::Time::now().toSec() + .020 < mapless_candidate_deadline)
        {
          const auto snapshot = [&]() {
            std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
            return OpeningVerificationSnapshot{ros::Time::now().toSec(), mapless_ray_history_,
                mapless_odom_history_, mapless_command_stamp_, mapless_command_yaw_,
                mapless_command_yaw_rate_, neural_have_odom_};
          }();
          struct FrozenEntryObservation
          {
            const OpeningVerificationSnapshot *old = opening_verification_snapshot_;
            explicit FrozenEntryObservation(const OpeningVerificationSnapshot &state)
            { opening_verification_snapshot_ = &state; }
            ~FrozenEntryObservation() { opening_verification_snapshot_ = old; }
          } scope(snapshot);
          const double stamp = std::max(snapshot.now, planned_switch_time);
          const double budget_ms = (mapless_candidate_deadline - snapshot.now) * 1000.;
          const auto state_start = ros::WallTime::now();
          const auto check = [&](const poly_traj::Trajectory &path, double horizon,
                                 MaplessVerificationFailure &failure, MaplessCollisionWitness &hit,
                                 MaplessVerificationTrace &trace) {
            return verifyMaplessTrajectory(path, stamp, 0., horizon, false, nullptr, &hit, false,
                &failure, &trace, false, false, braking_preview_s,
                std::numeric_limits<double>::quiet_NaN(), nullptr, preparing_moving_candidate, snapshot.now);
          };
          MaplessVerificationFailure ref_fail;
          MaplessCollisionWitness ref_hit;
          MaplessVerificationTrace ref_trace;
          const bool ref_pass = check(fast, -1., ref_fail, ref_hit, ref_trace);
          if (!ref_hit.valid && learned_witness.valid)
            ref_hit = learned_witness;
          if (!ref_hit.valid && nominal_witness.valid)
            ref_hit = nominal_witness;
          const double ref_ms = (ros::WallTime::now() - state_start).toSec() * 1000.;
          ROS_INFO("DF_MIDFLIGHT_ENTRY_STATE call=%llu frames=%zu p=%.8f,%.8f,%.8f v=%.8f,%.8f,%.8f a=%.8f,%.8f,%.8f "
              "cutoff=%.9f switch=%.9f deadline=%.9f budget_ms=%.3f ref_live=%d ref=%d ref_t=%.3f ref_clear=%.4f ref_ms=%.3f reason=%s",
              static_cast<unsigned long long>(neural_inference_calls_), last_successful_cloud_frames_,
              start_pt.x(),start_pt.y(),start_pt.z(),start_vel.x(),start_vel.y(),start_vel.z(),
              start_acc.x(),start_acc.y(),start_acc.z(),snapshot.now,stamp,mapless_candidate_deadline,
              budget_ms,verified,ref_pass,ref_fail.time_sec,ref_hit.valid ? ref_hit.box_surface_distance : -1.,ref_ms,
              ref_fail.reason ? ref_fail.reason : "none");
          const auto &base = initMJO.getTraj();
          const int pieces = base.getPieceNum();
          Eigen::Vector3d forward = base.getJuncPos(pieces)-start_pt;
          forward.z() = 0.;
          if (ref_hit.valid && pieces >= 2 && forward.norm() > .5)
          {
            forward.normalize();
            const Eigen::Vector3d left(-forward.y(),forward.x(),0.);
            const Eigen::Vector3d obstacle = ref_hit.obstacle_point-start_pt;
            const double station = forward.dot(obstacle);
            const double obstacle_lateral = left.dot(obstacle);
            const auto closest = std::min_element(world_guide.begin(), world_guide.end(),
                [&](const Eigen::Vector3d &a,const Eigen::Vector3d &b){
                  return std::abs(forward.dot(a-start_pt)-station) < std::abs(forward.dot(b-start_pt)-station);
                });
            const double side = left.dot(*closest-start_pt) >= obstacle_lateral ? 1. : -1.;
            const double radius = .5*std::hypot(mapless_body_x_,mapless_body_y_);
            const auto seed_positions = base.getPositions();
            Eigen::MatrixXd knots = seed_positions.middleCols(1,pieces-1);
            // Reconstruct the ordinary eight-point seed and keep its exit knots.
            std::vector<std::pair<double,double>> stations{{0.,0.}};
            for (const auto &p: world_guide)
              if (forward.dot(p-start_pt)>.05)
                stations.emplace_back(forward.dot(p-start_pt),left.dot(p-start_pt));
            std::sort(stations.begin(),stations.end());
            for (int i=0;i<knots.cols();++i)
            {
              const Eigen::Vector3d offset=knots.col(i)-start_pt;
              const double along=std::max(0.,forward.dot(offset));
              auto next=std::upper_bound(stations.begin(),stations.end(),
                  std::make_pair(along,std::numeric_limits<double>::infinity()));
              double guide_lateral=stations.back().second;
              if(next!=stations.end())
              {
                auto before=std::prev(next);
                guide_lateral=before->second+(next->second-before->second)*
                    (along-before->first)/(next->first-before->first);
              }
              knots.col(i)+=std::max(-.65,std::min(.65,guide_lateral-left.dot(offset)))*left;
            }
            const auto times = base.getDurations();
            Eigen::Matrix3d head,tail;
            head << start_pt,start_vel,start_acc;
            tail << base.getJuncPos(pieces),base.getJuncVel(pieces),base.getJuncAcc(pieces);
            ros::NodeHandle audit_nh("~");
            Mocha3DOptimizer solver;
            solver.setParam(audit_nh);
            solver.setMaplessMode(true,mapless_sample_step_);
            solver.setIfTouchGoal(touch_goal);
            solver.setDroneId(pp_.drone_id);
            solver.setSwarmTrajs(&traj_.swarm_traj);
            solver.setMaplessRouteCeiling(lateral_ceiling);
            if (station > .25 && station < 3.50)
            for (double side_test : {side})
            {
              const auto begin = ros::WallTime::now();
              Eigen::MatrixXd shifted = knots;
              int changed = 0;
              for (int i=0;i<shifted.cols();++i)
              {
                Eigen::Vector3d delta=shifted.col(i)-start_pt;
                const double along=forward.dot(delta);
                if (along < .1 || along > station+.65)
                  continue;
                const double onset=std::min(1.,along/std::max(.3,station-.55));
                const double target=obstacle_lateral+side_test*(radius+.13);
                const double shift=std::min(.50,std::max(0.,side_test*(target-left.dot(delta))));
                if (shift > .015)
                {
                  shifted.col(i)+=side_test*onset*shift*left;
                  ++changed;
                }
              }
              if (!changed)
              {
                ROS_INFO("DF_MIDFLIGHT_ENTRY_TRIAL call=%llu same_side=%d changed=0",
                    static_cast<unsigned long long>(neural_inference_calls_),side_test==side);
                continue;
              }
              poly_traj::MinJerkOpt proposal;
              proposal.reset(head,tail,pieces);
              proposal.generate(shifted,times);
              const auto queries=proposal.getInitConstraintPoints(getCpsNumPrePiece());
              ConstraintPoints planes;
              planes.resize_cp(queries.cols());
              planes.points=queries;
              for(int row=1;row<queries.cols();++row)
              {
                double nearest=.82*.82;
                Eigen::Vector3d normal=Eigen::Vector3d::Zero(), hit=Eigen::Vector3d::Zero();
                for(const auto &p:guide_audit_request_points)
                {
                  Eigen::Vector3d v=queries.col(row)-p;
                  if(std::abs(v.z())>.28) continue;
                  v.z()=0.;
                  const double d=v.squaredNorm();
                  if(d>.0025 && d<nearest)
                  { nearest=d; normal=v.normalized(); hit=p; }
                }
                if(normal.squaredNorm()>.5)
                {
                  planes.direction[row].push_back(normal);
                  planes.base_point[row].push_back(hit+(radius+.02)*normal);
                }
              }
              solver.setConstraintPoints(planes);
              double cost=0.;
              const bool solved=solver.optimizeTrajectory(head,tail,shifted,times,cost);
              const double solve_ms=(ros::WallTime::now()-begin).toSec()*1000.;
              MaplessVerificationFailure failure, exit_failure;
              MaplessVerificationTrace trace, exit_trace;
              MaplessCollisionWitness hit, exit_hit;
              bool pass=false, past_pillar=false;
              double exit_t=-1.;
              if(solved)
              {
                const auto path=solver.getMinJerkOpt().getTraj();
                pass=check(path,-1.,failure,hit,trace);
                for(double t=.02;t<=path.getTotalDuration();t+=.02)
                  if(forward.dot(path.getPos(t)-start_pt)>=station+.5)
                  { exit_t=t; break; }
                if(pass && exit_t>0.)
                  past_pillar=check(path,exit_t,exit_failure,exit_hit,exit_trace);
              }
              const double total_ms=(ros::WallTime::now()-begin).toSec()*1000.;
              const bool same_inputs=ref_trace.ray_stamps==trace.ray_stamps &&
                  ref_trace.odom_stamps==trace.odom_stamps && !trace.ray_stamps.empty() &&
                  ref_trace.command_stamp==trace.command_stamp;
              if (!ref_pass && !verified && side_test==side && same_inputs && past_pillar &&
                  ros::Time::now().toSec()+.008 < mapless_candidate_deadline)
              {
                // The shadow used frozen data. Recheck with live data before
                // offering the result to the original handoff path.
                opening_verification_snapshot_ = scope.old;
                MaplessCollisionWitness live_hit;
                MaplessVerificationFailure live_failure;
                MaplessBrakingPreview live_preview;
                const auto trial_path = solver.getMinJerkOpt().getTraj();
                const bool live_pass = verify_learned(trial_path, live_hit, live_failure,
                    adaptive ? &live_preview : nullptr);
                opening_verification_snapshot_ = &snapshot;
                if (live_pass && ros::Time::now().toSec()+.008 < mapless_candidate_deadline)
                {
                  learned_candidate = solver.getMinJerkOpt();
                  learned_cost = cost;
                  learned_constraints = planes;
                  ploy_traj_opt_->setConstraintPoints(planes);
                  fast = trial_path;
                  column_entry_candidate = trial_path;
                  verified = true;
                  learned_witness = live_hit;
                  learned_verification_failure = live_failure;
                  preview = live_preview;
                  ROS_INFO("DF_MIDFLIGHT_ENTRY_SELECTED call=%llu",
                      static_cast<unsigned long long>(neural_inference_calls_));
                }
              }
              ROS_INFO("DF_MIDFLIGHT_ENTRY_TRIAL call=%llu same_side=%d changed=%d same_inputs=%d solved=%d "
                  "pass=%d exit=%d within=%d solve_ms=%.3f total_ms=%.3f fail_t=%.3f exit_t=%.3f min_hit=%.4f "
                  "reason=%s | exit_reason=%s",
                  static_cast<unsigned long long>(neural_inference_calls_),side_test==side,changed,same_inputs,solved,
                  pass,past_pillar,pass&&total_ms+8.<budget_ms,solve_ms,total_ms,failure.time_sec,exit_t,
                  hit.valid ? hit.box_surface_distance : -1.,failure.reason ? failure.reason : "none",
                  exit_failure.reason ? exit_failure.reason : "none");
            }
          }
        }
