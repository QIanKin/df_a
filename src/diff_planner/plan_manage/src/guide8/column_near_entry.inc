          if (near_entry_guide && nominal_witness.valid && guide_knots.cols() > 0 && !touch_goal)
          {
            const Eigen::Vector3d obstacle = nominal_witness.obstacle_point - start_pt;
            const double station = forward.dot(obstacle);
            const double across = lateral_at(station) - left.dot(obstacle);
            if (station > .40 && station < 3.4 && std::abs(obstacle.z()) < .40 &&
                std::abs(across) > .12)
            {
              const double side = across > 0. ? 1. : -1.;
              double edge = side * left.dot(obstacle);
              for (const auto &point : guide_audit_request_points)
              {
                const Eigen::Vector3d delta = point - start_pt;
                if ((delta-obstacle).head<2>().squaredNorm() <= .48*.48 && std::abs(delta.z()) < .30)
                  edge = std::max(edge, side * left.dot(delta));
              }
              const double radius = .5 * std::hypot(mapless_body_x_, mapless_body_y_);
              const double velocity = std::max(0., start_vel.dot(forward));
              const double lead = std::min(1., .35 + .35 * velocity);
              const double original_station = forward.dot(guide_knots.col(0) - start_pt);
              const double entry_station = std::min(original_station, std::max(.20, station-lead));
              const double duration = std::min(.85, times(0));
              const double original_lateral = side * left.dot(guide_knots.col(0) - start_pt);
              const double reachable = side * start_vel.dot(left) * duration +
                  .5 * std::max(.3, .65 * pp_.max_acc_) * duration * duration;
              const double desired = std::min({edge + radius + .06, reachable, .65});
              if (entry_station > .15 && desired > original_lateral + .04 && desired > .06)
              {
                guide_knots.col(0) += (entry_station-original_station)*forward +
                    side * (desired-original_lateral)*left;
                used_column_entry = true;
                ROS_INFO("DF_COLUMN_ENTRY station=%.3f obstacle_station=%.3f lateral=%.3f v=%.3f",
                         entry_station, station, side*desired, start_vel.norm());
              }
            }
          }
