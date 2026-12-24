      constexpr bool compare_plane_sources = true; // Guide8 always builds 3D planes.
      constexpr bool geometry_3d_source = true;
      const char *plane_source = "geometry3d";
      if (mapless_mode_ && world_guide.size() == 8 && seed.getPieceNum() >= 1)
      {
        const int pieces = seed.getPieceNum();
        const auto &nominal = seed;
        Eigen::Vector3d forward = seed.getJuncPos(pieces) - start_pt;
        forward.z() = 0.;
        if (forward.norm() > .05)
        {
          forward.normalize();
          const Eigen::Vector3d left(-forward.y(), forward.x(), 0.);
          std::vector<std::pair<double, double>> stations{{0., 0.}};
          for (const auto &point : world_guide)
            if (point.allFinite() && forward.dot(point - start_pt) > 0.05)
              stations.emplace_back(forward.dot(point - start_pt), left.dot(point - start_pt));
          std::sort(stations.begin(), stations.end());
          const auto lateral_at = [&](double station) {
            auto upper = std::upper_bound(stations.begin(), stations.end(),
                std::make_pair(station, std::numeric_limits<double>::infinity()));
            if (upper == stations.end())
              return stations.back().second;
            const auto lower = upper - 1;
            return lower->second + (upper->second - lower->second) *
                (station - lower->first) / (upper->first - lower->first);
          };
          const auto times = nominal.getDurations();
          const Eigen::MatrixXd initial = nominal.getPositions().middleCols(1, pieces - 1);
          Eigen::MatrixXd guide_knots = initial;
          for (int i = 0; i < guide_knots.cols(); ++i)
          {
            const Eigen::Vector3d offset = guide_knots.col(i) - start_pt;
            const double desired = lateral_at(std::max(0., forward.dot(offset)));
            guide_knots.col(i) += std::max(-0.65, std::min(0.65,
                desired - left.dot(offset))) * left;
          }
#include "column_near_entry.inc"
          Eigen::Matrix3d head, tail;
          head << start_pt, start_vel, start_acc;
          tail << nominal.getJuncPos(pieces), nominal.getJuncVel(pieces), nominal.getJuncAcc(pieces);
          poly_traj::MinJerkOpt guide_seed;
          guide_seed.reset(head, tail, pieces);
          guide_seed.generate(guide_knots, times);
#include "piece_plane_3d.inc"
          alternate_learned_constraints.clear();
          if(geometry_3d_source) {
            p125_guided=true;
            const char mode=live_mode();
            if(mode!='A') p125_added=configure(learned_constraints,guide_audit_request_points,world_guide,
                mode=='B'||mode=='D',mode=='C'||mode=='D',.5*std::hypot(mapless_body_x_,mapless_body_y_),
                .5*mapless_body_z_,mapless_clearance_);
          }
          ploy_traj_opt_->setConstraintPoints(learned_constraints);
          seed = guide_seed.getTraj();
          ROS_INFO("DF_PURE_COLUMN_PLANES source=%s call=%llu guide_points=%zu",
                   plane_source, static_cast<unsigned long long>(neural_inference_calls_), world_guide.size());
        }
      }
