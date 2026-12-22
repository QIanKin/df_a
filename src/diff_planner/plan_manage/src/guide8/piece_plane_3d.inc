          if (geometry_3d_source)
          {
            const auto started = std::chrono::steady_clock::now();
            std::vector<std::pair<double, double>> guide_heights{{0., start_pt.z()}};
            const Eigen::Vector3d endpoint = nominal.getJuncPos(pieces);
            const double end_station = forward.dot(endpoint-start_pt);
            for (const auto& g : world_guide)
            {
              const double s = forward.dot(g-start_pt);
              if (g.allFinite() && s > .05 && s < end_station-.05)
                guide_heights.emplace_back(s, g.z());
            }
            guide_heights.emplace_back(end_station, endpoint.z());
            std::sort(guide_heights.begin(), guide_heights.end());
            const Eigen::MatrixXd queries = guide_seed.getInitConstraintPoints(getCpsNumPrePiece());
            ConstraintPoints geometry;
            geometry.resize_cp(queries.cols());
            geometry.points = queries;
            const double body_xy = .5 * std::hypot(mapless_body_x_, mapless_body_y_);
            int rows = 0, vertical = 0, fits = 0;
            for (int row = 1; row < queries.cols(); ++row)
            {
              const Eigen::Vector3d q = queries.col(row);
              const double station = forward.dot(q-start_pt);
              auto hi = std::upper_bound(guide_heights.begin(), guide_heights.end(), station,
                  [](double s, const std::pair<double, double>& a) { return s < a.first; });
              double z = q.z();
              if (hi != guide_heights.end() && hi != guide_heights.begin())
              {
                const auto lo = hi-1;
                z = lo->second + (hi->second-lo->second) *
                    ((station-lo->first) / std::max(.0001, hi->first-lo->first));
              }
              Eigen::Vector3d guide_side = q;
              guide_side.z() += std::max(-.40, std::min(.40, z-q.z()));
              const auto plane = df_plane_3d::fromObservedPatch(q, guide_side, guide_audit_request_points,
                  body_xy, .5 * mapless_body_z_, mapless_clearance_);
              if (!plane.valid) continue;
              geometry.direction[row].push_back(plane.normal);
              geometry.base_point[row].push_back(plane.base);
              ++rows;
              if (std::abs(plane.normal.z()) >= .15) ++vertical;
              if (plane.local_shape) ++fits;
            }
            learned_constraints = std::move(geometry);
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()-started).count();
            diag::log("T14",0,0,ms);
            ROS_INFO("DF_GEOMETRY_3D rows=%d vertical=%d fitted=%d input_points=%zu build_ms=%.3f",
                     rows, vertical, fits, guide_audit_request_points.size(), ms);
          }
