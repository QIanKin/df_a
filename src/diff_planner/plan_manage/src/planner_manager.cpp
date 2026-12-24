#include "sensor.hpp"
// bb45b788e6efa0f4a7952a1d5bf71293f36af212893e17419eb32e8d1f1c2df8
#include <optimizer/guide8_trace.hpp>
// dc8566bb0aaefd7550b4b5342ac2fb99d416fca04c62339b7dae8858dfa05469
#include "cache142.hpp"
// 4deb209581abcdd162588adf56ce68829e75b2626be03510a2c9153de1932ac1

#include <ros/ros.h>
#include "fast.hpp"
namespace {
struct Timer130{
 const char *tag;
 ros::WallTime start;
 explicit Timer130(const char *s):tag(s),start(ros::WallTime::now()){}
 ~Timer130(){ROS_DEBUG("DF_BENCH stage=%s ms=%.6f",tag,(ros::WallTime::now()-start).toSec()*1000.);}
};
}
#include <plan_manage/panoramic_ray_grid.hpp>
// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <thread>
#include <chrono>
#include "piece_plane_3d.hpp"
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <limits>
#include <set>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include "inference.hpp"
namespace diff_planner {
inline GuideModel& localDirect(){
  static GuideModel model([](){
    std::string path;
    if(!ros::NodeHandle("~").getParam("guide8_model",path) || path.empty())
      throw std::runtime_error("Missing ~guide8_model");
    return path;
  }(),ros::NodeHandle("~").param<bool>("guide8_accepted",false));
  return model;
}
}
#include <plan_manage/mapless_constraint_admission.hpp>
#include <plan_manage/mapless_activation_contract.hpp>
#include <plan_manage/trajectory_altitude.hpp>
#include "shared.hpp"
// 577558cd44f37a8bed50e647f44706d495116a0cda1f5ecea632ee3e18a74e97
#include <plan_manage/mapless_observation_freshness.hpp>
#include <plan_manage/observed_ring.hpp>
#include "visualization_msgs/Marker.h" // zx-todo

#include "extra.hpp"
#include <optimizer/guide8_track.hpp>

namespace p124 {
Eigen::Matrix3Xd refs;
Eigen::VectorXd weight;
}
namespace diff_planner {
using V=Eigen::Vector3d;
static int configure(ConstraintPoints& cp,const std::vector<V>& cloud,const std::vector<V>& guide,bool multi,bool track,double half_xy,double half_z,double clearance){
  using namespace p124;
  int n=cp.points.cols(),added=0;
  refs=cp.points;
  weight=Eigen::VectorXd::Zero(n);
  V start=cp.points.col(0),forward=cp.points.col(n-1)-start;
  forward.z()=0;
  forward.normalize();
  std::vector<V> route{start};
  for(const auto& g:guide) route.push_back(g);
  for(int i=1;i<n-1;i++){
    const V q=cp.points.col(i);
    const double station=forward.dot(q-start);
    for(size_t j=1;j<route.size();j++){
      double a=forward.dot(route[j-1]-start),b=forward.dot(route[j]-start);
      if(station<=a || station>b) continue;
      refs.col(i)=route[j-1]+(station-a)/(b-a)*(route[j]-route[j-1]);
      if(track) weight(i)=150.;
      break;
    }
    if(!multi) continue;
    // Seek separate visible patches. Keep the existing constraints even on disagreement.
    std::vector<V> local;
    for(const V& p:cloud) if((p-q).squaredNorm()<1.1*1.1) local.push_back(p);
    const size_t original=cp.direction[i].size();
    for(int attempt=0;attempt<6 && !local.empty() && cp.direction[i].size()<original+2;attempt++){
      V hit=*std::min_element(local.begin(),local.end(),[&](const V& a,const V& b){
        return (a-q).squaredNorm()<(b-q).squaredNorm();});
      // Use the frozen fitter on this patch, with an extended search radius.
      auto plane=df_plane_extra::fromObservedPatch(q,refs.col(i),local,half_xy,half_z,clearance);
      bool distinct=plane.valid;
      if(distinct) for(auto& normal:cp.direction[i]) if(normal.dot(plane.normal)>.90) distinct=false;
      if(distinct){
        cp.direction[i].push_back(plane.normal);
        cp.base_point[i].push_back(plane.base);
        ++added;
      }
      local.erase(std::remove_if(local.begin(),local.end(),[&](const V& p){
        return (p-hit).squaredNorm()<.30*.30;}),local.end());
    }
  }
  return added;
}




// Continuous conservative test for arbitrary orientation of a cuboid.
// Quintic minus its endpoint chord lies in the convex hull of the six
// Bernstein differences. Only the four interior differences are nonzero.
namespace sweep129 {
using V = Eigen::Vector3d;
struct Tube {
  V a,d;
  double error,dt;
  template<class Piece> Tube(const Piece& p,double lo,double hi) {
    const double h=hi-lo;dt=h;
    a=p.getPos(lo);
    const V b=p.getPos(hi);
    d=b-a;
    const V u=(p.getVel(lo)*h-d)/5.0, v=(d-p.getVel(hi)*h)/5.0;
    const V w=2*u+p.getAcc(lo)*(h*h/20.0), z=2*v+p.getAcc(hi)*(h*h/20.0);
    error=std::max({u.norm(),v.norm(),w.norm(),z.norm()})+1e-8;
    if(!a.allFinite() || !d.allFinite() || !u.allFinite() || !v.allFinite() ||
       !w.allFinite() || !z.allFinite()) error=INFINITY;
  }
  bool overlaps(const V& point,double radius) const {
    const double square=d.squaredNorm();
    const double t=square>0?std::min(1.,std::max(0.,(point-a).dot(d)/square)):0.;
    return (point-a-t*d).squaredNorm() <= (radius+error)*(radius+error);
  }
};
template<class Path,class Check>
bool clear(const Path& path,double first,double last,Check test){
  if(!std::isfinite(first)||!std::isfinite(last)||last<first||first<0)return false;
  double offset=0;
  for(int i=0;i<path.getPieceNum();++i){
    const auto &p=path[i];
    const double h=p.getDuration();
    if(!(h>0 && std::isfinite(h)))return false;
    const double lo=std::max(0.,first-offset), hi=std::min(h,last-offset);
    if(lo<=hi){
      const int n=std::max(1,int(std::ceil((hi-lo)/0.05)));
      for(int j=0;j<n;++j){
        const double a=lo+(hi-lo)*j/n, b=lo+(hi-lo)*(j+1)/n;
        const Tube tube(p,a,b);
        if(!std::isfinite(tube.error)||!test(tube,offset+a))return false;
      }
    }
    offset+=h;
    if(offset>=last)return true;
  }
  return offset+1e-8>=last && first<=offset;
}
}

namespace sweep129 {
struct Pose{
  double t;
  Eigen::Quaterniond q;
  double rate;
};
// For slow turns, bound the whole interpolated box over each overlap
// between the quintic chord interval and the verifier's orientation steps.
inline bool risk(const Tube& tube,double start,const V& hit,const V& half,double gap,
                 const std::vector<Pose>& poses){
  const double radius=half.norm();
  if(!tube.overlaps(hit,radius+gap))return false;
  const double end=start+tube.dt;
  if(poses.size()<2 || poses.front().t>start+1e-8 || poses.back().t<end-1e-8)return true;
  for(size_t i=1;i<poses.size();++i){
    const auto &a=poses[i-1],&b=poses[i];
    const double left=std::max(a.t,start),right=std::min(end,b.t);
    if(right<left)continue;
    const double u=tube.dt>0 ? ((left+right)*0.5-start)/tube.dt : 0.;
    const V delta=hit-(tube.a+u*tube.d);
    const double travel=tube.error+(tube.dt>0 ? tube.d.norm()*(right-left)/(2*tube.dt) : 0.);
    if(delta.norm()>radius+gap+travel)continue;
    const double rate=std::max(std::abs(a.rate),std::abs(b.rate));
    // At fast turns keep the arbitrary-orientation sphere. Else include
    // all orientations on the SLERP arc plus a 20ms rate-based phase allowance.
    if(rate>=1.5){
      const auto mid=a.q.slerp(0.5,b.q);
      const V local=mid.conjugate()*delta;
      const double dz=std::max(0.,std::abs(local.z())-half.z());
      const double dr=std::max(0.,local.head<2>().norm()-half.head<2>().norm());
      const double tilt=2*radius*std::sin(.25*a.q.angularDistance(b.q));
      if(std::hypot(dr,dz)<=gap+travel+tilt)return true;
      continue;
    }
    const auto mid=a.q.slerp(0.5,b.q);
    const double angle=a.q.angularDistance(b.q)*0.5+rate*0.02;
    const double turn=2*radius*std::sin(0.5*std::min(angle,3.141592653589793));
    const V local=mid.conjugate()*delta;
    if((local.cwiseAbs()-half).cwiseMax(0.).norm()<=gap+travel+turn)return true;
  }
  return false;
}
}

static bool guarded129(){
  static const std::string a=std::getenv("DF_P129")?std::getenv("DF_P129"):"original";
  if(a!="original" && a!="sweep")throw std::runtime_error("invalid P129 arm");
  return a=="sweep";
}
static thread_local unsigned depth130=0;
struct Outer130 {Outer130(){++depth130;} ~Outer130(){--depth130;}};
struct Pose129 {
  double t;
  Eigen::Vector3d p;
  Eigen::Quaterniond q;
};
static thread_local std::vector<Pose129>* capture129=nullptr;
static const std::string& arm128(){
  static const std::string a=std::getenv("DF_P128") ? std::getenv("DF_P128") : "joint";
  if(a!="control" && a!="budget" && a!="view" && a!="joint")
    throw std::runtime_error("invalid DF_P128");
  return a;
}
// Shared between synchronous fallback calls on this planner callback thread.
// Never emit heartbeats from a worker and never disable the execution watchdog.
static thread_local double started128=-1.0, returned128=-1.0;
static thread_local bool guard128=false;
struct Guard128 {
  bool saved;
  explicit Guard128(bool active):saved(guard128){guard128=active;}
  ~Guard128(){guard128=saved;}
};
struct Clock128 {
  bool enabled;
  ~Clock128(){ if(enabled) returned128=ros::WallTime::now().toSec(); }
};
static bool late128(){
  return started128>=0 && ros::WallTime::now().toSec()-started128>0.38;
}
static bool active128(){return arm128()=="view" || arm128()=="joint";}
static const std::string& p127_mode(){
  static const std::string mode = std::getenv("DF_P127") ? std::getenv("DF_P127") : "both";
  if(mode!="base" && mode!="rotate" && mode!="recover" && mode!="both")
    throw std::runtime_error("invalid DF_P127");
  return mode;
}
static bool p127_rotate(){
  static const bool enabled=p127_mode()=="rotate" || p127_mode()=="both";
  return enabled;
}
static bool p127_recover(){
  static const bool enabled=p127_mode()=="recover" || p127_mode()=="both";
  return enabled;
}
static char live_mode(){
  static const std::string mode=std::getenv("DF_P125") ? std::getenv("DF_P125") : "C";
  if(mode.size()!=1 || mode.find_first_not_of("ABCD")!=std::string::npos)
    throw std::runtime_error("invalid P125 variant");
  return mode[0];
}

  namespace
  {
    constexpr double kInitialPolynomialDurationS = 2.0;
    thread_local bool trace_faster_braking_preview = false;
    thread_local std::vector<Eigen::Vector3d> guide_audit_request_points;
    thread_local bool strict_resume_exit = false;
    thread_local bool below_route_gate = false;
    constexpr double kShortRecoveryDistanceM = 0.85;
    constexpr double kShortRecoverySpeedMps = 0.65;
    constexpr double kDeferredRouteLifetimeS = 4.0;

    // Isolated simulation ablation. The ordinary planner keeps its default.
    bool shortObservationEnabledInTrial()
    {
      const char *flag = std::getenv("DF_DISABLE_SHORT_OBSERVATION");
      return flag == nullptr || std::strcmp(flag, "1") != 0;
    }

    bool buildPathBrakingSeed(const poly_traj::Trajectory &path, double offset, double duration,
                              Eigen::Matrix3d &head, Eigen::Matrix3d &tail,
                              Eigen::Vector3d &middle)
    {
      if (offset + 0.60 * duration > path.getTotalDuration())
        return false;
      const Eigen::Vector3d velocity = path.getVel(offset);
      const double speed = velocity.norm();
      if (speed <= 0.10)
        return false;
      head << path.getPos(offset), velocity, path.getAcc(offset);
      tail.setZero();
      tail.col(0) = path.getPos(offset + 0.60 * duration);
      middle = path.getPos(offset + 0.38 * duration);
      return (tail.col(0) - head.col(0)).dot(velocity / speed) > 0.02;
    }

    bool staysBelowRouteCeiling(const poly_traj::Trajectory &traj, double from_t,
                                double center_ceiling)
    {
      return staysWithinCenterAltitude(traj, from_t, -std::numeric_limits<double>::infinity(), center_ceiling);
    }
  } // namespace

  void DiffPlannerManager::maplessRayCallback(const sensor_msgs::PointCloud2ConstPtr &msg)
  {
Timer130 timer130("ray_history");

    if (!msg || msg->header.stamp.isZero() || msg->width < 2 || msg->height < 2)
      return;
    ObservedRayFrame frame;
    frame.stamp=msg->header.stamp.toSec();
    frame.frame_id=msg->header.frame_id;
    if(!fast156::decode(*msg,frame)){
        ROS_WARN_THROTTLE(2.0,"P156 invalid or unsupported organized ray frame");
        return;
    }
    std::sort(frame.hits_by_x.begin(), frame.hits_by_x.end(),
        [](const ObservedRayFrame::Hit &a, const ObservedRayFrame::Hit &b) {
          return a.position.x() < b.position.x();
        });
    std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
    if (!mapless_ray_history_.empty() && frame.stamp <= mapless_ray_history_.back()->stamp)
      return;
    diag::log("ingest",msg->header.stamp.toNSec(),frame.hits_by_x.size());
    mapless_ray_history_.push_back(std::make_shared<const ObservedRayFrame>(std::move(frame)));
    const double newest_stamp = mapless_ray_history_.back()->stamp;
    // Keep enough organized scans for the configured TTL at normal simulator
    // rates; the age check below remains the primary bound.
    while (mapless_ray_history_.size() > 64 ||
           newest_stamp - mapless_ray_history_.front()->stamp > mapless_ray_history_max_age_)
      mapless_ray_history_.pop_front();
  }
  void DiffPlannerManager::maplessCommandCallback(const quadrotor_msgs::PositionCommandConstPtr &msg)
  {
Timer130 timer130("yaw_input");

    if (!msg || !std::isfinite(msg->yaw) || !std::isfinite(msg->yaw_dot)) return;
    std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
    if (msg->header.stamp.toSec() >= mapless_command_stamp_)
    {
      mapless_command_stamp_=msg->header.stamp.toSec();
      mapless_command_yaw_=msg->yaw;
      mapless_command_yaw_rate_=msg->yaw_dot;
    }
  }

  bool DiffPlannerManager::beginFiveFrameStartupReview(int trajectory_id, double now)
  {
    if (five_frame_review_id_ <= 0)
      return false;
    if (trajectory_id != five_frame_review_id_ || now > five_frame_review_deadline_)
    {
      ROS_INFO("DF_FIVE_REVIEW_EXPIRED old_id=%d active_id=%d",
               five_frame_review_id_, trajectory_id);
      five_frame_review_id_ = -1;
      return false;
    }
    std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
    std::size_t fresh = 0;
    for (auto it = neural_cloud_history_.rbegin(); it != neural_cloud_history_.rend(); ++it)
      if (it->stamp < now && now - it->stamp <= 1.0 && ++fresh == 5)
      {
        five_frame_review_id_ = -1;
        five_frame_review_active_ = true;
        return true;
      }
    return false;
  }

  double DiffPlannerManager::latestMaplessCloudStamp() const
  {
    std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
    return neural_cloud_history_.empty() ? 0.0 : neural_cloud_history_.back().stamp;
  }

  bool DiffPlannerManager::maplessTurnClearOfObservedReturns(const Eigen::Vector3d &center) const
  {
    if (!mapless_mode_ || !center.allFinite())
      return false;
    const double now = ros::Time::now().toSec();
    std::deque<std::shared_ptr<const ObservedRayFrame>> rays;
    {
      std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
      if (!neural_have_odom_ || mapless_ray_history_.empty() || neural_odom_frame_.empty() ||
          now < neural_odom_stamp_ || now - neural_odom_stamp_ > mapless_observation_max_age_ ||
          now < mapless_ray_history_.back()->stamp ||
          now - mapless_ray_history_.back()->stamp > mapless_observation_max_age_)
        return false;
      for (const auto &frame : mapless_ray_history_)
        if (frame->frame_id == neural_odom_frame_ && frame->stamp <= now &&
            now - frame->stamp <= mapless_ray_history_max_age_)
          rays.push_back(frame);
      if (rays.empty() || rays.back() != mapless_ray_history_.back())
        return false;
    }
    // The circumsphere bounds every yaw of the cuboid. Account for the
    // allowed hold drift before issuing an observation-only turn.
    const double clearance = 0.5 * Eigen::Vector3d(mapless_body_x_, mapless_body_y_, mapless_body_z_).norm() +
                             mapless_clearance_ + 0.05;
    bool usable_latest_scan = false;
    for (const auto &frame : rays)
      for (const auto &ray : frame->rays)
      {
        if (frame == rays.back() && (ray.state == 1 || (ray.state == 0 && mapless_no_return_is_free_)))
          usable_latest_scan = true;
        if (ray.state == 1 &&
            (Eigen::Vector3d(ray.endpoint[0], ray.endpoint[1], ray.endpoint[2]) - center).squaredNorm() <=
                clearance * clearance)
          return false;
      }
    return usable_latest_scan;
  }

  void DiffPlannerManager::markMaplessEmergencyHold()
  {
    if (mapless_mode_)
      mapless_emergency_hold_latched_ = true;
    mapless_ring_approach_active_ = false;
    mapless_braking_active_ = false;
    mapless_viewpoint_active_ = false;
    mapless_route_prefix_active_ = false;
    mapless_active_look_yaw_ = std::numeric_limits<double>::quiet_NaN();
  }

  bool DiffPlannerManager::maplessHasAlignedLookScan(double after_stamp) const
  {
    if (!std::isfinite(mapless_active_look_yaw_))
      return false;
    std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
    if (mapless_ray_history_.empty() || mapless_odom_history_.empty())
      return false;
    const double stamp = mapless_ray_history_.back()->stamp;
    const double age = ros::Time::now().toSec() - stamp;
    if (stamp <= after_stamp || age < 0.0 || age > mapless_observation_max_age_)
      return false;
    const auto pose = std::min_element(mapless_odom_history_.begin(), mapless_odom_history_.end(),
        [stamp](const ObservedPoseFrame &a, const ObservedPoseFrame &b) {
          return std::abs(a.stamp - stamp) < std::abs(b.stamp - stamp);
        });
    if (std::abs(pose->stamp - stamp) > 0.035 || pose->frame_id != mapless_ray_history_.back()->frame_id)
      return false;
    const auto &q = pose->pose;
    const double yaw = std::atan2(2.0 * (q[6] * q[5] + q[3] * q[4]),
                                  1.0 - 2.0 * (q[4] * q[4] + q[5] * q[5]));
    return std::abs(std::remainder(yaw - mapless_active_look_yaw_, 2.0 * M_PI)) <= 0.12;
  }

  void DiffPlannerManager::rememberMaplessBrakingProbe(const MaplessVerificationFailure &failure)
  {
    if (mapless_moving_look_trial_ && failure.outside_fov && failure.braking_probe && failure.ray_probe.allFinite())
    {
      mapless_pending_look_probe_ = failure.ray_probe;
      mapless_pending_look_stamp_ = ros::Time::now().toSec();
    }
  }

  const Eigen::Vector3d *DiffPlannerManager::recentMaplessBrakingProbe(bool observation_look_supported) const
  {
    const double age = ros::Time::now().toSec() - mapless_pending_look_stamp_;
    return mapless_moving_look_trial_ && !mapless_motion_aligned_yaw_ && observation_look_supported &&
        mapless_pending_look_stamp_ > 0.0 &&
        age >= 0.0 && age <= 2.0 ? &mapless_pending_look_probe_ : nullptr;
  }

  void DiffPlannerManager::deferMaplessRoute(const poly_traj::Trajectory &route, bool touch_goal)
  {
    const double now = ros::Time::now().toSec();
    const double age = now - mapless_deferred_route_stamp_;
    if (!mapless_route_reuse_trial_ || route.getPieceNum() <= 0 ||
        (mapless_deferred_route_stamp_ > 0.0 && age >= 0.0 && age <= kDeferredRouteLifetimeS))
      return;
    mapless_deferred_route_ = route;
    mapless_deferred_route_stamp_ = now;
    mapless_deferred_route_touch_goal_ = touch_goal;
    ROS_INFO("Mapless deferred the learned route pending fresh observation");
  }

  bool DiffPlannerManager::rebuildDeferredMaplessRoute(const Eigen::Matrix3d &head, const Eigen::Vector3d &target,
                                                     bool touch_goal, poly_traj::MinJerkOpt &result)
  {
    const double age = ros::Time::now().toSec() - mapless_deferred_route_stamp_;
    const auto &route = mapless_deferred_route_;
    if (mapless_deferred_route_stamp_ <= 0.0 || age < 0.0 || age > kDeferredRouteLifetimeS ||
        touch_goal != mapless_deferred_route_touch_goal_ || route.getPieceNum() <= 0)
    {
      mapless_deferred_route_stamp_ = 0.0;
      return false;
    }

    const int pieces = route.getPieceNum();
    const double duration = route.getTotalDuration();
    if (!std::isfinite(duration) || duration <= 0.0 ||
        (route.getJuncPos(pieces) - target).norm() > (touch_goal ? 1e-2 : 1.25))
    {
      ROS_INFO_THROTTLE(0.5, "Mapless deferred route discarded: local target changed");
      mapless_deferred_route_stamp_ = 0.0;
      return false;
    }

    // The observation move may have joined the old candidate a little ahead
    // of its start. Fit from the current switch state onto that same suffix.
    const int samples = static_cast<int>(std::min(128.0, std::ceil(duration / 0.05)));
    double join = 0.0;
    double distance_squared = (route.getPos(0.0) - head.col(0)).squaredNorm();
    for (int i = 1; i <= samples; ++i)
    {
      const double time = duration * i / samples;
      const double distance = (route.getPos(time) - head.col(0)).squaredNorm();
      if (distance < distance_squared)
      {
        distance_squared = distance;
        join = time;
      }
    }
    if (distance_squared > 0.85 * 0.85 || duration - join < 0.35)
    {
      ROS_INFO_THROTTLE(0.5, "Mapless deferred route discarded: no nearby suffix from the current state");
      mapless_deferred_route_stamp_ = 0.0;
      return false;
    }

    const Eigen::VectorXd old_times = route.getDurations();
    std::vector<double> knot_times{join};
    double knot_time = 0.0;
    for (int i = 0; i < pieces - 1; ++i)
    {
      knot_time += old_times(i);
      if (knot_time > join + 0.15 && knot_time < duration - 0.15)
        knot_times.push_back(knot_time);
    }
    if (knot_times.size() == 1)
      knot_times.push_back(join + 0.5 * (duration - join));
    knot_times.push_back(duration);

    const int count = static_cast<int>(knot_times.size()) - 1;
    Eigen::Matrix3d tail;
    tail << route.getJuncPos(pieces), route.getJuncVel(pieces), route.getJuncAcc(pieces);
    Eigen::MatrixXd internal(3, count - 1);
    Eigen::VectorXd times(count);
    for (int i = 0; i < count; ++i)
    {
      times(i) = knot_times[i + 1] - knot_times[i];
      if (i + 1 < count)
        internal.col(i) = route.getPos(knot_times[i + 1]);
    }
    times(0) = std::max(times(0), (route.getPos(knot_times[1]) - head.col(0)).norm() / (0.65 * pp_.max_vel_));
    for (double scale : {1.0, 1.25})
    {
      const Eigen::VectorXd scaled_times = times * scale;
      result.reset(head, tail, count);
      result.generate(internal, scaled_times);
      const auto refit = result.getTraj();
      if (!refit.checkMaxVelRate(pp_.max_vel_ + 1e-6) || !refit.checkMaxAccRate(pp_.max_acc_ + 1e-6))
        continue;
      // Do not silently cut across the saved bend when refitting its timing.
      double refit_start = 0.0;
      double largest_deviation = 0.0;
      for (int i = 0; i < count; ++i)
      {
        const double interval = knot_times[i + 1] - knot_times[i];
        for (double fraction : {0.25, 0.50, 0.75})
          largest_deviation = std::max(largest_deviation,
              (refit.getPos(refit_start + fraction * scaled_times(i)) -
               route.getPos(knot_times[i] + fraction * interval)).norm());
        refit_start += scaled_times(i);
      }
      if (largest_deviation <= 0.40)
        return true;
    }
    ROS_INFO_THROTTLE(0.5, "Mapless deferred route could not be refit within the same geometry and motion limits");
    return false;
  }

  void DiffPlannerManager::neuralCloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg)
  {
diag::log("T3",msg->header.stamp.toNSec());
Timer130 timer130("cloud_history");

    if (!msg || msg->header.stamp.isZero())
      return;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    try
    {
      pcl::fromROSMsg(*msg, cloud);
    }
    catch (const std::exception &error)
    {
      ROS_WARN_THROTTLE(2.0, "Neural input rejected: PointCloud2 decode failed: %s", error.what());
      return;
    }
    ObservedCloudFrame frame;
    frame.stamp = msg->header.stamp.toSec();
    frame.frame_id = msg->header.frame_id;
    frame.points.reserve(cloud.points.size());
    for (const pcl::PointXYZ &point : cloud.points)
    {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z))
        frame.points.push_back({point.x, point.y, point.z});
    }
    diag::log("T4",msg->header.stamp.toNSec(),frame.points.size());
    // Keep the full finite scan until the planning frame is known. The
    // training converter first rotates points into the plan-start yaw frame,
    // then casts to float32, sorts XYZ lexicographically and caps at 512.
    // Capping here in world coordinates changes which points reach the model.
    std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
    if (!neural_cloud_history_.empty() && frame.stamp <= neural_cloud_history_.back().stamp)
      return;
    neural_cloud_history_.push_back(std::move(frame));
    diag::log("T5",msg->header.stamp.toNSec());
    while (neural_cloud_history_.size() > 32)
      neural_cloud_history_.pop_front();
  }

  void DiffPlannerManager::neuralOdomCallback(const nav_msgs::OdometryConstPtr &msg)
  {
Timer130 timer130("odom_input");

    if (!msg || msg->header.stamp.isZero())
      return;
    const auto &q = msg->pose.pose.orientation;
    const double quaternion_norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!std::isfinite(quaternion_norm) || quaternion_norm < 1e-8)
    {
      ROS_WARN_THROTTLE(2.0, "Neural input rejected: odometry quaternion is invalid");
      return;
    }
    const double x = q.x / quaternion_norm, y = q.y / quaternion_norm;
    const double z = q.z / quaternion_norm, w = q.w / quaternion_norm;
    const double sin_yaw = 2.0 * (w * z + x * y);
    const double cos_yaw = 1.0 - 2.0 * (y * y + z * z);
    // DF-A's simulator (poscmd_2_odom) and the original FSM use this
    // particular odometry topic's linear velocity directly in world axes.
    // It leaves child_frame_id empty, so blindly applying the body rotation
    // produces a wrong velocity during yaw or tilt. Other odometry sources
    // must be adapted to this world-frame contract before mapless use.
    const auto &linear = msg->twist.twist.linear;
    const Eigen::Vector3d velocity_world(linear.x, linear.y, linear.z);
    if (!velocity_world.allFinite())
      return;
    std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
    const double stamp = msg->header.stamp.toSec();
    const auto &position = msg->pose.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z))
      return;
    neural_odom_yaw_ = std::atan2(sin_yaw, cos_yaw);
    neural_odom_stamp_ = stamp;
    neural_odom_frame_ = msg->header.frame_id;
    neural_have_odom_ = true;
    ObservedPoseFrame odom_frame;
    odom_frame.stamp = stamp;
    odom_frame.frame_id = msg->header.frame_id;
    odom_frame.pose = {position.x, position.y, position.z, x, y, z, w};
    odom_frame.linear_velocity_world = {velocity_world.x(), velocity_world.y(), velocity_world.z()};
    odom_frame.has_linear_velocity = velocity_world.allFinite();
    if (!odom_frame.has_linear_velocity)
      return;
    if (mapless_odom_history_.empty() || stamp > mapless_odom_history_.back().stamp)
    {
      mapless_odom_history_.push_back(std::move(odom_frame));
      while (mapless_odom_history_.size() > 128)
        mapless_odom_history_.pop_front();
    }
  }

  DiffPlannerManager::NeuralConstraintStatus DiffPlannerManager::buildNeuralConstraints(
      const poly_traj::Trajectory &initial, const Eigen::MatrixXd &constraint_points,
      const Eigen::Vector3d &origin, ConstraintPoints &constraints,
      std::vector<ConstraintPoints> &alternate_constraints,
      std::vector<Eigen::Vector3d> &world_guide,
      const double plan_stamp_sec, const bool touch_goal, const double inference_deadline_sec,
      const bool cache_enabled, bool &guide_reused)
  {
    guide_reused = false;
    alternate_constraints.clear();
    world_guide.clear();
    guide_audit_request_points.clear();
    const char *audit_env = std::getenv("DF_GUIDE_AUDIT_MIN_CALL");
    const char *plane_trial = "geometry3d";
    const char *column_mode = std::getenv("DF_COLUMN_GUIDE");
    const bool audit_request = (column_mode && std::strcmp(column_mode, "entry") == 0) || (audit_env && std::atoi(audit_env) > 0) ||
        (plane_trial && (std::strcmp(plane_trial, "geometry") == 0 || std::strcmp(plane_trial, "geometry3d") == 0));
    constexpr double kMaxNetworkRequestSec = 0.12;
    if (ros::Time::now().toSec() >= inference_deadline_sec)
      return NeuralConstraintStatus::INFERENCE_ERROR;
    constexpr int kQueries = 64, kFrames = 5, kPoints = 512, kPlanes = 8;
    const int query_count = static_cast<int>(constraint_points.cols());
    const int pieces = initial.getPieceNum();
    const int points_per_piece = ploy_traj_opt_->get_cps_num_prePiece_();
    if (query_count < 2 || query_count > kQueries || pieces < 1 || points_per_piece < 1 ||
        query_count != pieces * points_per_piece + 1 || constraint_points.rows() != 3 ||
        !constraint_points.allFinite() || !origin.allFinite())
    {
      ROS_ERROR("Neural constraints reject incompatible initial MINCO/query layout: queries=%d pieces=%d K=%d",
                query_count, pieces, points_per_piece);
      return NeuralConstraintStatus::INFERENCE_ERROR;
    }

    double yaw = 0.0;
    double odom_stamp = 0.0;
    std::string odom_frame;
    std::vector<ObservedCloudFrame> frames;
    {
      std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
      if (!neural_have_odom_)
        return NeuralConstraintStatus::INFERENCE_ERROR;
      // A dedicated sensor thread may already have delivered odometry newer
      // than this plan's timestamp. Select a causal sample, as for clouds,
      // rather than treating this ordinary race as an invalid future input.
      for(auto it=mapless_odom_history_.rbegin();it!=mapless_odom_history_.rend();++it)
      {
        if(it->stamp>plan_stamp_sec)continue;
        odom_stamp=it->stamp;odom_frame=it->frame_id;
        const auto &q=it->pose;
        yaw=std::atan2(2.*(q[6]*q[5]+q[3]*q[4]),1.-2.*(q[4]*q[4]+q[5]*q[5]));
        break;
      }
      for (auto it = neural_cloud_history_.rbegin(); it != neural_cloud_history_.rend() && frames.size() < kFrames; ++it)
      {
        const double age = plan_stamp_sec - it->stamp;
        if (age > 0.0 && age <= 1.0)
          frames.push_back(*it);
      }
    }
    diag::ctx().net=diag::id();
    for(auto& frame:frames) diag::log("T6",llround(frame.stamp*1e6));
    diag::log("T7");
    const double odom_age = plan_stamp_sec - odom_stamp;
    const char *first_frame = std::getenv("DF_TRIAL_FIRST_FRAME");
    const char *startup_recheck = std::getenv("DF_STARTUP_PARTIAL_RECHECK");
    const double startup_age = plan_stamp_sec - traj_.local_traj.start_time;
    const bool allow_partial_recheck = startup_recheck && std::strcmp(startup_recheck, "1") == 0 &&
        startup_trajectory_published_ && traj_.local_traj.traj_id == 1 &&
        startup_age >= 0.0 && startup_age < 0.45;
    const std::size_t minimum_frames = first_frame && std::strcmp(first_frame, "1") == 0 &&
        !startup_trajectory_published_ ? 1 : (allow_partial_recheck ? 2 : kFrames);
    if (allow_partial_recheck && frames.size() >= minimum_frames && frames.size() < kFrames)
      ROS_INFO("DF_STARTUP_PARTIAL_RECHECK frames=%zu age_s=%.3f", frames.size(), startup_age);
    if (odom_age < 0.0 || odom_age > 0.2 || frames.size() < minimum_frames)
    {
      ROS_WARN_THROTTLE(1.0, "Neural input unavailable: odom age %.3fs, causal cloud frames %zu/5",
                        odom_age, frames.size());
      return NeuralConstraintStatus::INFERENCE_ERROR;
    }
    auto normalized_frame = [](std::string frame) {
      while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
      return frame;
    };
    for (const auto &frame : frames)
    {
      if (normalized_frame(frame.frame_id) != normalized_frame(odom_frame) || frame.frame_id.empty())
      {
        ROS_WARN_THROTTLE(1.0, "Neural input rejected: cloud frame '%s' differs from odometry frame '%s'",
                          frame.frame_id.c_str(), odom_frame.c_str());
        return NeuralConstraintStatus::INFERENCE_ERROR;
      }
    }

    LearnedConstraintRequest request;
    const double cosine = std::cos(yaw), sine = std::sin(yaw);
    const double total_duration = initial.getTotalDuration();
    int query = 0;
    double piece_start = 0.0;
    for (int piece_index = 0; piece_index < pieces; ++piece_index)
    {
      const auto &piece = initial[piece_index];
      const double duration = piece.getDuration();
      for (int j = 0; j <= points_per_piece; ++j)
      {
        if (j == points_per_piece && piece_index + 1 < pieces)
          continue;
        if (query >= query_count)
          return NeuralConstraintStatus::INFERENCE_ERROR;
        const double local_time = duration * static_cast<double>(j) / points_per_piece;
        const Eigen::Vector3d p = piece.getPos(local_time) - origin;
        const Eigen::Vector3d v = piece.getVel(local_time);
        const Eigen::Vector3d a = piece.getAcc(local_time);
        const std::size_t base = static_cast<std::size_t>(query) * 10;
        request.trajectory[base + 0] = static_cast<float>(cosine * p.x() + sine * p.y());
        request.trajectory[base + 1] = static_cast<float>(-sine * p.x() + cosine * p.y());
        request.trajectory[base + 2] = static_cast<float>(p.z());
        request.trajectory[base + 3] = static_cast<float>(cosine * v.x() + sine * v.y());
        request.trajectory[base + 4] = static_cast<float>(-sine * v.x() + cosine * v.y());
        request.trajectory[base + 5] = static_cast<float>(v.z());
        request.trajectory[base + 6] = static_cast<float>(cosine * a.x() + sine * a.y());
        request.trajectory[base + 7] = static_cast<float>(-sine * a.x() + cosine * a.y());
        request.trajectory[base + 8] = static_cast<float>(a.z());
        request.trajectory[base + 9] = static_cast<float>((piece_start + local_time) / total_duration);
        request.trajectory_mask[query] = 1;
        ++query;
      }
      piece_start += duration;
    }
    if (query != query_count)
      return NeuralConstraintStatus::INFERENCE_ERROR;

    ROS_INFO("DF_FIRST_FRAME_REQUEST frames=%zu/%d minimum=%zu", frames.size(), kFrames, minimum_frames);
    for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index)
    {
      const auto &frame = frames[frame_index];
      request.history_mask[frame_index] = 1;
      request.history_age[frame_index] = static_cast<float>(plan_stamp_sec - frame.stamp);
      std::vector<std::array<float, 3>> local_points;
      local_points.reserve(frame.points.size());
      for (const auto &world : frame.points)
      {
        const double dx = world[0] - origin.x(), dy = world[1] - origin.y();
        local_points.push_back({static_cast<float>(cosine * dx + sine * dy),
                                static_cast<float>(-sine * dx + cosine * dy),
                                static_cast<float>(world[2] - origin.z())});
      }
      double vx=request.trajectory[3],vy=request.trajectory[4];
      if(std::hypot(vx,vy)<.15){
        vx=request.trajectory[(query_count-1)*10]-request.trajectory[0];
        vy=request.trajectory[(query_count-1)*10+1]-request.trajectory[1];
      }
      fast156::cap(local_points,vx,vy,p142::config().adaptive());
      const auto& capped_points=local_points;
      for (std::size_t point_index = 0; point_index < capped_points.size(); ++point_index)
      {
        const auto &local = capped_points[point_index];
        const std::size_t target = static_cast<std::size_t>(frame_index) * kPoints + point_index;
        request.points[3 * target + 0] = local[0];
        request.points[3 * target + 1] = local[1];
        request.points[3 * target + 2] = local[2];
        request.point_mask[target] = 1;
        if (audit_request)
          guide_audit_request_points.emplace_back(origin.x() + cosine * local[0] - sine * local[1],
                                                  origin.y() + sine * local[0] + cosine * local[1],
                                                  origin.z() + local[2]);
      }
    }

    if (cache_enabled && cached_world_guide_.size() == 8)
    {
      const double age = plan_stamp_sec - cached_guide_stamp_;
      const Eigen::Vector3d target = constraint_points.col(query_count - 1);
      Eigen::Vector3d forward = target - origin;
      forward.z() = 0.0;
      const double remaining = forward.norm();
      if (remaining > 0.75)
        forward /= remaining;
      const auto ahead = [&](const Eigen::Vector3d &point) {
        return forward.dot(point - origin) > 0.25;
      };
      if (age >= 0.0 && age < 0.75 && cached_guide_touch_goal_ == touch_goal &&
          (target - cached_guide_target_).norm() < (touch_goal ? 0.05 : 1.0) &&
          (origin - cached_guide_origin_).norm() < 0.85 && remaining > 0.75 &&
          std::count_if(cached_world_guide_.begin(), cached_world_guide_.end(), ahead) >= 3 &&
          forward.dot(cached_world_guide_.back() - origin) >= 0.75)
      {
        constraints.resize_cp(query_count);
        constraints.points = constraint_points;
        world_guide = cached_world_guide_;
        guide_reused = true;
        ROS_INFO("DF_GUIDE_CACHE_HIT age_s=%.3f input_points=%zu", age, guide_audit_request_points.size());
        return NeuralConstraintStatus::GUIDE_ONLY;
      }
      cached_world_guide_.clear();
    }

    diag::log("pack");
    LearnedConstraintResponse prediction;
    const ros::WallTime inference_start = ros::WallTime::now();
    const double network_budget_sec = std::min(kMaxNetworkRequestSec,
        inference_deadline_sec - ros::Time::now().toSec());
    if (network_budget_sec <= 0.0 ||
        !inferDirect(localDirect(),request,prediction,network_budget_sec,
          p164::Frame{plan_stamp_sec,traj_.global_traj.global_start_time,origin.x(),origin.y(),origin.z(),yaw,normalized_frame(odom_frame)}))
    {
      ROS_WARN_THROTTLE(1.0, "Guide8 local inference unavailable (budget %.1fms)",
                        std::max(0.0, network_budget_sec) * 1000.0);
      return NeuralConstraintStatus::INFERENCE_ERROR;
    }
    const double inference_ms = (ros::WallTime::now() - inference_start).toSec() * 1000.0;
    diag::log("T13");
    ++neural_inference_calls_;
    last_successful_cloud_frames_ = frames.size();
    const char *path_trace = std::getenv("DF_HANDOFF_TRACE");
    if (path_trace && std::strcmp(path_trace, "1") == 0 && prediction.route_guidance)
    {
      std::ostringstream line;
      line << std::fixed << std::setprecision(3);
      for (std::size_t i = 0; i < prediction.guide.size(); i += 3)
      {
        const double x = prediction.guide[i], y = prediction.guide[i + 1], z = prediction.guide[i + 2];
        line << " " << origin.x() + cosine*x - sine*y << ","
             << origin.y() + sine*x + cosine*y << "," << origin.z() + z;
      }
      ROS_INFO("DF_HANDOFF_GUIDE call=%llu score=%.3f points=%s",
          static_cast<unsigned long long>(neural_inference_calls_), prediction.route_probability, line.str().c_str());
    }

    const auto decode_route = [&](const LearnedConstraintRoute &prediction, ConstraintPoints &constraints) {
      constraints.resize_cp(query_count);
      constraints.points = constraint_points;
      const bool accepts_plane_sets = prediction.guidance_planes_v5 || prediction.route_guidance;
      if (prediction.route_guidance)
      {
        // The route score gates the group. Individual plane scores gate its
        // members below. Neither score classifies free space.
        const bool propose_group = prediction.route_probability >= neural_state_threshold_;
        ROS_INFO("Route pilot: group_probability=%.3f threshold=%.3f proposed=%s inference=%.2fms",
                 prediction.route_probability, neural_state_threshold_, propose_group ? "yes" : "no", inference_ms);
        below_route_gate = !propose_group;
        if (!propose_group)
          return NeuralConstraintStatus::NO_PROPOSAL;
      }
      int predicted_queries = 0, predicted_planes = 0;
      int ignored_tail_planes = 0;
      const int active_query_end = ConstraintPoints::two_thirds_id(constraints.points, touch_goal);
      int clear_queries = 0, unknown_queries = 0;
      int argmax_unknown_queries = 0, argmax_clear_queries = 0, argmax_constraint_queries = 0;
      int state_confidence_rejections = 0, slot_confidence_rejections = 0;
      double constraint_probability_sum = 0.0;
      float state_probability_max[3] = {0.0f, 0.0f, 0.0f};
      float slot_probability_max = 0.0f;
      double first_unknown_time_sec = -1.0;
      for (int q = 0; q < query_count; ++q)
      {
        const float unknown_probability = prediction.state_probability[3 * q + 0];
        const float clear_probability = prediction.state_probability[3 * q + 1];
        const float constraint_probability = prediction.state_probability[3 * q + 2];
        const float probability_sum = unknown_probability + clear_probability + constraint_probability;
        if (!std::isfinite(probability_sum) || unknown_probability < 0.0f || clear_probability < 0.0f ||
            constraint_probability < 0.0f || std::abs(probability_sum - 1.0f) > 1e-3f)
          return NeuralConstraintStatus::INFERENCE_ERROR;
        constraint_probability_sum += constraint_probability;
        state_probability_max[0] = std::max(state_probability_max[0], unknown_probability);
        state_probability_max[1] = std::max(state_probability_max[1], clear_probability);
        state_probability_max[2] = std::max(state_probability_max[2], constraint_probability);
        // The first query is the fixed initial state; MOCHA deliberately adds no
        // obstacle cost there, so it cannot make the whole request abstain.
        if (q == 0)
          continue;
        if (accepts_plane_sets && q > active_query_end)
        {
          // Keep the learned proposal range used by the pilot labels. Geometric
          // constraints in mapless MOCHA can still act farther along the path.
          for (int slot = 0; slot < kPlanes; ++slot)
          {
            const float logit = prediction.slot_logits[q * kPlanes + slot];
            const float probability = logit >= 0.f ? 1.f/(1.f+std::exp(-logit))
                                                  : std::exp(logit)/(1.f+std::exp(logit));
            if (probability >= neural_slot_threshold_) ++ignored_tail_planes;
          }
          continue;
        }
        int best_slot = -1;
        float best_slot_probability = -1.0f;
        for (int slot = 0; slot < kPlanes; ++slot)
        {
          const float logit = prediction.slot_logits[static_cast<std::size_t>(q) * kPlanes + slot];
          if (!std::isfinite(logit))
            return NeuralConstraintStatus::INFERENCE_ERROR;
          const float probability = logit >= 0.0f ? 1.0f / (1.0f + std::exp(-logit))
                                                 : std::exp(logit) / (1.0f + std::exp(logit));
          slot_probability_max = std::max(slot_probability_max, probability);
          if (probability > best_slot_probability)
          {
            best_slot_probability = probability;
            best_slot = slot;
          }
        }
        const float state_probabilities[3] = {unknown_probability, clear_probability, constraint_probability};
        const int selected_state = static_cast<int>(std::max_element(
            state_probabilities, state_probabilities + 3) - state_probabilities);
        const float state_confidence = state_probabilities[selected_state];
        if (selected_state == 0)
          ++argmax_unknown_queries;
        else if (selected_state == 1)
          ++argmax_clear_queries;
        else
          ++argmax_constraint_queries;
        if (!prediction.route_guidance && (selected_state == 0 || state_confidence < neural_state_threshold_))
        {
          if (state_confidence < neural_state_threshold_)
            ++state_confidence_rejections;
          if (first_unknown_time_sec < 0.0)
            first_unknown_time_sec = static_cast<double>(request.trajectory[static_cast<std::size_t>(q) * 10 + 9]) * total_duration;
          ++unknown_queries;
          continue;
        }
        if (!prediction.route_guidance && selected_state == 1)
        {
          ++clear_queries;
          continue;
        }
        // Legacy schema-3/4 heads were trained with one positive per query.
        // DFO5 and DFO6 can supply several planes at a query.
        if (best_slot < 0 || best_slot_probability < neural_slot_threshold_)
        {
          ++slot_confidence_rejections;
          if (first_unknown_time_sec < 0.0)
            first_unknown_time_sec = static_cast<double>(request.trajectory[static_cast<std::size_t>(q) * 10 + 9]) * total_duration;
          ++unknown_queries;
          continue;
        }
        const int planes_before_query = predicted_planes;
        for (int selected = 0; selected < kPlanes; ++selected)
        {
          const float slot_logit = prediction.slot_logits[static_cast<std::size_t>(q) * kPlanes + selected];
          const float slot_probability = slot_logit >= 0.0f ? 1.0f / (1.0f + std::exp(-slot_logit))
                                                          : std::exp(slot_logit) / (1.0f + std::exp(slot_logit));
          if ((!accepts_plane_sets && selected != best_slot) ||
              slot_probability < neural_slot_threshold_)
            continue;
          const std::size_t plane = (static_cast<std::size_t>(q) * kPlanes + selected);
          const std::size_t vector = 3 * plane;
          Eigen::Vector3d normal_local(prediction.direction[vector], prediction.direction[vector + 1],
                                       prediction.direction[vector + 2]);
          const double norm = normal_local.norm();
          if (!normal_local.allFinite() || !std::isfinite(norm) || norm < 1e-6)
            return NeuralConstraintStatus::INFERENCE_ERROR;
          normal_local /= norm;
          const Eigen::Vector3d anchor_local(prediction.anchor[vector], prediction.anchor[vector + 1],
                                             prediction.anchor[vector + 2]);
          if (!anchor_local.allFinite())
            return NeuralConstraintStatus::INFERENCE_ERROR;
          const Eigen::Vector3d normal_world(cosine * normal_local.x() - sine * normal_local.y(),
                                             sine * normal_local.x() + cosine * normal_local.y(),
                                             normal_local.z());
          const Eigen::Vector3d anchor_world(origin.x() + cosine * anchor_local.x() - sine * anchor_local.y(),
                                             origin.y() + sine * anchor_local.x() + cosine * anchor_local.y(),
                                             origin.z() + anchor_local.z());
          // Suppress unsupported long-range attraction; this is NOT free-space admission.
          // Only full-resolution latest causal returns are used; safety gates still run.
          if(mapless_filter_distant_planes_ && !frames.empty())
          {
            const double radius=0.5*std::sqrt(mapless_body_x_*mapless_body_x_+mapless_body_y_*mapless_body_y_+mapless_body_z_*mapless_body_z_)+mapless_clearance_+0.15;
            bool nearby=false;
            for(const auto &raw:frames.front().points)
              if((Eigen::Vector3d(raw[0],raw[1],raw[2])-constraint_points.col(q)).squaredNorm()<=radius*radius)
              {nearby=true;break;}
            if(!nearby)continue;
          }
          constraints.direction[q].push_back(normal_world);
          constraints.base_point[q].push_back(anchor_world);
          ++predicted_planes;
        }
        if(predicted_planes>planes_before_query) ++predicted_queries;
        else ++unknown_queries;
      }
      if (accepts_plane_sets && ignored_tail_planes > 0)
        ROS_INFO("Ignored %d tail planes outside the learned proposal range 1..%d",
                 ignored_tail_planes, active_query_end);
      ROS_INFO("%s network call %llu: queries=%d state_argmax[unknown/clear/constraint]=%d/%d/%d admitted[clear/unknown/constraint]=%d/%d/%d low_conf[state/slot]=%d/%d planes=%d first_unknown_t=%.3fs pmax[unknown/clear/constraint]=%.3f/%.3f/%.3f pconstraint_mean=%.3f slot_p_max=%.3f inference=%.2fms; mapless mode relies on the separate sensor gate",
               prediction.route_guidance ? "One-route pilot" : (prediction.guidance_planes_v5 ? "V5 guidance" : "Schema-3/4"),
               static_cast<unsigned long long>(neural_inference_calls_), query_count,
               argmax_unknown_queries, argmax_clear_queries, argmax_constraint_queries,
               clear_queries, unknown_queries, predicted_queries, state_confidence_rejections,
               slot_confidence_rejections, predicted_planes, first_unknown_time_sec,
               state_probability_max[0], state_probability_max[1], state_probability_max[2],
               constraint_probability_sum / std::max(1, query_count), slot_probability_max, inference_ms);
      // Partial plane proposals may guide MINCO, but do not certify unknown
      // queries. The candidate is still rejected unless the separate current
      // sensor gate verifies its actionable execution horizon.
      const auto admission = aggregateMaplessConstraintAdmission(
          unknown_queries, clear_queries, predicted_queries, predicted_planes);
      if (admission == MaplessConstraintAdmission::CONSTRAINTS)
        return NeuralConstraintStatus::CONSTRAINTS;
      if (admission == MaplessConstraintAdmission::CLEAR)
        return NeuralConstraintStatus::CLEAR;
      if (admission == MaplessConstraintAdmission::NO_PROPOSAL)
        return NeuralConstraintStatus::NO_PROPOSAL;
      return NeuralConstraintStatus::INFERENCE_ERROR;
    };

    const char *guide_only_env = "1";
    if (plane_trial && (std::strcmp(plane_trial, "geometry") == 0 || std::strcmp(plane_trial, "geometry3d") == 0) &&
        guide_only_env && std::strcmp(guide_only_env, "1") == 0)
    {
      constraints.resize_cp(query_count);
      constraints.points = constraint_points;
      if (!prediction.route_guidance || !std::isfinite(prediction.route_probability) ||
          prediction.guide.size() != 24 ||
          !std::all_of(prediction.guide.begin(), prediction.guide.end(),
                       [](const float value) { return std::isfinite(value); }))
        return NeuralConstraintStatus::INFERENCE_ERROR;
      if (prediction.route_probability < neural_state_threshold_)
        return NeuralConstraintStatus::NO_PROPOSAL;
      for (std::size_t i = 0; i < prediction.guide.size(); i += 3)
      {
        const double x = prediction.guide[i], y = prediction.guide[i + 1], z = prediction.guide[i + 2];
        world_guide.emplace_back(origin.x() + cosine*x - sine*y,
                                 origin.y() + sine*x + cosine*y, origin.z() + z);
      }
      if(diag::deep()){
        std::ostringstream ss;ss<<std::setprecision(10);
        for(auto& x:world_guide)ss<<x.x()<<","<<x.y()<<","<<x.z()<<",";
        diag::log("guide",0,0,0,ss.str());
      }
      ROS_INFO("DF_GUIDES_ONLY_ACCEPT score=%.3f points=%zu", prediction.route_probability, world_guide.size());
      return NeuralConstraintStatus::GUIDE_ONLY;
    }

    auto status = decode_route(prediction, constraints);
    if (status == NeuralConstraintStatus::CONSTRAINTS && prediction.route_guidance)
    {
      for (std::size_t i = 0; i < prediction.guide.size(); i += 3)
      {
        const double x = prediction.guide[i], y = prediction.guide[i+1], z = prediction.guide[i+2];
        world_guide.emplace_back(origin.x() + cosine*x - sine*y,
                                 origin.y() + sine*x + cosine*y, origin.z() + z);
      }
    }
    for (const auto &route : prediction.alternate_routes)
    {
      if (ros::Time::now().toSec() >= inference_deadline_sec)
        break;
      ConstraintPoints proposal;
      if (decode_route(route, proposal) != NeuralConstraintStatus::CONSTRAINTS)
        continue;
      if (status != NeuralConstraintStatus::CONSTRAINTS)
      {
        constraints = std::move(proposal);
        status = NeuralConstraintStatus::CONSTRAINTS;
      }
      else
        alternate_constraints.push_back(std::move(proposal));
    }
    if (!prediction.alternate_routes.empty())
      ROS_INFO_THROTTLE(0.5, "Flow route proposals: received=%zu with_planes=%zu",
                        prediction.alternate_routes.size() + 1,
                        alternate_constraints.size() + (status == NeuralConstraintStatus::CONSTRAINTS));
    return status;
  }

  thread_local const DiffPlannerManager::OpeningVerificationSnapshot *
      DiffPlannerManager::opening_verification_snapshot_ = nullptr;

  bool DiffPlannerManager::verifyMaplessTrajectory(const poly_traj::Trajectory &trajectory,
                                                    const double start_time,
                                                    const double from_t,
                                                    const double prefix_horizon,
                                                    const bool check_initial_state,
                                                    bool *observed_obstacle,
                                                    MaplessCollisionWitness *collision_witness,
                                                    const bool require_full_observation,
                                                    MaplessVerificationFailure *failure,
                                                    MaplessVerificationTrace *trace,
                                                    const bool check_braking_through_prefix,
                                                    const bool check_known_hits_to_end,
                                                    const double braking_preview_s,
                                                    double look_yaw,
                                                    MaplessBrakingPreview *braking_preview,
                                                    const bool preparing_candidate,
                                                    double shared_observation_time) const
  {
diag::Span check132("check","checked");
Timer130 timer130(depth130?"verify_nested":"verify_external");

    if (observed_obstacle)
      *observed_obstacle = false;
    if (collision_witness)
      *collision_witness = MaplessCollisionWitness{};
    if (failure)
      *failure = MaplessVerificationFailure{};
    if (braking_preview)
      *braking_preview = MaplessBrakingPreview{};
    if (!mapless_mode_)
      return true;
    const bool active_trajectory = &trajectory == &traj_.local_traj.traj;
    if (active_trajectory)
      look_yaw = mapless_active_look_yaw_;
    double sample_time = from_t;
    double checked_through = -1.0;
    const auto record_first_failure = [&](const char *reason, double time) {
      if (failure && !failure->reason)
        *failure = {reason, time, checked_through};
    };
    const auto reject = [&](const char *reason) {
      diag::log("reject",check132.i,0,sample_time,reason);
      record_first_failure(reason, sample_time);
      ROS_WARN_THROTTLE(1.0, "Mapless point-cloud gate rejected: %s", reason);
      return false;
    };
    const auto reject_obstacle = [&](const char *reason) {
      if (observed_obstacle)
        *observed_obstacle = true;
      return reject(reason);
    };
    const auto reject_stale = [&](const char *reason) {
      if (failure && !failure->reason)
      {
        record_first_failure(reason, sample_time);
        failure->incomplete_observation = true;
      }
      return reject(reason);
    };

    struct RaySnapshot
    {
      double stamp{0.0};
      double odom_stamp{0.0};
      std::string frame_id;
      std::uint32_t width{0}, height{0};
      Eigen::Vector3d sensor_position{Eigen::Vector3d::Zero()};
      Eigen::Quaterniond camera_orientation{Eigen::Quaterniond::Identity()};
      std::shared_ptr<const ObservedRayFrame> observation;
    };
    const auto *frozen = opening_verification_snapshot_;
    const double now = frozen ? frozen->now : ros::Time::now().toSec();
    // For an active trajectory, start_time is its original activation time.
    // Use the current verification time so scans received while it is running
    // can refresh the checked prefix. For a future handoff, still require the
    // selected scan to remain fresh at that handoff time.
    const double observation_reference_time = shared_observation_time >= 0.0
        ? shared_observation_time : (preparing_candidate ? now : std::max(now, start_time));
    const ros::WallTime verification_start = ros::WallTime::now();
    double latest_ray_stamp = 0.0;
    double odom_stamp = 0.0, synchronized_odom_stamp = 0.0;
    double command_stamp = 0.0, command_yaw = 0.0, command_rate = 0.0;
    Eigen::Vector3d odom_position, odom_velocity;
    Eigen::Quaterniond odom_orientation;
    std::string odom_frame;
    std::vector<RaySnapshot> ray_snapshots;
    ray_snapshots.reserve(20);
    const char *adaptive_flag = std::getenv("DF_ADAPTIVE_HISTORY");
    const bool adaptive_history = adaptive_flag && std::strcmp(adaptive_flag, "1") == 0;
    constexpr double recent_history_s = 0.65;
    constexpr std::size_t max_older_snapshots = 3;
    constexpr double orientation_similarity = 0.9914448614;  // cos(15 deg / 2)
    std::size_t older_snapshots = 0;
    {
      std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
      const auto &ray_history = frozen ? frozen->rays : mapless_ray_history_;
      const auto &odom_history = frozen ? frozen->odometry : mapless_odom_history_;
      const double snapshot_command_stamp = frozen ? frozen->command_stamp : mapless_command_stamp_;
      const double snapshot_command_yaw = frozen ? frozen->command_yaw : mapless_command_yaw_;
      const double snapshot_command_rate = frozen ? frozen->command_rate : mapless_command_yaw_rate_;
      const bool have_odometry = frozen ? frozen->have_odometry : neural_have_odom_;
      if (trace)
      {
        *trace = MaplessVerificationTrace{};
        trace->now = now;
        trace->start_time = start_time;
        trace->command_stamp = snapshot_command_stamp;
        trace->command_yaw = snapshot_command_yaw;
        trace->command_rate = snapshot_command_rate;
        trace->emergency_hold = mapless_emergency_hold_latched_;
        trace->ray_stamps.reserve(ray_history.size());
        for (const auto &ray : ray_history)
          trace->ray_stamps.push_back(ray->stamp);
        trace->odom_stamps.reserve(odom_history.size());
        for (const auto &odom : odom_history)
          trace->odom_stamps.push_back(odom.stamp);
      }
      if (ray_history.empty() || odom_history.empty() || !have_odometry)
        return reject("missing ray cloud or odometry history");

      // Keep only short-lived ray scans and pair every scan with its nearest
      // odometry pose. This lets the safety gate reuse actual measured beams
      // from recent viewpoints without constructing a persistent voxel map.
      Eigen::Matrix3d camera_to_body;
      camera_to_body << 0.0, 0.0, 1.0,
                       -1.0, 0.0, 0.0,
                        0.0,-1.0, 0.0;
      latest_ray_stamp = ray_history.back()->stamp;
      bool newest_snapshot_added = false;
      for (auto ray_it = ray_history.rbegin();
           ray_it != ray_history.rend(); ++ray_it)
      {
        const bool is_newest = (ray_it == ray_history.rbegin());
        const ObservedRayFrame &observation = **ray_it;
        const double age_limit = is_newest ? mapless_observation_max_age_ : mapless_ray_history_max_age_;
        if(diag::deep())diag::log("history",llround(observation.stamp*1e6),check132.i,observation_reference_time-observation.stamp);
        if (now < observation.stamp ||
            observation_reference_time < observation.stamp ||
            observation_reference_time - observation.stamp > age_limit)
          continue;
        if (offline_ && offline_->field_support) {
          if (observation.hits_by_x.empty() || observation.has_no_return)
            return reject("invalid field returns");
        } else if (observation.width < 2 || observation.height < 2 ||
            observation.rays.size() != static_cast<std::size_t>(observation.width) * observation.height)
        {
          if (is_newest) return reject("newest organized ray cloud dimensions are invalid");
          continue;
        }
        const auto nearest_odom = std::min_element(odom_history.begin(), odom_history.end(),
            [&observation](const ObservedPoseFrame &a, const ObservedPoseFrame &b) {
              return std::abs(a.stamp - observation.stamp) < std::abs(b.stamp - observation.stamp);
            });
        if (std::abs(observation.stamp - nearest_odom->stamp) > (is_newest ? 0.10 : 0.035) ||
            observation.frame_id != nearest_odom->frame_id)
        {
          if (is_newest) return reject("newest ray cloud has no synchronized odometry pose");
          continue;
        }
        const auto &sensor_odom = nearest_odom->pose;
        const Eigen::Vector3d sensor_position(sensor_odom[0], sensor_odom[1], sensor_odom[2]);
        const Eigen::Quaterniond sensor_body_orientation(
            sensor_odom[6], sensor_odom[3], sensor_odom[4], sensor_odom[5]);
        if (!sensor_position.allFinite() || !sensor_body_orientation.coeffs().allFinite() ||
            sensor_body_orientation.norm() < 1e-8)
        {
          if (is_newest) return reject("newest ray-cloud odometry pose is invalid");
          continue;
        }
        RaySnapshot snapshot;
        snapshot.stamp = observation.stamp;
        snapshot.odom_stamp = nearest_odom->stamp;
        snapshot.frame_id = observation.frame_id;
        snapshot.width = observation.width;
        snapshot.height = observation.height;
        snapshot.sensor_position = sensor_position;
        snapshot.camera_orientation = sensor_body_orientation.normalized() *
                                      Eigen::Quaterniond(camera_to_body);
        snapshot.observation = *ray_it;
        if (!snapshot.camera_orientation.coeffs().allFinite())
        {
          if (is_newest) return reject("newest ray-cloud camera orientation is invalid");
          continue;
        }
        if (adaptive_history && observation_reference_time - snapshot.stamp > recent_history_s)
        {
          if (older_snapshots >= max_older_snapshots)
            break;
          const bool duplicates_view = std::any_of(ray_snapshots.begin(), ray_snapshots.end(),
              [&](const RaySnapshot &newer) {
                return (newer.sensor_position - snapshot.sensor_position).squaredNorm() < 0.25 * 0.25 &&
                    std::abs(newer.camera_orientation.dot(snapshot.camera_orientation)) > orientation_similarity;
              });
          if (duplicates_view)
            continue;
          ++older_snapshots;
        }
        if (!newest_snapshot_added)
        {
          synchronized_odom_stamp = nearest_odom->stamp;
          newest_snapshot_added = true;
        }
        ray_snapshots.push_back(std::move(snapshot));
      }
    if(capture129 || diag::deep()){
        std::ostringstream ss;for(auto& a:ray_snapshots)ss<<llround(a.stamp*1e6)<<",";
        diag::log("rays",capture129!=nullptr,diag::id(),from_t,ss.str());
      }
    if (ray_snapshots.empty() || !newest_snapshot_added)
        return reject("no fresh ray cloud is synchronized with odometry");

      // Use the newest odometry state for the PVA continuity check, while the
      // synchronized odometry above supplies the ray-cloud sensor origin.
      const ObservedPoseFrame &latest_odom = odom_history.back();
      odom_stamp = latest_odom.stamp;
      odom_frame = latest_odom.frame_id;
      const auto &odom = latest_odom.pose;
      odom_position = Eigen::Vector3d(odom[0], odom[1], odom[2]);
      odom_orientation = Eigen::Quaterniond(odom[6], odom[3], odom[4], odom[5]).normalized();
      if (!latest_odom.has_linear_velocity)
        return reject("odometry linear velocity is unavailable");
      odom_velocity = Eigen::Vector3d(latest_odom.linear_velocity_world[0],
                                      latest_odom.linear_velocity_world[1],
                                      latest_odom.linear_velocity_world[2]);
      command_stamp = snapshot_command_stamp;
      command_yaw = snapshot_command_yaw;
      command_rate = snapshot_command_rate;
    }

    auto normalized_frame = [](std::string frame) {
      while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
      return frame;
    };
    if (!odom_position.allFinite() || !odom_velocity.allFinite() ||
        !odom_orientation.coeffs().allFinite() || !std::isfinite(now) ||
        !std::isfinite(start_time) || !std::isfinite(from_t) || from_t < 0.0 ||
        !std::isfinite(latest_ray_stamp) || !std::isfinite(odom_stamp) ||
        !std::isfinite(synchronized_odom_stamp))
      return reject("sensor pose, trajectory time, or sensor stamp is nonfinite");
    if (now < latest_ray_stamp || now < odom_stamp || now < synchronized_odom_stamp)
      return reject("ray-cloud or odometry stamp is ahead of ROS time");
    if (now - latest_ray_stamp > mapless_observation_max_age_ ||
        now - odom_stamp > mapless_observation_max_age_ ||
        observation_reference_time - latest_ray_stamp > mapless_observation_max_age_)
    {
      ROS_WARN_THROTTLE(1.0, "Mapless observation ages (s): now-rays=%.3f now-odom=%.3f check-time-rays=%.3f limit=%.3f",
                        now - latest_ray_stamp, now - odom_stamp,
                        observation_reference_time - latest_ray_stamp,
                        mapless_observation_max_age_);
      return reject_stale("ray-cloud/odometry snapshot is stale");
    }
    for (const RaySnapshot &snapshot : ray_snapshots)
      if (normalized_frame(odom_frame) != normalized_frame(snapshot.frame_id))
        return reject("ray cloud and odometry frame IDs do not match");

    const double duration = trajectory.getTotalDuration();
    if (!std::isfinite(duration) || duration <= 0.0 || from_t > duration + 1e-6)
      return reject("trajectory duration or start time is invalid");
    // The configured ground is known beyond the short observation horizon.
    const double center_floor = mapless_ground_z_ + 0.5 * mapless_body_z_ + mapless_clearance_;
    if (std::isfinite(center_floor) &&
        !staysWithinCenterAltitude(trajectory, std::min(from_t, duration), center_floor,
                                   std::numeric_limits<double>::infinity()))
      return reject("trajectory center below configured ground clearance");
    if (!std::isfinite(prefix_horizon) ||
        (prefix_horizon != -1.0 && prefix_horizon <= 0.0))
      return reject("invalid transition-prefix horizon");
    const double horizon = prefix_horizon == -1.0
        ? (require_full_observation ? duration : mapless_verification_horizon_)
        : prefix_horizon;
    // Known returns can rule out the rest of a local trajectory without
    // requiring ray coverage past the immediate execution window.
    const double end_t = check_known_hits_to_end ? duration : std::min(duration, from_t + horizon);
    const double body_radius = 0.5 * std::sqrt(mapless_body_x_ * mapless_body_x_ +
                                               mapless_body_y_ * mapless_body_y_ +
                                               mapless_body_z_ * mapless_body_z_);
    const double half_x = 0.5 * mapless_body_x_;
    const double half_y = 0.5 * mapless_body_y_;
    const double half_z = 0.5 * mapless_body_z_;
    const Eigen::Vector3d body_half_extents(half_x, half_y, half_z);
    // A slow segment ending at rest has a known endpoint. Check the expanded
    // body face along that segment and keep the separate reaction/braking
    // probe below. The cruise preview can extend beyond the stationary end
    // and incorrectly require a passage which this recovery will not enter.
    const bool short_stopping_segment = trajectory.getVel(0.0).norm() < 0.10 &&
        trajectory.getVel(duration).norm() <= 1e-6 &&
        trajectory.getAcc(duration).norm() <= 1e-6 &&
        (trajectory.getPos(duration) - trajectory.getPos(0.0)).norm() <= kShortRecoveryDistanceM + 1e-6 &&
        trajectory.checkMaxVelRate(kShortRecoverySpeedMps + 1e-6);
    const double face_margin = short_stopping_segment ? mapless_clearance_ : mapless_body_probe_ahead_;
    const double spatial_step = std::max(0.025, std::min(0.08, mapless_sample_step_));
    const int lateral_intervals = std::max(1, static_cast<int>(std::ceil(mapless_body_y_ / spatial_step)));
    const int vertical_intervals = std::max(1, static_cast<int>(std::ceil(mapless_body_z_ / spatial_step)));
    std::vector<Eigen::Vector3d> body_probes;
    body_probes.reserve(static_cast<std::size_t>(lateral_intervals + 1) * (vertical_intervals + 1));
    for (int iz = 0; iz <= vertical_intervals; ++iz)
    {
      const double z = -half_z + mapless_body_z_ * iz / vertical_intervals;
      for (int iy = 0; iy <= lateral_intervals; ++iy)
      {
        const double y = -half_y + mapless_body_y_ * iy / lateral_intervals;
        body_probes.emplace_back(half_x + face_margin, y, z);
      }
    }

    const double yaw_odom = std::atan2(2.0 * (odom_orientation.w()*odom_orientation.z() +
                                             odom_orientation.x()*odom_orientation.y()),
                                       1.0 - 2.0 * (odom_orientation.y()*odom_orientation.y() +
                                                     odom_orientation.z()*odom_orientation.z()));
    bool checked_any = false;
    // Include the safety timer and observation age in the lookahead at a
    // stationary release, including after a planned observation stop.
    const double reaction_time = mapless_observation_max_age_ + 0.05;
    const bool departing_from_rest = from_t <= 1e-8 && odom_velocity.norm() <= 0.10 &&
                                     trajectory.getVel(0.0).norm() <= 0.12;
    const double coverage_window = departing_from_rest ? reaction_time :
        (mapless_emergency_hold_latched_
             ? std::min(mapless_observation_max_age_, 2.0 * mapless_rolling_observation_horizon_)
             : mapless_rolling_observation_horizon_);
    const double ray_coverage_end_t = require_full_observation ? end_t : std::min(end_t, from_t + coverage_window);
    const double braking_coverage_end_t = check_braking_through_prefix ? end_t :
        std::max(ray_coverage_end_t, std::min(end_t, from_t + braking_preview_s));
    // Preview ahead of the mandatory window. These probes inform speed and
    // replanning decisions without certifying future motion.
    const double preview_horizon_s = std::min(1.35, std::max(0.85, mapless_replan_period_s_ + 0.20));
    const double preview_interval_s = active_trajectory ? 0.05 : 0.10;
    constexpr double braking_reserve_m = 0.12;
    double next_preview_t = from_t;
    ExecutionYaw predicted_yaw{yaw_odom, 0.0};
    if (command_stamp > 0.0)
    {
      if (now < command_stamp)
        return reject("execution yaw command stamp is ahead of ROS time");
      if (now - command_stamp > mapless_observation_max_age_)
      {
        // The trajectory server stops publishing at a settled endpoint.
        // Restart from the current odometry yaw only when both velocities
        // describe a stationary handoff, never during a moving handoff.
        if (odom_velocity.norm() > 0.10 || trajectory.getVel(std::min(from_t, duration)).norm() > 0.12)
          return reject("execution yaw command is stale during motion");
      }
      else
        predicted_yaw = {command_yaw, command_rate};
    }

    if (std::none_of(ray_snapshots.begin(), ray_snapshots.end(), [&](const RaySnapshot &snapshot) {
          return !snapshot.observation->hits_by_x.empty() ||
                 (snapshot.observation->has_no_return && mapless_no_return_is_free_);
        }))
      return reject("ray cloud contains no trusted first-return or valid no-return beams");

    const auto body_clearance = [&](const Eigen::Vector3d &obstacle, const Eigen::Vector3d &center,
                                    const Eigen::Matrix3d &rotation) {
      const Eigen::Vector3d offset = obstacle - center;
      if (offset.cwiseAbs().maxCoeff() > body_radius + mapless_clearance_)
        return std::numeric_limits<double>::infinity();
      const Eigen::Vector3d local = rotation.transpose() * offset;
      return (local.cwiseAbs() - body_half_extents).cwiseMax(0.0).norm();
    };

    using NearbyHit = ObservedRayFrame::Hit;
    std::vector<std::vector<const NearbyHit*>> nearby;
    Eigen::Vector3d cache_center = Eigen::Vector3d::Zero();
    const auto uncached156 = [&](const Eigen::Vector3d &center, const Eigen::Matrix3d &rotation,
                                          double &distance, bool include_boundary = false) -> const Eigen::Vector3d * {
      const double radius = body_radius + mapless_clearance_;
      if (p127_rotate()) {
        constexpr double drift = 0.14;
        if (nearby.empty() || (center-cache_center).squaredNorm() > drift*drift) {
          nearby.resize(ray_snapshots.size());
          cache_center=center;
          const double reach=radius+drift+1e-7;
          for (size_t i=0; i<nearby.size(); ++i) {
            auto &list=nearby[i];
            list.clear();
            const auto &hits=ray_snapshots[i].observation->hits_by_x;
            auto it=std::lower_bound(hits.begin(),hits.end(),center.x()-reach,
                [](const NearbyHit &h,double x){return h.position.x()<x;});
            for (; it!=hits.end() && it->position.x()<=center.x()+reach; ++it)
              if ((it->position-center).squaredNorm()<=reach*reach)
                list.push_back(&*it);
          }
        }
        for (const auto &list : nearby) {
          const NearbyHit *first=nullptr;
          for (const auto *hit : list) {
            if (first && hit->ray_order > first->ray_order) continue;
            if ((hit->position-center).squaredNorm() > radius*radius+1e-9) continue;
            const double g=body_clearance(hit->position,center,rotation);
            if (std::isnan(g) || g<=0.0 || g<mapless_clearance_ ||
                (include_boundary && g==mapless_clearance_)) {
              first=hit;
              distance=g;
            }
          }
          if (first) return &first->position;
        }
        return nullptr;
      }
      const double lower = std::nextafter(center.x() - radius, -std::numeric_limits<double>::infinity());
      const double upper = std::nextafter(center.x() + radius, std::numeric_limits<double>::infinity());
      for (const RaySnapshot &snapshot : ray_snapshots)
      {
        const auto &hits = snapshot.observation->hits_by_x;
        const ObservedRayFrame::Hit *first = nullptr;
        const auto begin = std::lower_bound(hits.begin(), hits.end(), lower,
            [](const ObservedRayFrame::Hit &hit, double x) { return hit.position.x() < x; });
        for (auto it = begin; it != hits.end() && it->position.x() <= upper; ++it)
        {
          if (first && it->ray_order > first->ray_order)
            continue;
          const double clearance = body_clearance(it->position, center, rotation);
          if (std::isnan(clearance) || clearance <= 0.0 || clearance < mapless_clearance_ ||
              (include_boundary && clearance == mapless_clearance_))
          {
            first = &*it;
            distance = clearance;
          }
        }
        // Preserve the original newest-scan, row-major collision witness.
        if (first)
          return &first->position;
      }
      return nullptr;
    };
    fast156::LastHit last156;
    const auto first_blocking_return = [&](const Eigen::Vector3d& center,const Eigen::Matrix3d& rotation,
        double& distance,bool include_boundary=false){
        return last156.query(center,rotation,distance,include_boundary,uncached156);
    };
    if (check_initial_state)
    {
      // A permitted tracking error in PVA does not waive clearance around
      // the measured position and attitude at the start of a live check.
      const Eigen::Matrix3d measured_rotation = odom_orientation.toRotationMatrix();
      double distance = 0.0;
      if (first_blocking_return(odom_position, measured_rotation, distance))
        return reject_obstacle("first-return point violates measured-body clearance");
    }


    // The same immutable hit snapshots as the original verifier. No map truth.
    if(capture129) ROS_INFO("P130_SEED yaw=%.8f rate=%.8f age=%.6f",predicted_yaw.yaw,predicted_yaw.rate,now-command_stamp);
    double unsafe129=from_t;
    std::vector<sweep129::Pose> turns129;
    if(guarded129())turns129.reserve(40);
    auto clear129=[&](const poly_traj::Trajectory& path,double begin,double finish,bool braking) {
      const double radius=body_radius+mapless_clearance_;
      return sweep129::clear(path,begin,finish,[&](const sweep129::Tube& tube,double t){
        const double x=tube.a.x(),end=x+tube.d.x();
        const double lo=std::min(x,end)-radius-tube.error,hi=std::max(x,end)+radius+tube.error;
        for(const auto& snap:ray_snapshots){
          const auto &hits=snap.observation->hits_by_x;
          auto it=std::lower_bound(hits.begin(),hits.end(),lo,
            [](const NearbyHit& h,double bound){return h.position.x()<bound;});
          for(;it!=hits.end() && it->position.x()<=hi;++it){
            const auto& p=it->position;
            if(std::abs(p.y()-tube.a.y())>radius+tube.error+std::abs(tube.d.y()) ||
               std::abs(p.z()-tube.a.z())>radius+tube.error+std::abs(tube.d.z())) continue;
            if(braking ? tube.overlaps(p,radius) : sweep129::risk(tube,t,p,body_half_extents,mapless_clearance_,turns129)){
              unsafe129=t;
              ROS_INFO("DF_P129_BLOCK t=%.5f hit=%.4f,%.4f,%.4f",t,p.x(),p.y(),p.z());
              return false;
            }
          }
        }
        return true;
      });
    };
    enum class RayCheck { CLEAR, BLOCKED, UNKNOWN, OUT_OF_FOV };
    struct RaySupportDiagnostics
    {
      int views{0};
      int in_front_range{0};
      int out_of_range{0};
      int out_of_fov{0};
      int horizontal_misses{0};
      int vertical_misses{0};
      double first_miss_azimuth_deg{std::numeric_limits<double>::quiet_NaN()};
      double first_miss_elevation_deg{std::numeric_limits<double>::quiet_NaN()};
      int in_ray_grid{0};
      int matching_rays{0};
      int no_matching_ray{0};
      int untrusted_no_return{0};
      int invalid_rays{0};
      int occluded_rays{0};
      int blocking_hits{0};
      Eigen::Vector3d first_return{Eigen::Vector3d::Zero()};
      int clear_rays{0};
    };
    // Older scans can reveal obstacles, but only the scans that actually
    // support clear space can make the resulting certificate expire earlier.
    double oldest_support_stamp = latest_ray_stamp;
    const bool panoramic = mapless_panoramic_fov_deg_ > 0.0;
    const p142::Grid panoramic_grid(panoramic ? mapless_panoramic_fov_deg_
                                                   : PanoramicRayGrid::nominal_horizontal_deg,
        mapless_panoramic_narrow_width_, mapless_panoramic_height_, mapless_vertical_fov_deg_);
    static thread_local Directions131 table131;
    if(panoramic) table131.configure(panoramic_grid);
    const auto check_ray_support = [&](const Eigen::Vector3d &query_world,
                                       RaySupportDiagnostics *diagnostics = nullptr,
                                       bool record_support = true, bool allow_older = false) {
      // Offline Livox frames have measured per-return origins, not camera pixels.
      if (offline_ && offline_->field_support)
        return offline_->field_support(query_world) ? RayCheck::CLEAR : RayCheck::UNKNOWN;
      bool was_out_of_fov = false;
      bool had_in_fov_observation = false;
      for (const RaySnapshot &snapshot : ray_snapshots)
      {
        const bool old_view = adaptive_history && observation_reference_time - snapshot.stamp > recent_history_s;
        if (old_view && !allow_older)
          break;
        if (diagnostics) ++diagnostics->views;
        const Eigen::Quaterniond world_to_camera = snapshot.camera_orientation.conjugate();
        const Eigen::Vector3d query_camera = world_to_camera * (query_world - snapshot.sensor_position);
        const double range = panoramic ? query_camera.norm() : query_camera.z();
        if (!query_camera.allFinite() || range <= 0.05 ||
            range + mapless_clearance_ > mapless_sensor_max_range_)
        {
          if (diagnostics) ++diagnostics->out_of_range;
          continue;
        }
        if (diagnostics) ++diagnostics->in_front_range;
        if (panoramic && (static_cast<int>(snapshot.width) != panoramic_grid.width ||
                          static_cast<int>(snapshot.height) != panoramic_grid.height))
          continue;
        const Eigen::Vector2d pixel = panoramic ? panoramic_grid.project(query_camera) : Eigen::Vector2d(
            camera_fx_ * query_camera.x() / query_camera.z() + camera_cx_,
            camera_fy_ * query_camera.y() / query_camera.z() + camera_cy_);
        const double u = pixel.x(), v = pixel.y();
        const int stride = panoramic ? 1 : mapless_ray_pixel_stride_;
        const double image_width = static_cast<double>(snapshot.width) * stride;
        const double image_height = static_cast<double>(snapshot.height) * stride;
        // Projection coordinates use pixel centers at integer locations, so
        // the physical image extends half a pixel beyond its edge centers.
        // Allow only that half-pixel convention here; the later angular
        // footprint check still decides whether a sampled boundary ray really
        // supports this query. Do not extrapolate coverage farther outside FOV.
        if (!std::isfinite(u) || !std::isfinite(v) ||
            u < -0.5 || v < -0.5 ||
            u >= image_width - 0.5 || v >= image_height - 0.5)
        {
          was_out_of_fov = true;
          if (diagnostics)
          {
            ++diagnostics->out_of_fov;
            diagnostics->horizontal_misses += !std::isfinite(u) || u < -0.5 || u >= image_width - 0.5;
            diagnostics->vertical_misses += !std::isfinite(v) || v < -0.5 || v >= image_height - 0.5;
            if (diagnostics->out_of_fov == 1)
            {
              const double degrees = 180.0 / M_PI;
              diagnostics->first_miss_azimuth_deg = degrees * std::atan2(query_camera.x(), query_camera.z());
              diagnostics->first_miss_elevation_deg = degrees * std::atan2(
                  query_camera.y(), std::hypot(query_camera.x(), query_camera.z()));
            }
          }
          continue;
        }
        if (diagnostics) ++diagnostics->in_ray_grid;
        had_in_fov_observation = true;

        const int center_x = static_cast<int>(std::floor(u / stride+.5));
        const int center_y = static_cast<int>(std::floor(v / stride+.5));
        double best_lateral = std::numeric_limits<double>::infinity();
        const ObservedRay *best_ray = nullptr;
        Eigen::Vector3d best_direction = Eigen::Vector3d::Zero();
        double best_along = 0.0;
        for (int iy = std::max(0, center_y - 1); iy <= std::min(static_cast<int>(snapshot.height) - 1, center_y + 1); ++iy)
        {
          for(int col=center_x-1; col<=center_x+1;++col){
            const int width=int(snapshot.width);
            if((col<0||col>=width) && !(panoramic && panoramic_grid.circular))continue;
            const int ix=(col+width)%width;
            const auto pixel = static_cast<std::size_t>(iy) * snapshot.width + ix;
            const ObservedRay &ray = snapshot.observation->rays[pixel];
            if (ray.state == 2)
            {
              if (diagnostics) ++diagnostics->invalid_rays;
              continue;
            }
            if (ray.state == 0 && !mapless_no_return_is_free_)
            {
              if (diagnostics) ++diagnostics->untrusted_no_return;
              continue;
            }
            const double pixel_u = ix * mapless_ray_pixel_stride_;
            const double pixel_v = iy * mapless_ray_pixel_stride_;
            const Eigen::Vector3d direction = panoramic ? table131.lookup(panoramic_grid,ix,iy)
                : Eigen::Vector3d((pixel_u - camera_cx_) / camera_fx_,
                                  (pixel_v - camera_cy_) / camera_fy_, 1.0).normalized();
            const double along = query_camera.dot(direction);
            if (along <= 0.0) continue;
            const double lateral = (query_camera - along * direction).norm();
            const double cell_radius = panoramic ? panoramic_grid.cellRadius(range) : query_camera.z() * std::sqrt(
                0.5 * mapless_ray_pixel_stride_ * mapless_ray_pixel_stride_ /
                    (camera_fx_ * camera_fx_) +
                0.5 * mapless_ray_pixel_stride_ * mapless_ray_pixel_stride_ /
                    (camera_fy_ * camera_fy_)) + 0.01;
            if (lateral <= cell_radius && lateral < best_lateral)
            {
              best_lateral = lateral;
              best_ray = &ray;
              best_direction = direction;
              best_along = along;
            }
          }
        }
        if (!best_ray)
        {
          if (diagnostics) ++diagnostics->no_matching_ray;
          continue;
        }
        if (diagnostics) ++diagnostics->matching_rays;
        const Eigen::Vector3d endpoint_camera = world_to_camera *
            (Eigen::Vector3d(best_ray->endpoint[0], best_ray->endpoint[1], best_ray->endpoint[2]) -
             snapshot.sensor_position);
        const double endpoint_along = endpoint_camera.dot(best_direction);
        const double needed_along = best_along + mapless_clearance_ + best_lateral;
        if (!std::isfinite(endpoint_along))
          continue;
        if (endpoint_along + 0.01 < needed_along)
        {
          // A hit close to this probe blocks it. A hit well in front only
          // occludes the probe from this view. Try another synchronized scan.
          if (best_ray->state == 1 && best_along - endpoint_along <= mapless_clearance_ + best_lateral)
          {
            if (diagnostics)
            {
              ++diagnostics->blocking_hits;
              diagnostics->first_return = Eigen::Vector3d(
                  best_ray->endpoint[0], best_ray->endpoint[1], best_ray->endpoint[2]);
            }
            return RayCheck::BLOCKED;
          }
          if (diagnostics) ++diagnostics->occluded_rays;
          continue;
        }
        if (diagnostics) ++diagnostics->clear_rays;
        if (record_support)
          oldest_support_stamp = std::min({oldest_support_stamp, snapshot.stamp, snapshot.odom_stamp});
        if (old_view)
          ROS_INFO_THROTTLE(0.5, "DF_HISTORY older braking observation used age=%.3fs",
                            observation_reference_time - snapshot.stamp);
        return RayCheck::CLEAR;
      }
      if (!had_in_fov_observation && was_out_of_fov)
        return RayCheck::OUT_OF_FOV;
      return RayCheck::UNKNOWN;
    };

    double curve_braking_wall_s = 0.0;
    const auto curve_braking_supported = [&](double from, const Eigen::Vector3d &tangent,
                                             const ExecutionYaw &initial_yaw) {
      constexpr double wall_budget_s = 0.012;
      const double switch_t = from + reaction_time;
      if (curve_braking_wall_s >= wall_budget_s || switch_t >= duration)
        return false;
      const Eigen::Vector3d from_pos = trajectory.getPos(from);
      const Eigen::Vector3d later = trajectory.getPos(std::min(duration, switch_t + 0.25)) - from_pos;
      if (later.norm() < 0.025 || later.normalized().dot(tangent) > 0.985)
        return false;

      const auto start_wall = ros::WallTime::now();
      const auto elapsed = [&]() { return (ros::WallTime::now() - start_wall).toSec(); };
      const double saved_support_stamp = oldest_support_stamp;
      ExecutionYaw yaw = initial_yaw;
      const auto check_sweep = [&](const poly_traj::Trajectory &path, double first, double last) {
        const double path_duration = path.getTotalDuration();
        if(guarded129() && !clear129(path,first,last,true)) return false;
        for (double u = first;;)
        {
          if (curve_braking_wall_s + elapsed() >= wall_budget_s || !ros::ok())
            return false;
          const Eigen::Vector3d center = path.getPos(u);
          const Eigen::Vector3d acc = path.getAcc(u);
          const Eigen::Matrix3d rotation = executionAttitude(acc, yaw.yaw);
          if (!center.allFinite() || !rotation.allFinite() ||
              (mapless_ceiling_m_ > 0.0 && center.z() + body_radius > mapless_ceiling_m_ + 1e-6) ||
              center.z() - body_half_extents.dot(rotation.row(2).cwiseAbs().transpose()) <
                  mapless_ground_z_ + mapless_clearance_ - 1e-6)
            return false;
          double distance = 0.0;
          if (first_blocking_return(center, rotation, distance, true))
            return false;

          Eigen::Vector3d movement = path.getVel(u);
          if (movement.norm() < 1e-5)
            movement = path.getPos(std::min(path_duration, u + 0.03)) -
                       path.getPos(std::max(first, u - 0.03));
          const Eigen::Vector3d local_direction = movement.norm() < 1e-5
              ? Eigen::Vector3d(1.0, 0.0, 0.0)
              : Eigen::Vector3d(rotation.transpose() * movement.normalized());
          // Check the exposed faces in the actual direction of travel, including
          // the side face when sliding into a turn. Every sampled ray must be clear.
          for (int axis = 0; axis < 3; ++axis)
          {
            if (std::abs(local_direction[axis]) < 0.20)
              continue;
            const int a = (axis + 1) % 3, b = (axis + 2) % 3;
            const int na = std::max(1, static_cast<int>(std::ceil(2 * body_half_extents[a] / spatial_step)));
            const int nb = std::max(1, static_cast<int>(std::ceil(2 * body_half_extents[b] / spatial_step)));
            Eigen::Vector3d probe = Eigen::Vector3d::Zero();
            probe[axis] = std::copysign(body_half_extents[axis] + mapless_clearance_, local_direction[axis]);
            for (int i = 0; i <= na; ++i)
            {
              probe[a] = (2.0 * i / na - 1.0) * body_half_extents[a];
              for (int j = 0; j <= nb; ++j)
              {
                probe[b] = (2.0 * j / nb - 1.0) * body_half_extents[b];
                if (check_ray_support(center + rotation * probe) != RayCheck::CLEAR)
                  return false;
              }
            }
          }
          if (u >= last)
            return true;
          const double dt = maplessTrajectorySampleDt(
              mapless_sample_step_, 0.05, path.getVel(u).norm(), pp_.max_acc_);
          const double next = std::min(last, u + dt);
          if (!std::isfinite(next) || next <= u)
            return false;
          for (double y = u; y < next - 1e-9;)
          {
            const double step = std::min(0.01, next - y);
            y += step;
            const Eigen::Vector3d delta =
                path.getPos(std::min(path_duration, y + mapless_yaw_lookahead_s_)) - path.getPos(y);
            double target = delta.norm() > 0.1 ? std::atan2(delta.y(), delta.x()) : yaw.yaw;
            if (std::isfinite(look_yaw))
              target = look_yaw;
            else if (mapless_motion_aligned_yaw_)
              target = executionMotionYaw(path, y, path_duration, yaw.yaw);
            yaw = executionYawStep(yaw, target, step);
            if (p127_rotate() && y < next - 1e-9) {
              ROS_INFO_ONCE("DF_P127_SUBSTEP brake");
              if (curve_braking_wall_s + elapsed() >= wall_budget_s || !ros::ok())
                return false;
          const Eigen::Vector3d center = path.getPos(y);
          const Eigen::Vector3d acc = path.getAcc(y);
          const Eigen::Matrix3d rotation = executionAttitude(acc, yaw.yaw);
          if (!center.allFinite() || !rotation.allFinite() ||
              (mapless_ceiling_m_ > 0.0 && center.z() + body_radius > mapless_ceiling_m_ + 1e-6) ||
              center.z() - body_half_extents.dot(rotation.row(2).cwiseAbs().transpose()) <
                  mapless_ground_z_ + mapless_clearance_ - 1e-6)
            return false;
          double distance = 0.0;
          if (first_blocking_return(center, rotation, distance, true)) {
            ROS_INFO("DF_P127_BLOCK brake t=%.6f gap=%.6f",y,distance);
            return false;
          }


            }
          }
          u = next;
        }
      };

      bool supported = false;
      try
      {
        const double speed = trajectory.getVel(switch_t).norm();
        const double brake_duration = std::max(0.45, 1.6 * speed / (0.45 * pp_.max_acc_));
        Eigen::Matrix3d head, tail;
        Eigen::Matrix<double, 3, 1> middle;
        if (buildPathBrakingSeed(trajectory, switch_t, brake_duration, head, tail, middle))
        {
          poly_traj::MinJerkOpt brake;
          brake.reset(head, tail, 2);
          brake.generate(middle, Eigen::Vector2d::Constant(0.5 * brake_duration));
          const auto stop = brake.getTraj();
          supported = stop.checkMaxVelRate(pp_.max_vel_ + 1e-6) &&
                      stop.checkMaxAccRate(pp_.max_acc_ + 1e-6) &&
                      check_sweep(trajectory, from, switch_t) &&
                      check_sweep(stop, 0.0, brake_duration);
        }
      }
      catch (const std::exception &)
      {
        supported = false;
      }
      curve_braking_wall_s += elapsed();
      if (!supported)
        oldest_support_stamp = saved_support_stamp;
      return supported;
    };

    struct RayCoverageFailure
    {
      const char *reason{nullptr};
      const char *check_name{"unknown"};
      RayCheck result{RayCheck::UNKNOWN};
      bool blocked_by_return{false};
      double time_sec{0.0};
      double speed_mps{0.0};
      double reach_m{0.0};
      RaySupportDiagnostics diagnostics;
    };
    RayCoverageFailure coverage_failure;
    const auto set_coverage_failure = [&](const char *reason, const char *check_name,
                                          RayCheck result, double time_sec,
                                          const RaySupportDiagnostics &diagnostics,
                                          double speed_mps, double reach_m, const Eigen::Vector3d &query) {
      coverage_failure.reason = reason;
      coverage_failure.check_name = check_name;
      coverage_failure.result = result;
      coverage_failure.blocked_by_return = result == RayCheck::BLOCKED;
      coverage_failure.time_sec = time_sec;
      coverage_failure.speed_mps = speed_mps;
      coverage_failure.reach_m = reach_m;
      coverage_failure.diagnostics = diagnostics;
      // An optional witness search can keep scanning after this rejection
      // to find an obstacle. Preserve the first rejected sample separately.
      if (failure && !failure->reason)
      {
        record_first_failure(reason, time_sec);
        failure->outside_fov = result == RayCheck::OUT_OF_FOV;
        failure->ray_probe = query;
        failure->has_ray_hit = diagnostics.blocking_hits > 0;
        failure->ray_hit = diagnostics.first_return;
        failure->braking_probe = std::strcmp(check_name, "movement_braking_endpoint") == 0;
        failure->incomplete_observation = result != RayCheck::BLOCKED;
      }
    };
    constexpr bool skip_rolling_coverage=false;
    const auto ray_check_name = [](RayCheck result) {
      switch (result)
      {
        case RayCheck::CLEAR: return "clear";
        case RayCheck::BLOCKED: return "blocked";
        case RayCheck::OUT_OF_FOV: return "out_of_fov";
        case RayCheck::UNKNOWN: return "unknown";
      }
      return "invalid";
    };
    const auto reject_coverage = [&]() {
      sample_time = coverage_failure.time_sec;
      const auto &d = coverage_failure.diagnostics;
      ROS_WARN_THROTTLE(1.0,
          "Mapless ray gate detail: check=%s result=%s t=%.3fs speed=%.3fm/s reach=%.3fm "
          "views=%d front_range=%d out_of_range=%d out_of_fov=%d grid=%d matched=%d "
          "no_match=%d untrusted_no_return=%d invalid=%d occluded=%d blocked=%d clear=%d "
          "horizontal_misses=%d vertical_misses=%d first_miss_azimuth_deg=%.1f first_miss_elevation_deg=%.1f",
          coverage_failure.check_name, ray_check_name(coverage_failure.result),
          coverage_failure.time_sec, coverage_failure.speed_mps, coverage_failure.reach_m,
          d.views, d.in_front_range, d.out_of_range, d.out_of_fov, d.in_ray_grid,
          d.matching_rays, d.no_matching_ray, d.untrusted_no_return, d.invalid_rays,
          d.occluded_rays, d.blocking_hits, d.clear_rays, d.horizontal_misses, d.vertical_misses,
          d.first_miss_azimuth_deg, d.first_miss_elevation_deg);
      return coverage_failure.blocked_by_return ? reject_obstacle(coverage_failure.reason)
                                                : reject(coverage_failure.reason);
    };
    double yaw_time = from_t;
    double t = from_t;
    while (t <= end_t + 1e-8)
    {
      sample_time = t;
      const Eigen::Vector3d position = trajectory.getPos(std::min(t, duration));
      const Eigen::Vector3d velocity = trajectory.getVel(std::min(t, duration));
      const Eigen::Vector3d acceleration = trajectory.getAcc(std::min(t, duration));
      if (!position.allFinite() || !velocity.allFinite() || !acceleration.allFinite())
        return reject("trajectory PVA is nonfinite");
      if (check_initial_state && std::abs(t - from_t) <= 1e-8 &&
          (position - odom_position).norm() > mapless_position_mismatch_tolerance_)
        return reject("planned prefix start differs from current odometry");
      if (check_initial_state && std::abs(t - from_t) <= 1e-8 &&
          (velocity - odom_velocity).norm() > mapless_velocity_mismatch_tolerance_)
        return reject("planned prefix start velocity differs from current odometry");

      while (yaw_time + 1e-9 < t)
      {
        const double dt = std::min(0.01, t - yaw_time);
        yaw_time += dt;
        const Eigen::Vector3d dir = trajectory.getPos(std::min(duration, yaw_time + mapless_yaw_lookahead_s_)) -
                                    trajectory.getPos(yaw_time);
        double target = dir.norm() > 0.1 ? std::atan2(dir.y(), dir.x()) : predicted_yaw.yaw;
        if (std::isfinite(look_yaw))
          target = look_yaw;
        else if (mapless_motion_aligned_yaw_)
          target = executionMotionYaw(trajectory, yaw_time, duration, predicted_yaw.yaw);
        predicted_yaw = executionYawStep(predicted_yaw, target, dt);
        if (p127_rotate() && yaw_time < t - 1e-9) {
          ROS_INFO_ONCE("DF_P127_SUBSTEP main");
          {
            const double t = yaw_time;
            sample_time = t;
            const Eigen::Vector3d position = trajectory.getPos(t);
            const Eigen::Vector3d acceleration = trajectory.getAcc(t);
            if (!position.allFinite() || !acceleration.allFinite())
              return reject("nonfinite intermediate pose");
      Eigen::Matrix3d body_rotation;
      try { body_rotation = executionAttitude(acceleration, predicted_yaw.yaw); }
      catch (const std::exception &) { return reject("executed body attitude is singular"); }
      if(guarded129() && t<=from_t+0.27)
        turns129.push_back({t,Eigen::Quaterniond(body_rotation),predicted_yaw.rate});
      if(capture129 && t<=0.50+1e-8)
        capture129->push_back({t,position,Eigen::Quaterniond(body_rotation)});

      if (mapless_ceiling_m_ > 0.0 && position.z() + body_radius > mapless_ceiling_m_ + 1e-6)
        return reject("whole-body task ceiling exceeded");
      const double vertical_support = body_half_extents.dot(body_rotation.row(2).cwiseAbs().transpose());
      if (position.z() - vertical_support < mapless_ground_z_ + mapless_clearance_ - 1e-6)
        return reject("whole-body configured ground clearance violated");

      double oriented_box_distance = 0.0;
      if (const auto *blocking_return = first_blocking_return(position, body_rotation, oriented_box_distance))
      {
        const auto &obstacle = *blocking_return;
        if (std::isnan(oriented_box_distance))
          return reject("first-return oriented-body distance is nonfinite");
        if (oriented_box_distance <= 0.0 || oriented_box_distance < mapless_clearance_)
        {
          if (collision_witness)
          {
            collision_witness->valid = true;
            collision_witness->trajectory_time_sec = t;
            collision_witness->obstacle_point = obstacle;
            collision_witness->body_position = position;
            collision_witness->body_rotation = body_rotation;
            collision_witness->box_surface_distance = oriented_box_distance;
            if (coverage_failure.reason)
              ROS_INFO_THROTTLE(0.5,
                  "Mapless found a geometric detour witness at t=%.3fs after ray coverage failed: %s",
                  t, coverage_failure.reason);
          }
          ROS_WARN_THROTTLE(1.0,
              "Mapless first-return cuboid clearance violation: t=%.3fs trajectory=(%.3f,%.3f,%.3f) return=(%.3f,%.3f,%.3f) box_surface_distance=%.4fm required=%.4fm body_yaw=%.3f",
              t, position.x(), position.y(), position.z(), obstacle.x(), obstacle.y(),
              obstacle.z(), oriented_box_distance, mapless_clearance_, predicted_yaw.yaw);
          ROS_INFO("DF_P127_BLOCK main t=%.6f gap=%.6f",t,oriented_box_distance);
          return reject_obstacle("first-return point is inside required whole-body clearance");
        }
      }


          }
          sample_time = t;
        }
      }
      Eigen::Matrix3d body_rotation;
      try { body_rotation = executionAttitude(acceleration, predicted_yaw.yaw); }
      catch (const std::exception &) { return reject("executed body attitude is singular"); }
      if(guarded129() && t<=from_t+0.27)
        turns129.push_back({t,Eigen::Quaterniond(body_rotation),predicted_yaw.rate});
      if(capture129 && t<=0.50+1e-8)
        capture129->push_back({t,position,Eigen::Quaterniond(body_rotation)});

      if (mapless_ceiling_m_ > 0.0 && position.z() + body_radius > mapless_ceiling_m_ + 1e-6)
        return reject("whole-body task ceiling exceeded");
      const double vertical_support = body_half_extents.dot(body_rotation.row(2).cwiseAbs().transpose());
      if (position.z() - vertical_support < mapless_ground_z_ + mapless_clearance_ - 1e-6)
        return reject("whole-body configured ground clearance violated");

      double oriented_box_distance = 0.0;
      if (const auto *blocking_return = first_blocking_return(position, body_rotation, oriented_box_distance))
      {
        const auto &obstacle = *blocking_return;
        if (std::isnan(oriented_box_distance))
          return reject("first-return oriented-body distance is nonfinite");
        if (oriented_box_distance <= 0.0 || oriented_box_distance < mapless_clearance_)
        {
          if (collision_witness)
          {
            collision_witness->valid = true;
            collision_witness->trajectory_time_sec = t;
            collision_witness->obstacle_point = obstacle;
            collision_witness->body_position = position;
            collision_witness->body_rotation = body_rotation;
            collision_witness->box_surface_distance = oriented_box_distance;
            if (coverage_failure.reason)
              ROS_INFO_THROTTLE(0.5,
                  "Mapless found a geometric detour witness at t=%.3fs after ray coverage failed: %s",
                  t, coverage_failure.reason);
          }
          ROS_WARN_THROTTLE(1.0,
              "Mapless first-return cuboid clearance violation: t=%.3fs trajectory=(%.3f,%.3f,%.3f) return=(%.3f,%.3f,%.3f) box_surface_distance=%.4fm required=%.4fm body_yaw=%.3f",
              t, position.x(), position.y(), position.z(), obstacle.x(), obstacle.y(),
              obstacle.z(), oriented_box_distance, mapless_clearance_, predicted_yaw.yaw);
          return reject_obstacle("first-return point is inside required whole-body clearance");
        }
      }

      // Check a dense grid over the leading face against explicit point-cloud
      // rays. The immediate rolling window must be observed. Farther future
      // samples are not certified by this scan: unknown or occluded space is
      // deferred to the next scan cycle, while known hit points remain checked
      // over the full trajectory horizon above. UNKNOWN is not called free.
      const bool check_face_rays = t <= ray_coverage_end_t + 1e-8;
      const bool check_braking = t <= braking_coverage_end_t + 1e-8;
      const bool preview_braking = braking_preview && t >= next_preview_t &&
          t <= from_t + preview_horizon_s &&
          (!active_trajectory || !std::isfinite(braking_preview->first_limited_time_sec));
      if (!coverage_failure.reason && (check_braking || preview_braking))
      {
        // Out-of-FOV probes remain unknown; they are not relabeled as free.
        // A hit on the body-forward ray alone does not invalidate a candidate
        // that climbs or turns around it. Check the trajectory's actual
        // movement direction through its observation, reaction, and braking
        // distance. Known first returns are also checked against the full
        // oriented body along the trajectory above.
        const double preview_t = std::min(duration, t + coverage_window);
        const Eigen::Vector3d preview = trajectory.getPos(preview_t) - position;
        Eigen::Vector3d motion = velocity;
        if (motion.norm() < 0.12 && preview_t > t + 1e-6)
          motion = preview / (preview_t - t);
        const double speed = motion.norm();
        const double check_min_speed = (departing_from_rest || mapless_emergency_hold_latched_) ? 0.06 : 0.12;
        if (speed >= check_min_speed)
        {
          const Eigen::Vector3d direction = motion / speed;
          const double support = body_half_extents.dot((body_rotation.transpose() * direction).cwiseAbs());
          const double braking_acceleration = 0.45 * pp_.max_acc_;
          const auto reach_at_speed = [&](double probe_speed) {
            return support + probe_speed * reaction_time +
                probe_speed * probe_speed / (2.0 * braking_acceleration);
          };
          const double braking_reach = reach_at_speed(speed);
          if (offline_ && check_braking) {
            ++offline_->probes;
            offline_->max_reach = std::max(offline_->max_reach, braking_reach);
          }
          // A slow observation approach can lose coverage as it turns.
          // Preview from the mandatory check's speed threshold when flying.
          if (preview_braking && (active_trajectory || speed >= 0.45))
          {
            next_preview_t = t + preview_interval_s;
            braking_preview->checked = true;
            braking_preview->scan_stamp = latest_ray_stamp;
            double visible_speed = 0.0;
            for (double fraction : {1.0, 0.75, 0.50, 0.25})
            {
              if (active_trajectory && fraction < 1.0)
                break;
              const auto probe = position + (reach_at_speed(speed * fraction) + braking_reserve_m) * direction;
              const bool trace_probe = trace_faster_braking_preview && fraction == 1.0 &&
                  !std::isfinite(braking_preview->first_limited_time_sec);
              RaySupportDiagnostics diagnostics;
              const RayCheck support_result = check_ray_support(probe, trace_probe ? &diagnostics : nullptr, false);
              if (trace_probe && support_result != RayCheck::CLEAR)
                ROS_INFO("DF_FASTER_BRAKING_LIMIT reason=%s t=%.3f speed=%.3f "
                         "position=(%.3f,%.3f,%.3f) probe=(%.3f,%.3f,%.3f) "
                         "views=%d matched=%d occluded=%d blocked=%d out_of_fov=%d horizontal_miss=%d vertical_miss=%d",
                         ray_check_name(support_result), t - from_t, speed,
                         position.x(), position.y(), position.z(), probe.x(), probe.y(), probe.z(),
                         diagnostics.views, diagnostics.matching_rays, diagnostics.occluded_rays,
                         diagnostics.blocking_hits, diagnostics.out_of_fov,
                         diagnostics.horizontal_misses, diagnostics.vertical_misses);
              if (support_result == RayCheck::CLEAR)
              {
                visible_speed = speed * fraction;
                break;
              }
            }
            if (visible_speed < speed)
            {
              braking_preview->first_limited_time_sec =
                  std::min(braking_preview->first_limited_time_sec, t - from_t);
              if (visible_speed < braking_preview->speed_limit)
              {
                braking_preview->speed_limit = visible_speed;
                braking_preview->time_sec = t - from_t;
              }
            }
          }
          if (check_braking)
          {
            RaySupportDiagnostics movement_diagnostics;
            const Eigen::Vector3d braking_probe = position + braking_reach * direction;
            const RayCheck movement = check_ray_support(braking_probe, &movement_diagnostics, true, true);
            const bool curve_braking = mapless_curve_braking_ && movement != RayCheck::CLEAR &&
                movement != RayCheck::BLOCKED && curve_braking_supported(t, direction, predicted_yaw);
            if (curve_braking)
              ROS_INFO_THROTTLE(0.5, "Mapless accepted observed curve braking after %s tangent probe",
                                ray_check_name(movement));
            // Unknown or out-of-view braking endpoints need an observed curve.
            if (movement != RayCheck::CLEAR && !curve_braking)
              set_coverage_failure(movement == RayCheck::BLOCKED
                                       ? "a first-return ray blocks the trajectory movement and braking distance"
                                       : "point-cloud rays do not cover the trajectory movement and braking distance",
                                   "movement_braking_endpoint", movement, t, movement_diagnostics,
                                   speed, braking_reach, braking_probe);
          }
        }

        std::size_t fov_edge_probes = 0;
        for (const Eigen::Vector3d &probe_body : body_probes)
        {
          if (!check_braking || !check_face_rays || coverage_failure.reason)
            break;
          const Eigen::Vector3d query_world = position + body_rotation * probe_body;
          RaySupportDiagnostics ray_diagnostics;
          const RayCheck result = check_ray_support(query_world, &ray_diagnostics);
          if (result == RayCheck::OUT_OF_FOV)
          {
            ++fov_edge_probes;
            continue;
          }
          if (result == RayCheck::BLOCKED)
            set_coverage_failure("a first-return ray blocks the immediate rolling observation window",
                                 "leading_face", result, t, ray_diagnostics, speed, 0.0, query_world);
          else if (result == RayCheck::UNKNOWN)
          {
            if (skip_rolling_coverage)
            {
              ROS_WARN_THROTTLE(1.0, "DF_SIM_COVERAGE skipped unknown leading-face probe");
              continue;
            }
            const RaySnapshot &latest_snapshot = ray_snapshots.front();
            const Eigen::Vector3d query_camera = latest_snapshot.camera_orientation.conjugate() *
                (query_world - latest_snapshot.sensor_position);
            const double pixel_u = query_camera.z() > 1e-6
                ? camera_fx_ * query_camera.x() / query_camera.z() + camera_cx_ : -1.0;
            const double pixel_v = query_camera.z() > 1e-6
                ? camera_fy_ * query_camera.y() / query_camera.z() + camera_cy_ : -1.0;
            ROS_WARN_THROTTLE(1.0,
                "Mapless ray coverage unknown inside %s at t=%.3fs world=(%.2f,%.2f,%.2f) camera=(%.2f,%.2f,%.2f) pixel=(%.1f,%.1f) views=%d front_range=%d ray_grid=%d rays=%d occluded=%d clear=%d",
                require_full_observation ? "full path" : "rolling window", t,
                query_world.x(), query_world.y(), query_world.z(), query_camera.x(),
                query_camera.y(), query_camera.z(), pixel_u, pixel_v,
                ray_diagnostics.views, ray_diagnostics.in_front_range, ray_diagnostics.in_ray_grid,
                ray_diagnostics.matching_rays, ray_diagnostics.occluded_rays, ray_diagnostics.clear_rays);
            set_coverage_failure("in-FOV rays do not cover the immediate rolling observation window",
                                 "leading_face", result, t, ray_diagnostics, speed, 0.0, query_world);
          }
        }
        if ((offline_ || strict_resume_exit) && check_face_rays && fov_edge_probes > 0)
          return reject("resume exit has leading-face probes outside the field of view");
        if (short_stopping_segment && check_face_rays && !coverage_failure.reason &&
            fov_edge_probes == body_probes.size())
        {
          if (!skip_rolling_coverage)
            return reject("no leading-face probe of the short stop is in view");
          ROS_WARN_THROTTLE(1.0, "DF_SIM_COVERAGE skipped out-of-view short-stop probes");
        }
        // Coverage failure always rejects the candidate. A caller asking for
        // a detour witness still needs the separate swept-body check to find
        // any actual clearance violation farther along this same candidate.
        if (coverage_failure.reason && !collision_witness)
          return reject_coverage();
        if (!coverage_failure.reason && fov_edge_probes > 0)
          ROS_INFO_THROTTLE(1.0,
              "Mapless rolling-prefix check: centerline and in-FOV face rays are clear; "
              "%zu/%zu leading-face probes remain UNKNOWN outside FOV and will be rechecked from the next scan",
              fov_edge_probes, body_probes.size());
      }

      checked_any = true;
      if (!coverage_failure.reason)
        checked_through = t;
      if (t >= end_t)
        break;
      const double configured_acceleration =
          std::isfinite(pp_.max_acc_) && pp_.max_acc_ > 0.0 ? pp_.max_acc_ : 0.0;
      const double acceleration_bound = std::max(acceleration.norm(), configured_acceleration);
      const double dt = maplessTrajectorySampleDt(
          mapless_sample_step_, 0.05, velocity.norm(), acceleration_bound);
      if (!std::isfinite(dt) || dt <= 0.0)
        return reject("trajectory verification sampling interval is invalid");
      const double next_t = std::min(end_t, t + dt);
      if (!std::isfinite(next_t) || next_t <= t)
        return reject("trajectory verification time failed to advance");
      const double coverage_boundary = t < ray_coverage_end_t ? ray_coverage_end_t : braking_coverage_end_t;
      t = t < coverage_boundary ? std::min(coverage_boundary, next_t) : next_t;
    }
    if (coverage_failure.reason)
      return reject_coverage();
    if (!checked_any)
      return reject("no trajectory samples were checked");
    if(guarded129() && !clear129(trajectory,from_t,std::min(end_t,from_t+0.25),false)){
      sample_time=unsafe129;
      return reject_obstacle("P129 insufficient rotation envelope clearance");
    }

    const double completion_time = ros::Time::now().toSec();
    const double verification_wall_s = (ros::WallTime::now() - verification_start).toSec();
    if (!maplessObservationFreshAfterVerification(
            now, completion_time, verification_wall_s, mapless_observation_max_age_,
            {latest_ray_stamp, synchronized_odom_stamp, odom_stamp}) ||
        !maplessObservationFreshAfterVerification(
            now, std::max(observation_reference_time, completion_time),
            verification_wall_s, adaptive_history && observation_reference_time - oldest_support_stamp <= recent_history_s
                ? recent_history_s : mapless_ray_history_max_age_, {oldest_support_stamp}))
      return reject_stale("ray-cloud/odometry snapshot expired during verification");
    if (now - oldest_support_stamp > mapless_observation_max_age_)
      ROS_INFO_THROTTLE(1.0, "Mapless verification reused ray history %.3fs old", now - oldest_support_stamp);
    return true;
  }

  namespace
  {
    std::string jsonEscape(const std::string &value)
    {
      std::ostringstream out;
      for (const unsigned char ch : value)
      {
        switch (ch)
        {
        case '"': out << "\\\""; break;
        case '\\': out << "\\\\"; break;
        case '\b': out << "\\b"; break;
        case '\f': out << "\\f"; break;
        case '\n': out << "\\n"; break;
        case '\r': out << "\\r"; break;
        case '\t': out << "\\t"; break;
        default:
          if (ch < 0x20)
            out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(ch) << std::dec;
          else
            out << ch;
        }
      }
      return out.str();
    }

    void appendVec3Json(std::ostream &out, const Eigen::Vector3d &value)
    {
      out << '[' << std::setprecision(17) << value.x() << ',' << value.y() << ',' << value.z() << ']';
    }

    void appendTrajectoryJson(std::ostream &out, const char *name, const poly_traj::Trajectory &trajectory)
    {
      out << '"' << name << "\":{\"order\":5,\"piece_count\":" << trajectory.getPieceNum() << ",\"pieces\":[";
      for (int piece_index = 0; piece_index < trajectory.getPieceNum(); ++piece_index)
      {
        if (piece_index != 0)
          out << ',';
        const poly_traj::Piece piece = trajectory.getPiece(piece_index);
        const poly_traj::CoefficientMat &coefficients = piece.getCoeffMat();
        out << "{\"duration\":" << std::setprecision(17) << piece.getDuration() << ",\"coeff_xyz_t5_to_t0\":[";
        for (int axis = 0; axis < 3; ++axis)
        {
          if (axis != 0)
            out << ',';
          out << '[';
          for (int coefficient = 0; coefficient < 6; ++coefficient)
          {
            if (coefficient != 0)
              out << ',';
            out << std::setprecision(17) << coefficients(axis, coefficient);
          }
          out << ']';
        }
        out << "]}";
      }
      out << "]}";
    }

    void appendTrajectoryJson(std::ostream &out, const char *name, const poly_traj::MinJerkOpt &optimizer)
    {
      appendTrajectoryJson(out, name, optimizer.getTraj());
    }

    void appendAStarConstraintLabelsJson(std::ostream &out, const char *name,
                                         const ConstraintPoints &constraints)
    {
      bool valid = constraints.cp_size >= 0 && constraints.points.rows() == 3 &&
                   constraints.points.cols() == constraints.cp_size && constraints.points.allFinite() &&
                   constraints.base_point.size() == static_cast<size_t>(constraints.cp_size) &&
                   constraints.direction.size() == static_cast<size_t>(constraints.cp_size);
      for (int i = 0; valid && i < constraints.cp_size; ++i)
      {
        valid = constraints.base_point[i].size() == constraints.direction[i].size();
        for (size_t j = 0; valid && j < constraints.base_point[i].size(); ++j)
          valid = constraints.base_point[i][j].allFinite() && constraints.direction[i][j].allFinite() &&
                  constraints.direction[i][j].squaredNorm() > 1e-12;
      }
      out << '"' << name << "\":{\"valid\":" << (valid ? "true" : "false")
          << ",\"point_count\":" << constraints.cp_size << ",\"points\":[";
      if (!valid)
      {
        out << "],\"error\":\"inconsistent_or_nonfinite_constraint_arrays\"}";
        return;
      }
      for (int point_index = 0; point_index < constraints.cp_size; ++point_index)
      {
        if (point_index != 0)
          out << ',';
        out << "{\"index\":" << point_index << ",\"position\":";
        appendVec3Json(out, constraints.points.col(point_index));
        out << ",\"planes\":[";
        const size_t plane_count = constraints.base_point[point_index].size();
        for (size_t plane_index = 0; plane_index < plane_count; ++plane_index)
        {
          if (plane_index != 0)
            out << ',';
          out << "{\"base\":";
          appendVec3Json(out, constraints.base_point[point_index][plane_index]);
          out << ",\"direction\":";
          appendVec3Json(out, constraints.direction[point_index][plane_index]);
          out << '}';
        }
        out << "]}";
      }
      out << "]}";
    }
  }

  // SECTION interfaces for setup and query

  DiffPlannerManager::DiffPlannerManager() {}

  DiffPlannerManager::~DiffPlannerManager()
  {
    if (mapless_sensor_spinner_)
      mapless_sensor_spinner_->stop();
    std::cout << "des manager" << std::endl;
  }

  void DiffPlannerManager::initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis)
  {
    localDirect();

    nh.param("manager/max_vel", pp_.max_vel_, -1.0);
    nh.param("manager/max_acc", pp_.max_acc_, -1.0);
    nh.param("manager/feasibility_tolerance", pp_.feasibility_tolerance_, 0.0);
    nh.param("manager/polyTraj_piece_length", pp_.polyTraj_piece_length, -1.0);
    nh.param("manager/planning_horizon", pp_.planning_horizen_, 5.0);
    nh.param("manager/use_multitopology_trajs", pp_.use_multitopology_trajs, false);
    nh.param("manager/drone_id", pp_.drone_id, -1);
    nh.param("manager/mapless_pointcloud", mapless_mode_, false);

    nh.param("teacher_record_enabled", teacher_record_enabled_, false);
    nh.param("teacher_stage_record_enabled", teacher_stage_record_enabled_, false);
    nh.param<std::string>("teacher_scene_id", teacher_scene_id_, "unspecified");
    if (teacher_record_enabled_)
    {
      nh.param("grid_map/obstacles_inflation", teacher_map_inflation_, -1.0);
      nh.param("optimization/obstacle_clearance", teacher_obstacle_clearance_, -1.0);
      nh.param("optimization/obstacle_clearance_soft", teacher_obstacle_clearance_soft_, -1.0);
      teacher_record_pub_ = nh.advertise<std_msgs::String>("teacher_record", 1000);
      ROS_WARN_STREAM("Teacher recording enabled for scene '" << teacher_scene_id_ << "' (records are diagnostic only)");
    }

    std::string optimizer;
    nh.param<std::string>("manager/trajectory_optimizer", optimizer, "minco");
    if (teacher_stage_record_enabled_ && (!teacher_record_enabled_ || optimizer != "mocha"))
      throw std::invalid_argument("teacher_stage_record_enabled requires teacher_record_enabled and MOCHA");
    nh.param("manager/neural_state_threshold", neural_state_threshold_, 0.5);
    nh.param("manager/neural_slot_threshold", neural_slot_threshold_, 0.5);
    nh.param<std::string>("manager/neural_inference_host", neural_inference_host_, "172.17.0.1");
    nh.param("manager/neural_inference_port", neural_inference_port_, 18377);
    nh.param("mapless/no_return_is_free_to_max_range", mapless_no_return_is_free_, false);
    nh.param("mapless/sensor_max_range", mapless_sensor_max_range_, 5.0);
    nh.param("mapless/max_observation_age", mapless_observation_max_age_, 0.2);
    nh.param("mapless/ray_history_max_age", mapless_ray_history_max_age_, 0.65);
    nh.param("mapless/ray_pixel_stride", mapless_ray_pixel_stride_, 4);
    nh.param("mapless/sample_step_m", mapless_sample_step_, 0.05);
    nh.param("mapless/verification_horizon_s", mapless_verification_horizon_, 2.0);
    nh.param("fsm/thresh_replan_time", mapless_replan_period_s_, 0.0);
    if (!std::isfinite(mapless_replan_period_s_) || mapless_replan_period_s_ < 0.0)
      mapless_replan_period_s_ = 0.0;
    nh.param("mapless/rolling_observation_horizon_s", mapless_rolling_observation_horizon_, 0.10);
    nh.param("mapless/rolling_entry_trial", mapless_rolling_entry_trial_, false);
    nh.param("mapless/forward_viewpoint", mapless_forward_viewpoint_, false);
    nh.param("mapless/adaptive_braking", mapless_adaptive_braking_, false);
    nh.param("mapless/curve_braking", mapless_curve_braking_, false);
    nh.param("mapless/pipelined_replan", mapless_pipelined_replan_, false);
    nh.param("mapless/observed_side_retry", mapless_observed_side_retry_, false);
    nh.param("mapless/benchmark_timing", mapless_benchmark_timing_, false);
    nh.param("mapless/moving_look_trial", mapless_moving_look_trial_, false);
    nh.param("mapless/lateral_recovery_max_m", mapless_lateral_recovery_max_m_, 0.0);
    if (!std::isfinite(mapless_lateral_recovery_max_m_) ||
        mapless_lateral_recovery_max_m_ < 0.0 || mapless_lateral_recovery_max_m_ > 0.65)
      throw std::invalid_argument("mapless/lateral_recovery_max_m must be between 0 and 0.65 m");
    nh.param("mapless/terminal_recovery_max_m", mapless_terminal_recovery_max_m_, 0.0);
    if (!std::isfinite(mapless_terminal_recovery_max_m_) ||
        mapless_terminal_recovery_max_m_ < 0.0 || mapless_terminal_recovery_max_m_ > kShortRecoveryDistanceM)
      throw std::invalid_argument("mapless/terminal_recovery_max_m exceeds the short recovery distance");
    nh.param("mapless/route_reuse_trial", mapless_route_reuse_trial_, false);
    nh.param("mapless/max_local_target_distance_m", mapless_max_plan_distance_, pp_.planning_horizen_);
    nh.param("mapless/clearance_m", mapless_clearance_, 0.1);
    if (nh.hasParam("mapless/ground_z_m") &&
        (!nh.getParam("mapless/ground_z_m", mapless_ground_z_) || !std::isfinite(mapless_ground_z_)))
      throw std::invalid_argument("invalid mapless ground height");
    nh.param("mapless/collision_repair_buffer_m", mapless_collision_repair_buffer_, 0.12);
    nh.param("mapless/ceiling_m",mapless_ceiling_m_,-1.0);
    nh.param("mapless/filter_distant_planes",mapless_filter_distant_planes_,false);
    nh.param("mapless/prefer_learned_guidance", mapless_prefer_learned_guidance_, true);
    nh.param("mapless/geometry_detours", mapless_geometry_detours_, false);
    nh.param("mapless/body_x_m", mapless_body_x_, guide8_body::x);
    nh.param("mapless/body_y_m", mapless_body_y_, guide8_body::y);
    nh.param("mapless/body_z_m", mapless_body_z_, guide8_body::z);
    const double ceiling_radius=0.5*std::sqrt(mapless_body_x_*mapless_body_x_+mapless_body_y_*mapless_body_y_+mapless_body_z_*mapless_body_z_);
    if (!std::isfinite(mapless_ceiling_m_) || (mapless_ceiling_m_!=-1.0 && mapless_ceiling_m_<=ceiling_radius))
      throw std::invalid_argument("invalid mapless whole-body ceiling");
    nh.param("mapless/body_probe_ahead_m", mapless_body_probe_ahead_, 0.50);
    nh.param("mapless/position_mismatch_tolerance_m", mapless_position_mismatch_tolerance_, 0.25);
    nh.param("mapless/velocity_mismatch_tolerance_mps", mapless_velocity_mismatch_tolerance_, 0.75);
    nh.param("mapless/switch_position_tolerance_m", mapless_switch_position_tolerance_, 0.15);
    nh.param("mapless/switch_velocity_tolerance_mps", mapless_switch_velocity_tolerance_, 0.35);
    nh.param("mapless/switch_acceleration_tolerance_mps2", mapless_switch_acceleration_tolerance_, 1.5);
    nh.param("mapless/cx", camera_cx_, 321.04638671875);
    nh.param("mapless/cy", camera_cy_, 243.44969177246094);
    nh.param("mapless/fx", camera_fx_, 387.229248046875);
    nh.param("mapless/fy", camera_fy_, 387.229248046875);
    if (mapless_mode_)
    {
      if (optimizer != "mocha")
        throw std::invalid_argument("Mapless point-cloud mode requires manager/trajectory_optimizer=mocha");
      if (pp_.use_multitopology_trajs)
        throw std::invalid_argument("Mapless point-cloud mode currently requires manager/use_multitopology_trajs=false");
      if (neural_inference_port_ <= 0 || neural_inference_port_ > 65535 ||
          neural_state_threshold_ < 0.0 || neural_state_threshold_ > 1.0 ||
          neural_slot_threshold_ < 0.0 || neural_slot_threshold_ > 1.0 ||
          !std::isfinite(mapless_sensor_max_range_) || mapless_sensor_max_range_ <= 0.0 ||
          !std::isfinite(mapless_observation_max_age_) || mapless_observation_max_age_ <= 0.0 ||
          !std::isfinite(mapless_ray_history_max_age_) || mapless_ray_history_max_age_ < mapless_observation_max_age_ ||
          mapless_ray_history_max_age_ > 2.0 ||
          mapless_ray_pixel_stride_ <= 0 ||
          !std::isfinite(mapless_sample_step_) || mapless_sample_step_ <= 0.0 ||
          !std::isfinite(mapless_verification_horizon_) || mapless_verification_horizon_ <= 0.0 ||
          !std::isfinite(mapless_rolling_observation_horizon_) ||
          mapless_rolling_observation_horizon_ <= 0.0 ||
          mapless_rolling_observation_horizon_ > mapless_verification_horizon_ ||
          mapless_rolling_observation_horizon_ > mapless_observation_max_age_ ||
          !std::isfinite(mapless_max_plan_distance_) || mapless_max_plan_distance_ <= 0.0 ||
          !std::isfinite(mapless_clearance_) || mapless_clearance_ < 0.0 ||
          !std::isfinite(mapless_collision_repair_buffer_) ||
          mapless_collision_repair_buffer_ < mapless_clearance_ || mapless_collision_repair_buffer_ > 0.25 ||
          !std::isfinite(mapless_body_x_) || mapless_body_x_ <= 0.0 ||
          !std::isfinite(mapless_body_y_) || mapless_body_y_ <= 0.0 ||
          !std::isfinite(mapless_body_z_) || mapless_body_z_ <= 0.0 ||
          !std::isfinite(mapless_body_probe_ahead_) || mapless_body_probe_ahead_ < 0.0 ||
          !std::isfinite(mapless_position_mismatch_tolerance_) || mapless_position_mismatch_tolerance_ <= 0.0 ||
          !std::isfinite(mapless_velocity_mismatch_tolerance_) || mapless_velocity_mismatch_tolerance_ <= 0.0 ||
          !std::isfinite(mapless_switch_position_tolerance_) || mapless_switch_position_tolerance_ <= 0.0 ||
          !std::isfinite(mapless_switch_velocity_tolerance_) || mapless_switch_velocity_tolerance_ <= 0.0 ||
          !std::isfinite(mapless_switch_acceleration_tolerance_) || mapless_switch_acceleration_tolerance_ <= 0.0 ||
          !std::isfinite(camera_cx_) || !std::isfinite(camera_cy_) ||
          !std::isfinite(camera_fx_) || camera_fx_ <= 0.0 ||
          !std::isfinite(camera_fy_) || camera_fy_ <= 0.0)
        throw std::invalid_argument("Mapless point-cloud parameters are invalid");
      const std::string sensor_namespace = "/drone_" + std::to_string(pp_.drone_id) + "_pcl_render_node";
      ros::param::param(sensor_namespace + "/experimental_horizontal_fov_deg", mapless_panoramic_fov_deg_, 0.0);
      mapless_panoramic_fov_deg_=p142::config().hfov();
      if (!std::isfinite(mapless_panoramic_fov_deg_) || mapless_panoramic_fov_deg_ < 0.0 ||
          mapless_panoramic_fov_deg_ > 360.0)
        throw std::invalid_argument("Invalid experimental ray field of view");
      ros::param::param(sensor_namespace + "/experimental_vertical_fov_deg", mapless_vertical_fov_deg_,
                        PanoramicRayGrid::nominal_vertical_deg);
      mapless_vertical_fov_deg_=p142::config().vfov();
      ROS_INFO("P142_ACTIVE mode=%d hfov=%.1f vfov=%.2f",p142::config().mode,mapless_panoramic_fov_deg_,mapless_vertical_fov_deg_);
      if (!std::isfinite(mapless_vertical_fov_deg_) || mapless_vertical_fov_deg_ < 1.0 ||
          mapless_vertical_fov_deg_ >= 180.0)
        throw std::invalid_argument("Invalid experimental vertical ray field of view");
      if (mapless_panoramic_fov_deg_ > 0.0)
      {
        int width, height;
        ros::param::param(sensor_namespace + "/cam_width", width, 640);
        ros::param::param(sensor_namespace + "/cam_height", height, 480);
        if (width < 2 || height < 2)
          throw std::invalid_argument("Invalid angular ray grid dimensions");
        mapless_panoramic_narrow_width_ = (width + mapless_ray_pixel_stride_ - 1) / mapless_ray_pixel_stride_;
        mapless_panoramic_height_ = (height + mapless_ray_pixel_stride_ - 1) / mapless_ray_pixel_stride_;
      }
      grid_map_.reset();
      if (!offline_) {
        ros::NodeHandle sensor_nh(nh);
        sensor_nh.setCallbackQueue(&mapless_sensor_queue_);
        std::string command_topic="/drone_"+std::to_string(pp_.drone_id)+"_planning/pos_cmd";
        nh.param<std::string>("mapless/command_topic",command_topic,command_topic);
        ros::param::param("/drone_"+std::to_string(pp_.drone_id)+"_traj_server/traj_server/time_forward",
                          mapless_yaw_lookahead_s_,1.0);
        ros::param::param("/drone_"+std::to_string(pp_.drone_id)+"_traj_server/traj_server/motion_aligned_yaw",
                          mapless_motion_aligned_yaw_, false);
        if (!std::isfinite(mapless_yaw_lookahead_s_) || mapless_yaw_lookahead_s_ < 0.0)
          throw std::invalid_argument("invalid execution yaw lookahead");
        mapless_command_sub_=sensor_nh.subscribe<quadrotor_msgs::PositionCommand>(command_topic,1,
            &DiffPlannerManager::maplessCommandCallback,this,ros::TransportHints().tcpNoDelay());
        neural_cloud_sub_ = sensor_nh.subscribe<const ros::MessageEvent<sensor_msgs::PointCloud2 const>&>("mapless/cloud",5,
            boost::function<void(const ros::MessageEvent<sensor_msgs::PointCloud2 const>&)>([this](const ros::MessageEvent<sensor_msgs::PointCloud2 const>& e){
            auto m=e.getMessage();diag::log("T2",m->header.stamp.toNSec(),e.getReceiptTime().toNSec());neuralCloudCallback(m);}),ros::VoidConstPtr(),ros::TransportHints().tcpNoDelay());
        neural_odom_sub_ = sensor_nh.subscribe<nav_msgs::Odometry>("mapless/odom", 1,
            &DiffPlannerManager::neuralOdomCallback, this, ros::TransportHints().tcpNoDelay());
        mapless_ray_sub_ = sensor_nh.subscribe<sensor_msgs::PointCloud2>("mapless/rays", 2,
            &DiffPlannerManager::maplessRayCallback, this, ros::TransportHints().tcpNoDelay());
      }
      ROS_WARN_STREAM("MAPLESS MODE ENABLED: planner does not construct GridMap; A* and map rebound are disabled. "
                      << "Local Guide8 ONNX inference"
                      << "; acceptance inputs are hit/ray point clouds plus odometry; no-return rays are "
                      << (mapless_no_return_is_free_ ? "trusted by explicit ray-cloud state" : "UNKNOWN"));
    }
    else
    {
      grid_map_.reset(new GridMap);
      grid_map_->initMap(nh);
    }
    try
    {
      ploy_traj_opt_.reset(new TrajectoryOptimizer(optimizer));
    }
    catch (const std::invalid_argument &error)
    {
      ROS_FATAL_STREAM(error.what());
      throw;
    }
    ROS_INFO_STREAM("Trajectory optimizer: " << ploy_traj_opt_->name());
    ploy_traj_opt_->setParam(nh);
    ploy_traj_opt_->setMaplessMode(mapless_mode_, mapless_sample_step_);
    ploy_traj_opt_->setEnvironment(grid_map_);

    visualization_ = vis;
    ROS_INFO("DF_P127_ACTIVE mode=%s",p127_mode().c_str());
    ROS_INFO("DF_P128_ACTIVE arm=%s",arm128().c_str());
    ROS_INFO("DF_P129_ACTIVE sweep=%d",int(guarded129()));
    ROS_INFO("P130_PLANNER unified=%d",int(unified130()));
    ROS_INFO("DF_P125_ACTIVE variant=%c",live_mode());

    ploy_traj_opt_->setSwarmTrajs(&traj_.swarm_traj);
    ploy_traj_opt_->setDroneId(pp_.drone_id);
    if (mapless_mode_)
    {
      (void)localDirect();
      if (offline_) return;
      mapless_sensor_spinner_.reset(new ros::AsyncSpinner(1, &mapless_sensor_queue_));
      mapless_sensor_spinner_->start();
    }
  }

  bool DiffPlannerManager::planObservedRing(const poly_traj::Trajectory &reference,
                                            const MaplessCollisionWitness &witness,
                                            double latest_finish, bool allow_approach,
                                            poly_traj::MinJerkOpt &result, double &cost, bool &is_approach,
                                            ObservedRing &fitted_ring)
  {
    fitted_ring = ObservedRing{};
    if (!witness.valid || ros::Time::now().toSec() >= latest_finish)
      return false;

    const auto positions = reference.getPositions();
    const Eigen::Vector3d start = positions.col(0), target = positions.rightCols<1>();
    const Eigen::Vector2d advance = (target - start).head<2>();
    if (advance.norm() < 1e-3)
      return false;

    std::vector<Eigen::Vector3d> points;
    double heading = 0.0;
    {
      std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
      const double now = ros::Time::now().toSec();
      heading = neural_odom_yaw_;
      std::set<std::array<int, 3>> cells;
      int used_frames = 0;
      for (auto it = neural_cloud_history_.rbegin(); it != neural_cloud_history_.rend() && used_frames < 4; ++it)
      {
        const double age = now - it->stamp;
        if (age < 0.0 || age > 0.35 || it->frame_id.empty() || it->frame_id != neural_odom_frame_)
          continue;
        ++used_frames;
        for (const auto &xyz : it->points)
        {
          const Eigen::Vector3d p(xyz[0], xyz[1], xyz[2]);
          const Eigen::Vector3d offset = p - witness.obstacle_point;
          if (offset.head<2>().squaredNorm() > 1.65 * 1.65 || std::abs(offset.z()) > 1.85)
            continue;
          constexpr double sample_size = 0.055;
          const std::array<int, 3> cell{{static_cast<int>(std::floor(offset.x() / sample_size)),
                                         static_cast<int>(std::floor(offset.y() / sample_size)),
                                         static_cast<int>(std::floor(offset.z() / sample_size))}};
          if (cells.insert(cell).second)
            points.push_back(p);
        }
      }
    }
    ObservedRing ring;
    const double guard = mapless_clearance_ + 0.03;
    if (!fitObservedRing(points, witness.obstacle_point, advance.normalized(),
                         mapless_body_y_ * 0.5 + guard, mapless_body_z_ * 0.5 + guard, ring))
      return false;
    fitted_ring = ring;
    const double ring_fit_stamp = ros::Time::now().toSec();
    const bool same_recently_approached_ring = mapless_ring_approach_attempted_ &&
        ring_fit_stamp >= mapless_ring_approach_attempt_stamp_ &&
        ring_fit_stamp - mapless_ring_approach_attempt_stamp_ <= 8.0 &&
        (ring.center - mapless_ring_approach_center_).norm() < 1.0;
    if (same_recently_approached_ring)
    {
      allow_approach = false;
      ROS_INFO_THROTTLE(0.5,
          "Mapless ring already received an observation approach; skipping another approach and trying pass/side/overflight candidates");
    }
    if (ros::Time::now().toSec() >= latest_finish)
      return false;

    const double entry_offset = std::min(0.65, 0.65 * ring.normal.dot(ring.center - start));
    constexpr double exit_offset = 0.60;
    if (entry_offset < 0.25 || ring.normal.dot(target - ring.center) < exit_offset + 0.15)
      return false;
    ROS_INFO_THROTTLE(0.5, "Mapless observed ring: center=(%.3f,%.3f,%.3f) opening=(%.3f,%.3f) sectors=%d",
                      ring.center.x(), ring.center.y(), ring.center.z(), 2.0 * ring.half_width,
                      2.0 * ring.half_height, ring.sectors);
    if (!ring.body_fits_aperture)
    {
      ROS_INFO_THROTTLE(0.5,
          "Mapless ring opening is too small for the configured body and 0.10m clearance "
          "(aperture_ratio^2=%.3f); skip the passage approach and hand off to side/overflight candidates",
          ring.body_aperture_ratio_sq);
      return false;
    }

    const Eigen::Vector3d lateral(-ring.normal.y(), ring.normal.x(), 0.0);
    const Eigen::Vector3d entry = ring.center - entry_offset * ring.normal;
    const Eigen::Vector3d heading_direction(std::cos(heading), std::sin(heading), 0.0);
    // Allow the swept body to move into view before beginning the lateral
    // alignment. The lead stays at the current altitude and heading.
    const bool use_lead = ring.normal.dot(entry - start) > 0.75 && heading_direction.dot(ring.normal) > 0.75;
    const int pieces = use_lead ? 5 : 4;
    const int entry_knot = use_lead ? 2 : 1;
    Eigen::MatrixXd guide(3, pieces + 1);
    guide.col(0) = start;
    if (use_lead)
      guide.col(1) = start + 0.40 * heading_direction;
    guide.col(entry_knot) = entry;
    guide.col(entry_knot + 1) = ring.center;
    guide.col(entry_knot + 2) = ring.center + exit_offset * ring.normal;
    guide.col(pieces) = target;
    Eigen::VectorXd durations(pieces);
    for (int i = 0; i < pieces; ++i)
      durations[i] = std::max(0.45, (guide.col(i + 1) - guide.col(i)).norm() / (0.60 * pp_.max_vel_));
    Eigen::Matrix3d head, tail;
    const int last = reference.getPieceNum();
    head << start, reference.getJuncVel(0), reference.getJuncAcc(0);
    tail << target, reference.getJuncVel(last), reference.getJuncAcc(last);
    const auto try_approach = [&]() {
      if (!allow_approach || ros::Time::now().toSec() >= latest_finish)
        return false;
      const Eigen::Vector3d heading_lateral(-heading_direction.y(), heading_direction.x(), 0.0);
      const Eigen::Vector3d observation_point = ring.center - 0.82 * ring.normal;
      const Eigen::Vector3d offset = observation_point - start;
      const double along = heading_direction.dot(offset);
      const double step = std::max(0.0, std::min(0.48, along));
      const double sideways = std::max(-0.23, std::min(0.23, heading_lateral.dot(offset)));
      const double vertical = std::max(-0.08, std::min(0.08, offset.z()));
      Eigen::Vector3d endpoint = start + step * heading_direction + sideways * heading_lateral +
                                vertical * Eigen::Vector3d::UnitZ();
      // When nearly at the approach plane, spend the motion on sideways
      // alignment instead of requiring another forward step.
      endpoint -= std::max(0.0, 0.79 - ring.normal.dot(ring.center - endpoint)) * ring.normal;
      // Keep the complete approach before the aperture. A fresh scan at the
      // new viewpoint can later certify the actual crossing and exit.
      if ((endpoint - observation_point).norm() + 0.045 > offset.norm())
        return false;
      Eigen::Matrix3d approach_tail = Eigen::Matrix3d::Zero();
      approach_tail.col(0) = endpoint;
      Eigen::MatrixXd approach_mid(3, 1);
      approach_mid.col(0) = start + 0.5 * (endpoint - start);
      const Eigen::Vector2d approach_times = Eigen::Vector2d::Constant(0.85);
      poly_traj::MinJerkOpt approach_seed;
      approach_seed.reset(head, approach_tail, 2);
      approach_seed.generate(approach_mid, approach_times);
      ConstraintPoints approach_planes;
      const Eigen::MatrixXd queries = approach_seed.getInitConstraintPoints(getCpsNumPrePiece());
      approach_planes.resize_cp(queries.cols());
      approach_planes.points = queries;
      ploy_traj_opt_->setConstraintPoints(approach_planes);
      if (!ploy_traj_opt_->optimizeTrajectory(head, approach_tail, approach_mid, approach_times, cost, 0.04))
        return false;
      const auto &solution = ploy_traj_opt_->getMinJerkOpt();
      const auto path = solution.getTraj();
      const double duration = path.getTotalDuration();
      for (int i = 0; i <= 20; ++i)
        if (ring.normal.dot(ring.center - path.getPos(duration * i / 20.0)) < 0.70)
          return false;
      if (ros::Time::now().toSec() >= latest_finish ||
          !verifyMaplessTrajectory(path, ros::Time::now().toSec(), 0.0, -1.0, false,
                                   nullptr, nullptr, true))
      {
        ROS_INFO_THROTTLE(0.5, "Mapless ring observation approach did not pass checks over the complete maneuver");
        return false;
      }
      result = solution;
      is_approach = true;
      return true;
    };
    poly_traj::MinJerkOpt seed;
    seed.reset(head, tail, pieces);
    const auto inner = guide.middleCols(1, pieces - 1);
    seed.generate(inner, durations);
    ConstraintPoints planes;
    const int points_per_piece = getCpsNumPrePiece();
    planes.resize_cp(pieces * points_per_piece + 1);
    planes.points = seed.getInitConstraintPoints(points_per_piece);
    const auto add_channel_planes = [&](int q, const Eigen::Vector3d &center,
                                        const Eigen::Vector3d &lateral_dir, double width, double height) {
      const std::array<Eigen::Vector3d, 4> directions{{lateral_dir, -lateral_dir, Eigen::Vector3d::UnitZ(),
                                                       -Eigen::Vector3d::UnitZ()}};
      for (int i = 0; i < static_cast<int>(directions.size()); ++i)
      {
        const double half_span = i < 2 ? width : height;
        planes.direction[q].push_back(directions[i]);
        planes.base_point[q].push_back(center - (half_span + mapless_clearance_) * directions[i]);
      }
    };
    if (use_lead)
    {
      const Eigen::Vector3d heading_lateral(-heading_direction.y(), heading_direction.x(), 0.0);
      for (int q = 1; q <= points_per_piece; ++q)
        add_channel_planes(q, start, heading_lateral, 0.025, 0.035);
    }
    for (int q = entry_knot * points_per_piece; q <= (entry_knot + 2) * points_per_piece; ++q)
      add_channel_planes(q, ring.center, lateral, 0.07, 0.10);
    ploy_traj_opt_->setConstraintPoints(planes);
    // Reduce the acceleration and tilt while lining up with the aperture.
    if (!ploy_traj_opt_->optimizeTrajectory(head, tail, inner, durations, cost, 0.04))
    {
      ROS_INFO_THROTTLE(0.5, "Mapless ring candidate rejected by MOCHA");
      return try_approach();
    }
    const auto &solution = ploy_traj_opt_->getMinJerkOpt();
    const auto candidate = solution.getTraj();
    double before = 0.0, after = candidate.getTotalDuration();
    for (int i = 0; i < 16; ++i)
    {
      const double t = 0.5 * (before + after);
      if (ring.normal.dot(candidate.getPos(t) - ring.center) < 0.0)
        before = t;
      else
        after = t;
    }
    const Eigen::Vector3d offset = candidate.getPos(after) - ring.center;
    const Eigen::Vector3d velocity = candidate.getVel(after);
    if (std::abs(lateral.dot(offset)) > 0.14 || std::abs(offset.z()) > 0.22 ||
        ring.normal.dot(velocity) < 0.8 * velocity.norm() || ring.normal.dot(velocity) < 0.15)
    {
      ROS_INFO_THROTTLE(0.5, "Mapless ring candidate rejected at crossing: lateral=%.3fm vertical=%.3fm",
                        lateral.dot(offset), offset.z());
      return try_approach();
    }

    // Checking only the vehicle center at the ring plane misses the interval
    // when the front or rear of the cuboid is crossing the frame. Check the
    // full executed body support against the fitted elliptical opening over
    // that complete sweep. This is a geometric admission check; the live
    // point-cloud gate still enforces the 0.10 m hard clearance independently.
    double worst_normalized_radius_sq = 0.0;
    double worst_ring_sweep_time = 0.0;
    const auto fits_swept_body_through_ring = [&]() {
      const double safe_half_width = ring.half_width - mapless_clearance_ - 0.03;
      const double safe_half_height = ring.half_height - mapless_clearance_ - 0.03;
      if (!std::isfinite(safe_half_width) || !std::isfinite(safe_half_height) ||
          safe_half_width <= 0.0 || safe_half_height <= 0.0)
        return false;

      const Eigen::Vector3d body_half(0.5 * mapless_body_x_, 0.5 * mapless_body_y_,
                                      0.5 * mapless_body_z_);
      ExecutionYaw yaw_state{heading, 0.0};
      const double duration = candidate.getTotalDuration();
      if (!std::isfinite(duration) || duration <= 0.0)
        return false;
      bool checked_ring_sweep = false;
      double t = 0.0;
      while (true)
      {
        const Eigen::Vector3d position = candidate.getPos(t);
        const Eigen::Vector3d acceleration = candidate.getAcc(t);
        if (!position.allFinite() || !acceleration.allFinite())
          return false;
        const double lookahead_t = std::min(duration, t + mapless_yaw_lookahead_s_);
        const Eigen::Vector3d direction = candidate.getPos(lookahead_t) - position;
        double target_yaw = direction.head<2>().norm() > 0.1
            ? std::atan2(direction.y(), direction.x()) : yaw_state.yaw;
        if (mapless_motion_aligned_yaw_)
          target_yaw = executionMotionYaw(candidate, t, duration, yaw_state.yaw);
        Eigen::Matrix3d body_rotation;
        try
        {
          body_rotation = executionAttitude(acceleration, yaw_state.yaw);
        }
        catch (const std::exception &)
        {
          return false;
        }

        const auto support = [&](const Eigen::Vector3d &axis) {
          return body_half.x() * std::abs(axis.dot(body_rotation.col(0))) +
                 body_half.y() * std::abs(axis.dot(body_rotation.col(1))) +
                 body_half.z() * std::abs(axis.dot(body_rotation.col(2)));
        };
        const double normal_extent = support(ring.normal);
        if (std::abs(ring.normal.dot(position - ring.center)) <=
            normal_extent + mapless_clearance_ + 0.03)
        {
          const double lateral_extent = std::abs(lateral.dot(position - ring.center)) + support(lateral);
          const double vertical_extent = std::abs(position.z() - ring.center.z()) +
                                         support(Eigen::Vector3d::UnitZ());
          const double normalized_radius_sq =
              std::pow(lateral_extent / safe_half_width, 2) +
              std::pow(vertical_extent / safe_half_height, 2);
          if (!std::isfinite(normalized_radius_sq))
            return false;
          if (normalized_radius_sq > worst_normalized_radius_sq)
          {
            worst_normalized_radius_sq = normalized_radius_sq;
            worst_ring_sweep_time = t;
          }
          checked_ring_sweep = true;
        }

        if (t >= duration - 1e-9)
          break;
        const double dt = std::min(0.01, duration - t);
        try
        {
          yaw_state = executionYawStep(yaw_state, target_yaw, dt);
        }
        catch (const std::exception &)
        {
          return false;
        }
        t += dt;
      }
      return checked_ring_sweep && worst_normalized_radius_sq <= 1.0;
    };
    if (!fits_swept_body_through_ring())
    {
      ROS_INFO_THROTTLE(0.5,
          "Mapless ring candidate rejected: swept body aperture ratio^2=%.3f at t=%.3fs exceeds 1.0",
          worst_normalized_radius_sq, worst_ring_sweep_time);
      // If the measured opening itself cannot fit the configured body, a
      // forward approach cannot make it larger and only consumes the runway
      // needed for a safe overflight. Uncertain alignment still gets one
      // observation approach when the fitted aperture is geometrically large
      // enough; the independent point-cloud gate remains authoritative.
      if (allow_approach && ring.body_fits_aperture)
        return try_approach();
      ROS_INFO_THROTTLE(0.5,
          "Mapless ring is not passable after its observation approach; handing off to side/overflight candidates");
      return false;
    }

    if (ros::Time::now().toSec() >= latest_finish ||
        !verifyMaplessTrajectory(candidate, ros::Time::now().toSec(), 0.0, -1.0, false,
                                 nullptr, nullptr, false))
    {
      ROS_INFO_THROTTLE(0.5, "Mapless ring candidate did not pass rolling observation and hit-point clearance checks in budget");
      return try_approach();
    }
    result = solution;
    is_approach = false;
    return true;
  }

  bool DiffPlannerManager::solveMaplessBraking(double planned_switch_time,
                                               poly_traj::MinJerkOpt &result, double &cost)
  {
    const auto &active = traj_.local_traj;
    const double offset = planned_switch_time - active.start_time;
    if (planned_switch_time <= 0.0 || active.traj_id <= 0 || mapless_braking_active_ ||
        mapless_emergency_hold_latched_ || offset < 0.0 || offset >= active.duration)
      return false;

    const Eigen::Vector3d velocity = active.traj.getVel(offset);
    const double speed = velocity.norm();
    if (speed <= 0.10)
      return false;
    const double base_time = std::max(0.45, 1.6 * speed / (0.45 * pp_.max_acc_));
    for (const double factor : {1.0, 1.35})
    {
      if (ros::Time::now().toSec() >= planned_switch_time - 0.018)
        return false;
      const double duration = base_time * factor;
      Eigen::Matrix3d head, tail;
      Eigen::Matrix<double, 3, 1> inner;
      if (!buildPathBrakingSeed(active.traj, offset, duration, head, tail, inner))
        continue;
      const Eigen::Vector2d times = Eigen::Vector2d::Constant(0.5 * duration);
      poly_traj::MinJerkOpt seed;
      seed.reset(head, tail, 2);
      seed.generate(inner, times);
      ConstraintPoints planes;
      const Eigen::MatrixXd queries = seed.getInitConstraintPoints(getCpsNumPrePiece());
      planes.resize_cp(queries.cols());
      planes.points = queries;
      ploy_traj_opt_->setMaplessRouteCeiling(std::max(mapless_route_ceiling_m_, head(2, 0)));
      ploy_traj_opt_->setConstraintPoints(planes);
      if (!ploy_traj_opt_->optimizeTrajectory(head, tail, inner, times, cost, 0.08))
        continue;
      const auto &solution = ploy_traj_opt_->getMinJerkOpt();
      const auto candidate = solution.getTraj();
      if (!candidate.checkMaxVelRate(pp_.max_vel_ + 1e-6) ||
          !candidate.checkMaxAccRate(pp_.max_acc_ + 1e-6) ||
          !verifyMaplessTrajectory(candidate, ros::Time::now().toSec(), 0.0,
                                    -1.0, false, nullptr, nullptr, true))
        continue;
      result = solution;
      return true;
    }
    return false;
  }

  bool DiffPlannerManager::commitMaplessBraking(double planned_switch_time)
  {
    poly_traj::MinJerkOpt result;
    double cost = 0.0;
    if (!mapless_mode_ || !solveMaplessBraking(planned_switch_time, result, cost) ||
        !setLocalTrajFromOpt(result, false, planned_switch_time, true))
      return false;
    mapless_braking_active_ = true;
    mapless_route_prefix_active_ = false;
    ROS_INFO("Mapless early braking committed: trajectory_id=%d", traj_.local_traj.traj_id);
    return true;
  }

  bool DiffPlannerManager::solveMaplessShortRecovery(const Eigen::Matrix3d &start,
                                                   const Eigen::Vector3d &goal,
                                                   const Eigen::Vector3d &view_target,
                                                   bool touch_goal, double deadline,
                                                   ShortRecovery &result, bool allow_final_goal,
                                                   const MaplessCollisionWitness *blocking_witness,
                                                   const Eigen::Vector3d *look_probe)
  {
Timer130 timer130("short_search");

    if (!start.allFinite() || start.col(1).norm() >= 0.10 || !goal.allFinite() || !view_target.allFinite())
      return false;
    double heading;
    {
      std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
      const double age = ros::Time::now().toSec() - neural_odom_stamp_;
      if (!neural_have_odom_ || age < 0.0 || age > mapless_observation_max_age_)
        return false;
      heading = neural_odom_yaw_;
    }

    const Eigen::Vector3d position = start.col(0);
    const double goal_distance = (goal - position).norm();
    const bool have_blocking_hit = blocking_witness && blocking_witness->valid;
    const double initial_hit_distance =
        have_blocking_hit ? (blocking_witness->obstacle_point - position).norm() : 0.0;
    const Eigen::Vector2d goal_bearing = (goal - position).head<2>();
    const Eigen::Vector2d view_bearing = (view_target - position).head<2>();
    const bool have_view_target = view_bearing.norm() > 0.25;
    const double target_yaw = have_view_target ? std::atan2(view_bearing.y(), view_bearing.x()) : heading;
    const double turn = 2.0 * std::acos(-1.0);
    std::vector<double> headings;
    const auto add_heading = [&](double yaw) {
      if (std::none_of(headings.begin(), headings.end(), [&](double existing) {
            return std::abs(std::remainder(yaw - existing, turn)) < 0.02;
          }))
        headings.push_back(yaw);
    };
    for (double yaw : {heading, heading + 0.35, heading - 0.35, heading + 0.65, heading - 0.65})
      add_heading(yaw);
    if (goal_bearing.norm() > 0.25)
      add_heading(std::atan2(goal_bearing.y(), goal_bearing.x()));
    if (have_view_target)
      for (double yaw : {target_yaw, target_yaw + 0.35, target_yaw - 0.35})
        add_heading(yaw);

    ploy_traj_opt_->setMaplessRouteCeiling(std::max(mapless_route_ceiling_m_, position.z()));
    double best_score = -std::numeric_limits<double>::infinity();
    const char *exit_flag = std::getenv("DF_OBSERVATION_EXIT_RANK");

    const bool rank_exit = p127_recover() || (exit_flag && std::strcmp(exit_flag, "1") == 0);
    static thread_local unsigned failed_here = 0;
    static thread_local Eigen::Vector3d anchor = Eigen::Vector3d::Zero();
    static thread_local double previous_search = -1.0;
    const double now127 = ros::Time::now().toSec();
    if (!failed_here || now127 < previous_search || now127-previous_search > 3.0 ||
        (position-anchor).norm() > 0.10) {
      failed_here=0;
      anchor=position;
    }

    static thread_local Eigen::Vector3d last128=Eigen::Vector3d::Zero();
    static thread_local unsigned stalled128=0;
    if(previous_search>=0 && now127>=previous_search && now127-previous_search<3.0 &&
       (position-last128).norm()<0.06)
      ++stalled128;
    else
      stalled128=0;
    last128=position;
    const unsigned retries128=std::max(failed_here,stalled128);
    previous_search=now127;
    const double exit_bonus = active128() ? 0.55 : 0.25;
    constexpr double exit_probe_reserve_s = 0.035;
    bool best_has_exit = false;
    unsigned exit_probes = 0, exit_passes = 0, exit_dynamics_failures = 0;
    unsigned attempted = 0, solve_failures = 0, dynamics_failures = 0, sensor_failures = 0;
    const char *last_sensor_failure = nullptr;
    const auto finish = [&]() {
      const bool found = std::isfinite(best_score);

      if (p127_recover())
        failed_here = !found && sensor_failures ? failed_here+1 : 0;
      if (rank_exit && exit_probes > 0)
        ROS_INFO("DF_OBSERVATION_EXIT probes=%u passed=%u selected=%d dynamics_failed=%u",
                 exit_probes, exit_passes, found && best_has_exit, exit_dynamics_failures);
      if (!found)
        ROS_INFO_THROTTLE(1.0, "Mapless short recovery: tried=%u solve=%u dynamics=%u sensor=%u last_sensor=%s",
                          attempted, solve_failures, dynamics_failures, sensor_failures,
                          last_sensor_failure ? last_sensor_failure : "none");
      return found;
    };
    // Rank a hypothetical departure using the current scan. It never becomes
    // an executable trajectory. The ordinary handoff must verify it anew.
    const auto has_observed_exit = [&](const Eigen::Matrix3d &head, double look_yaw) {
      const auto from = head.col(0);
      Eigen::Vector3d forward = goal - from;
      forward.z() = 0.0;
      const double remaining = forward.norm();
      if (remaining < 0.25)
        return false;
      forward /= remaining;
      Eigen::Vector3d side(-forward.y(), forward.x(), 0.0);
      if (have_blocking_hit)
      {
        const auto &hit = blocking_witness->obstacle_point;
        const double intent_age = ros::Time::now().toSec() - mapless_route_intent_stamp_;
        const bool same_bypass = mapless_route_intent_active_ && intent_age >= 0.0 &&
            intent_age <= 8.0 && (hit - mapless_route_intent_obstacle_).norm() < 0.7;
        const double alignment = side.dot(mapless_route_intent_side_);
        if (same_bypass && std::abs(alignment) > 0.5)
          side *= alignment > 0.0 ? 1.0 : -1.0;
        else if ((from - hit).dot(side) < 0.0)
          side = -side;
      }
      const double advance = std::min(0.50, remaining);
      const double lateral = have_blocking_hit ? std::min(0.22, 0.45 * advance) : 0.0;
      Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
      tail.col(0) = from + advance * forward + lateral * side;
      Eigen::Matrix<double, 3, 1> knot;
      knot.col(0) = from + 0.40 * advance * forward + 0.75 * lateral * side;
      poly_traj::MinJerkOpt departure;
      departure.reset(head, tail, 2);
      departure.generate(knot, Eigen::Vector2d::Constant(0.90));
      const auto path = departure.getTraj();
      ++exit_probes;
      if (!path.checkMaxVelRate(std::min(pp_.max_vel_, kShortRecoverySpeedMps)) ||
          !path.checkMaxAccRate(pp_.max_acc_ + 1e-6))
      {
        ++exit_dynamics_failures;
        return false;
      }
      struct StrictExitCheck
      {
        const bool previous = strict_resume_exit;
        StrictExitCheck() { strict_resume_exit = true; }
        ~StrictExitCheck() { strict_resume_exit = previous; }
      } strict_exit_check;
      return verifyMaplessTrajectory(path, ros::Time::now().toSec(), 0.0, -1.0, false,
                                     nullptr, nullptr, true, nullptr, nullptr, false, true, 0.0, look_yaw);
    };
    const auto consider_endpoint = [&](const Eigen::Vector3d &endpoint, double yaw,
                                       bool lateral = false, bool terminal = false, bool forward_viewpoint = false) {
      const Eigen::Vector3d delta = endpoint - position;
      const double distance = delta.norm();
      const double progress = goal_distance - (goal - endpoint).norm();
      if ((!lateral && progress <= (terminal ? 0.005 : (have_view_target ? 0.02 : 0.15))) ||
          (lateral && progress < (forward_viewpoint ? -0.31 : -0.08)))
        return;
      // The observation target proposes headings. Rank executable moves by
      // goal progress discounted by how much they close on the blocking return.
      const double obstacle_approach = have_blocking_hit
          ? std::max(0.0, initial_hit_distance - (blocking_witness->obstacle_point - endpoint).norm())
          : 0.0;
      if (lateral && obstacle_approach > 0.02)
        return;
      const double score = lateral ? distance + 0.25 * progress - obstacle_approach
                                   : progress - obstacle_approach;
      const double available_bonus = rank_exit && !terminal ? exit_bonus : 0.0;
      if (score + (look_probe ? 0.2 : 0.0) + available_bonus <= best_score)
        return;
      ++attempted;

      // End at rest even when the following point cloud gives no safe exit.
      Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
      tail.col(0) = endpoint;
      Eigen::Matrix<double, 3, 1> inner;
      inner.col(0) = position + 0.5 * delta;
      const Eigen::Vector2d times = Eigen::Vector2d::Constant(std::max(0.60, distance / 0.65));
      poly_traj::MinJerkOpt seed;
      seed.reset(start, tail, 2);
      seed.generate(inner, times);
      ConstraintPoints planes;
      const Eigen::MatrixXd queries = seed.getInitConstraintPoints(getCpsNumPrePiece());
      planes.resize_cp(queries.cols());
      planes.points = queries;
      ploy_traj_opt_->setConstraintPoints(planes);
      double cost = 0.0;
      if (!ploy_traj_opt_->optimizeTrajectory(start, tail, inner, times, cost, 0.03))
      {
        ++solve_failures;
        return;
      }
      const auto &solution = ploy_traj_opt_->getMinJerkOpt();
      const auto candidate = solution.getTraj();
      if (!candidate.checkMaxVelRate(std::min(pp_.max_vel_, kShortRecoverySpeedMps)) ||
          !candidate.checkMaxAccRate(pp_.max_acc_ + 1e-6))
      {
        ++dynamics_failures;
        return;
      }
      double look_yaw = std::numeric_limits<double>::quiet_NaN();
      if (look_probe)
      {
        const Eigen::Vector2d bearing = (*look_probe - endpoint).head<2>();
        const double desired_yaw = std::atan2(bearing.y(), bearing.x());
        const double change = std::remainder(desired_yaw - heading, turn);
        const double limited_yaw = heading + std::max(-1.20, std::min(1.20, change));
        if (bearing.norm() >= 0.20 && std::abs(change) >= 0.15 &&
            verifyMaplessTrajectory(candidate, ros::Time::now().toSec(), 0.0, -1.0, false,
                                    nullptr, nullptr, true, nullptr, nullptr, false, false, 0.0, limited_yaw))
          look_yaw = limited_yaw;
      }
      const double base_score = score + (std::isfinite(look_yaw) ? 0.2 : 0.0);
      if (base_score + available_bonus <= best_score)
        return;
      MaplessVerificationFailure failure;
      if (!std::isfinite(look_yaw) && !verifyMaplessTrajectory(candidate, ros::Time::now().toSec(), 0.0,
                                   -1.0, false, nullptr, nullptr, true, &failure))
      {
        ++sensor_failures;
        last_sensor_failure = failure.reason;
        return;
      }

      const bool observed_exit = available_bonus > 0.0 &&
          ros::Time::now().toSec() + exit_probe_reserve_s < deadline &&
          has_observed_exit(tail, look_yaw);
      exit_passes += observed_exit;
      const double candidate_score = base_score + (observed_exit ? exit_bonus : 0.0);
      if (candidate_score <= best_score)
        return;
      best_has_exit = observed_exit;
      best_score = candidate_score;
      result.trajectory = solution;
      result.cost = cost;
      result.yaw = yaw;
      result.look_yaw = look_yaw;
      result.progress = progress;
      result.obstacle_approach = obstacle_approach;
      result.lateral = lateral;
      result.terminal = terminal;
      if (teacher_record_enabled_)
        result.planes = ploy_traj_opt_->getControlPoints();
    };

    // Close to the final goal, the direct rest-to-rest trajectory fits in
    // the same search range. Check it with the same full observation gate.
    if (allow_final_goal && goal_distance <= kShortRecoveryDistanceM &&
        ros::Time::now().toSec() < deadline)
      consider_endpoint(goal, goal_bearing.norm() > 1e-6
                                 ? std::atan2(goal_bearing.y(), goal_bearing.x()) : heading,
                        false, goal_distance <= mapless_terminal_recovery_max_m_);


    // Try tangents to the blocking return, not merely offsets from goal heading.
    // Mix in a vertical parallax proposal on successive failures. Preserve the
    // lateral progress, approach, dynamics, braking and full observation tests.
    if(active128() && retries128 && !std::isfinite(best_score) &&
       have_blocking_hit && goal_bearing.norm()>0.50 && ros::Time::now().toSec()<deadline){
      const Eigen::Vector3d hit128=blocking_witness->obstacle_point-position;
      if(hit128.allFinite() && hit128.head<2>().norm()>1e-6){
        const double normal=std::atan2(hit128.y(),hit128.x());
        const unsigned prior=attempted;
        for(unsigned i=0;i<4 && ros::Time::now().toSec()<deadline;++i){
          const int sign=((i+retries128)%2)?1:-1;
          const double yaw=normal+sign*(0.25*turn+0.12);
          const double length=(retries128%2)?0.16:0.24;
          const double dz=(i<2)?0.0:(((retries128-1)/2)%2?-0.10:0.10);
          const Eigen::Vector3d delta(length*std::cos(yaw),length*std::sin(yaw),dz);
          if(touch_goal && delta.norm()>0.65*goal_distance)continue;
          const Eigen::Vector3d endpoint=position+delta;
          if(mapless_have_lateral_origin_ && (endpoint-mapless_lateral_origin_).norm()<=0.18)continue;
          consider_endpoint(endpoint,yaw,true);
        }
        ROS_INFO("DF_P128_TANGENT attempts=%u feasible=%d",attempted-prior,int(std::isfinite(best_score)));
      }
    }
    if (p127_recover() && failed_here >= 2 && !std::isfinite(best_score) &&
        goal_bearing.norm() > 0.50 && ros::Time::now().toSec() < deadline) {
      const double offsets[] = {1.05,-1.05,1.30,-1.30,1.55,-1.55};
      const double bearing = std::atan2(goal_bearing.y(),goal_bearing.x());
      const unsigned before = attempted;
      for (unsigned i=0; i<6 && ros::Time::now().toSec()<deadline; ++i) {
        const double yaw=bearing+offsets[(failed_here-2+i)%6];
        const double distance=((failed_here-2)/6)%2 ? 0.18 : 0.28;
        if (touch_goal && distance > 0.65*goal_distance) continue;
        const Eigen::Vector3d endpoint=position+distance*Eigen::Vector3d(std::cos(yaw),std::sin(yaw),0);
        if (mapless_have_lateral_origin_ && (endpoint-mapless_lateral_origin_).norm() <= 0.18)
          continue;
        consider_endpoint(endpoint,yaw,true);
      }
      ROS_INFO("DF_P127_SIDE attempts=%u feasible=%d",attempted-before,int(std::isfinite(best_score)));
    }
    for (double yaw : headings)
    {
      for (double distance : {kShortRecoveryDistanceM, 0.45, 0.28, 0.18})
      {
        if (ros::Time::now().toSec() >= deadline)
          return finish();
        if (touch_goal && distance > 0.65 * goal_distance)
          continue;
        consider_endpoint(position + distance * Eigen::Vector3d(std::cos(yaw), std::sin(yaw), 0.0), yaw);
      }
    }
    if (!std::isfinite(best_score) && sensor_failures > 0 &&
        mapless_lateral_recovery_max_m_ > 0.0 && goal_bearing.norm() > 0.50)
    {
      // A side step may reveal a corridor without reducing goal distance.
      // Keep the same full segment verifier and avoid returning to the last
      // lateral movement's origin while still solving around the same area.
      const double goal_yaw = std::atan2(goal_bearing.y(), goal_bearing.x());
      const bool nearby_origin = mapless_have_lateral_origin_ &&
          (position - mapless_lateral_origin_).norm() < 1.0;
      for (double offset : {1.05, -1.05, 1.30, -1.30, 1.55, -1.55})
      {
        const double yaw = goal_yaw + offset;
        const Eigen::Vector3d direction(std::cos(yaw), std::sin(yaw), 0.0);
        for (double fraction : {1.0, 0.70, 0.45})
        {
          if (ros::Time::now().toSec() >= deadline)
            return finish();
          const Eigen::Vector3d endpoint = position + fraction * mapless_lateral_recovery_max_m_ * direction;
          if (!nearby_origin || (endpoint - mapless_lateral_origin_).norm() > 0.18)
            consider_endpoint(endpoint, yaw, true);
        }
      }
    }
    // Advance into the current observation sector once when the ordinary
    // stationary search failed. The same swept-body and braking tests apply.
    if (mapless_forward_viewpoint_ && !std::isfinite(best_score) &&
        sensor_failures > 0 && goal_distance > 1.0 &&
        (!mapless_have_lateral_origin_ || (position - mapless_lateral_origin_).norm() >= 0.65))
    {
      const auto normal_attempts = attempted;
      for (double offset : {0.0, 0.35, -0.35, 0.65, -0.65})
      {
        const double yaw = heading + offset;
        const Eigen::Vector3d direction(std::cos(yaw), std::sin(yaw), 0.0);
        for (double distance : {0.30, 0.20})
        {
          if (ros::Time::now().toSec() >= deadline)
            return finish();
          consider_endpoint(position + distance * direction, yaw, true, false, true);
        }
      }
      ROS_INFO_THROTTLE(1.0, "Mapless forward viewpoint: tried=%u verified=%d",
                        attempted - normal_attempts, std::isfinite(best_score));
    }
    return finish();
  }

  void DiffPlannerManager::rememberMaplessLateralRecovery(const ShortRecovery &recovery)
  {
    if (!recovery.lateral)
      return;
    const auto &active = traj_.local_traj;
    mapless_lateral_origin_ = active.traj.getPos(0.0);
    mapless_have_lateral_origin_ = true;
    const double distance = (active.traj.getPos(active.duration) - mapless_lateral_origin_).norm();
    ROS_INFO("Mapless lateral observation committed: trajectory_id=%d distance=%.3fm progress=%.3fm",
             active.traj_id, distance, recovery.progress);
  }

  bool DiffPlannerManager::commitMaplessShortRecovery(const Eigen::Matrix3d &start,
                                                    const Eigen::Vector3d &goal,
                                                    const bool observation_look_supported)
  {
diag::Plan fallback132(2,0);
Outer130 outer130; Timer130 timer130("standalone_recovery");

    if (!mapless_mode_ || !mapless_emergency_hold_latched_ || !shortObservationEnabledInTrial())
      return false;
    ShortRecovery result;
    const ros::WallTime wall_start = ros::WallTime::now();
    ploy_traj_opt_->setIfTouchGoal(false);
    // Near the final goal, prioritize the ordinary direct/rest-to-rest finish.
    const auto *look_probe = (goal - start.col(0)).norm() > kShortRecoveryDistanceM
        ? recentMaplessBrakingProbe(observation_look_supported) : nullptr;

    Guard128 guard(arm128()!="control");
    double budget_left128=0.65;
    if(arm128()!="control"){
      const double now=ros::WallTime::now().toSec();
      const bool chained=returned128>=0 && now>=returned128 && now-returned128<0.05;
      if(!chained) started128=now;
      returned128=-1.0;
      budget_left128=0.19-(now-started128);
      if(budget_left128<0.035){
        ROS_INFO("DF_P128_YIELD chained=%d elapsed_ms=%.2f",int(chained),1000*(now-started128));
        started128=-1.0;
        return false;
      }
    }
    const bool solved = solveMaplessShortRecovery(start, goal, goal, true,
                                                ros::Time::now().toSec() + budget_left128, result, true, nullptr, look_probe);
    bool ends_at_goal = false;
    if (solved)
    {
      const auto trajectory = result.trajectory.getTraj();
      ends_at_goal = (trajectory.getPos(trajectory.getTotalDuration()) - goal).norm() < 1e-2;
    }
    const bool accepted = solved && setLocalTrajFromOpt(result.trajectory, ends_at_goal, 0.0, true,
                                                       nullptr, false, 0.0, result.look_yaw);
    ROS_INFO("Mapless handoff: source=short_recovery_first accepted=%d trajectory_id=%d wall_ms=%.3f",
             accepted, accepted ? traj_.local_traj.traj_id : 0,
             (ros::WallTime::now() - wall_start).toSec() * 1000.0);
    if (accepted)
    {
      mapless_viewpoint_active_ = !ends_at_goal;
      mapless_route_prefix_active_ = false;
      rememberMaplessLateralRecovery(result);
    }
    if (accepted && std::isfinite(result.look_yaw))
      ROS_INFO("Mapless committed moving observation: yaw=%.3f trajectory_id=%d",
               result.look_yaw, traj_.local_traj.traj_id);
    return accepted;
  }

  void DiffPlannerManager::updateMaplessSpeedLimit(const MaplessBrakingPreview &preview, bool verified)
  {
    if (!preview.checked)
      return;
    const bool fresh_scan = preview.scan_stamp > mapless_adaptive_scan_stamp_;
    if (fresh_scan)
      mapless_adaptive_scan_stamp_ = preview.scan_stamp;
    if (std::isfinite(preview.speed_limit))
    {
      mapless_adaptive_speed_limit_ = std::min(mapless_adaptive_speed_limit_, std::max(0.30, preview.speed_limit));
      mapless_adaptive_clear_scans_ = 0;
    }
    else if (!verified)
      mapless_adaptive_clear_scans_ = 0;
    else if (fresh_scan && std::isfinite(mapless_adaptive_speed_limit_) &&
             ++mapless_adaptive_clear_scans_ >= 3)
    {
      mapless_adaptive_speed_limit_ += 0.15;
      if (mapless_adaptive_speed_limit_ >= pp_.max_vel_)
        mapless_adaptive_speed_limit_ = std::numeric_limits<double>::infinity();
    }
  }

  bool DiffPlannerManager::reboundReplan(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt,
      const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
      const bool flag_randomPolyTraj, const bool touch_goal,
      const double planned_switch_time, double *observation_yaw,
      const bool observation_continuation, const bool observation_look_supported, const bool early_side_gate)
  {
diag::Plan plan132(observation_continuation,start_vel.norm());
    GuideDecision proposal;
Outer130 main130;

    if (observation_yaw)
      *observation_yaw = std::numeric_limits<double>::quiet_NaN();
    const ros::WallTime replan_wall_start = ros::WallTime::now();
    const bool stationary128=arm128()!="control" && planned_switch_time==0.0 && start_vel.norm()<0.10;
    started128=stationary128?replan_wall_start.toSec():-1.0;
    returned128=-1.0;
    Clock128 capture128{stationary128};
    Guard128 guard(stationary128);
    double ray128=0,odom128=0;
    {
      std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
      if(!mapless_ray_history_.empty()) ray128=mapless_ray_history_.back()->stamp;
      odom128=neural_odom_stamp_;
    }
    const double now128=ros::Time::now().toSec();
    ROS_INFO("DF_P128_ENTRY rolling=%d switch=%d ray_ms=%.3f odom_ms=%.3f lead_ms=%.3f x=%.4f y=%.4f z=%.4f speed=%.4f",
      int(observation_continuation),int(planned_switch_time>0),
      ray128>0?(now128-ray128)*1000:-1,odom128>0?(now128-odom128)*1000:-1,
      planned_switch_time>0?(planned_switch_time-now128)*1000:0,
      start_pt.x(),start_pt.y(),start_pt.z(),start_vel.norm());
    const bool first_trajectory = !startup_trajectory_published_;
    const auto initial_inference_calls = neural_inference_calls_;
    const struct ReplanTimer
    {
      bool enabled;
      ros::WallTime start;
      const double &switch_wait_s;
      ~ReplanTimer()
      {
        if (enabled)
        {
          const double total_s = (ros::WallTime::now() - start).toSec();
          ROS_DEBUG("DF_BENCH stage=local_replan ms=%.4f compute_ms=%.4f", total_s * 1000.0,
                   std::max(0.0, total_s - switch_wait_s) * 1000.0);
        }
      }
    } replan_timer{mapless_benchmark_timing_, replan_wall_start, mapless_switch_wait_s_};
    mapless_switch_wait_s_ = 0.0;
    ros::Time t_start = ros::Time::now();
    const double plan_stamp_sec = t_start.toSec();
    if (mapless_route_intent_active_)
    {
      const double passed_distance =
          (start_pt - mapless_route_intent_obstacle_).dot(mapless_route_intent_tangent_);
      const bool passed_obstacle = mapless_route_intent_has_exit_
          ? (start_pt - mapless_route_intent_exit_).dot(mapless_route_intent_tangent_) >= -0.15
          : passed_distance > 0.5 * mapless_body_x_ + mapless_clearance_ + 0.20;
      const bool intent_expired = plan_stamp_sec < mapless_route_intent_stamp_ ||
          plan_stamp_sec - mapless_route_intent_stamp_ > 8.0;
      if (passed_obstacle || intent_expired)
      {
        ROS_INFO("Mapless route-side intent cleared: passed=%d expired=%d along=%.2fm",
                 passed_obstacle, intent_expired, passed_distance);
        mapless_cleared_corridor_ |= passed_obstacle && mapless_route_intent_has_exit_;
        mapless_route_intent_active_ = false;
        mapless_route_intent_has_exit_ = false;
      }
    }
    if (mapless_ring_approach_attempted_)
    {
      Eigen::Vector2d route_direction = (local_target_pt - start_pt).head<2>();
      if (route_direction.norm() > 1e-3)
      {
        route_direction.normalize();
        const double passed_distance =
            (start_pt - mapless_ring_approach_center_).head<2>().dot(route_direction);
        const bool passed_ring = passed_distance >
            0.5 * mapless_body_x_ + mapless_clearance_ + 0.20;
        const bool attempt_expired = plan_stamp_sec < mapless_ring_approach_attempt_stamp_ ||
            plan_stamp_sec - mapless_ring_approach_attempt_stamp_ > 8.0;
        if (passed_ring || attempt_expired)
        {
          ROS_INFO("Mapless ring approach memory cleared: passed=%d expired=%d along=%.2fm",
                   passed_ring, attempt_expired, passed_distance);
          mapless_ring_approach_attempted_ = false;
        }
      }
    }
    // Spend the available rolling-replan interval on candidate repair. The
    // previous fixed 0.18 s cutoff often expired before the second obstacle
    // could be processed, even though the active trajectory was still valid
    // through the predicted handoff. Never search beyond that handoff.

    const bool budget128=arm128()!="control" && planned_switch_time==0.0 && start_vel.norm()<0.10;
    const double kMaplessCandidateSearchBudgetSec = budget128 ? 0.19 : 0.65;
    const double mapless_candidate_deadline = planned_switch_time > 0.0
        ? std::min(plan_stamp_sec + kMaplessCandidateSearchBudgetSec,
                   planned_switch_time - 0.05)
        : plan_stamp_sec + kMaplessCandidateSearchBudgetSec;
    ros::Duration t_init, t_opt;

    poly_traj::MinJerkOpt initMJO;
    poly_traj::MinJerkOpt best_MJO;
    ConstraintPoints initial_constraint_labels, final_constraint_labels;
    MaplessVerificationTrace learned_verification;
    MaplessVerificationFailure learned_verification_failure;
    MaplessVerificationFailure deferred_route_failure;
    poly_traj::Trajectory recorded_learned_candidate;
    poly_traj::Trajectory recorded_previous_trajectory;
    int recorded_previous_trajectory_id = -1;
    double recorded_previous_trajectory_start = 0.0;
    const double lateral_ceiling = std::max(mapless_route_ceiling_m_, start_pt.z());
    MaplessActivationTrace activation_trace;
    ploy_traj_opt_->beginTeacherStageRecording(teacher_record_enabled_ && teacher_stage_record_enabled_);

    const std::uint64_t record_id = teacher_replan_id_++;
    bool initial_labels_ready = false, final_labels_ready = false;
    bool has_network_guidance = false;
    bool network_unavailable = false;
    std::string initial_map_check_status = "not_run";
    std::string initial_constraint_source = "none", final_constraint_source = "none";
    auto publish_teacher_record = [&](const std::string &status,
                                      const bool has_initial,
                                      const bool has_teacher,
                                      const double cost)
    {
      if (!teacher_record_enabled_)
        return;
      std::ostringstream json;
      json << std::setprecision(17)
           << "{\"schema_version\":" << (teacher_stage_record_enabled_ ? 4 : 3)
           << ",\"scene_id\":\"" << jsonEscape(teacher_scene_id_)
           << "\",\"sample_id\":\"" << jsonEscape(teacher_scene_id_) << ":" << record_id
           << "\",\"replan_id\":" << record_id
           << ",\"plan_stamp_sec\":" << plan_stamp_sec
           << ",\"drone_id\":" << pp_.drone_id
           << ",\"status\":\"" << status << "\""
           << ",\"start_position\":";
      appendVec3Json(json, start_pt);
      json << ",\"start_velocity\":";
      appendVec3Json(json, start_vel);
      json << ",\"start_acceleration\":";
      appendVec3Json(json, start_acc);
      json << ",\"local_target_position\":";
      appendVec3Json(json, local_target_pt);
      json << ",\"local_target_velocity\":";
      appendVec3Json(json, local_target_vel);
      json << ",\"local_target_acceleration\":[0,0,0]"
           << ",\"poly_init\":" << (flag_polyInit ? "true" : "false")
           << ",\"random_poly_init\":" << (flag_randomPolyTraj ? "true" : "false")
           << ",\"touch_goal\":" << (touch_goal ? "true" : "false")
           << ",\"init_ms\":" << t_init.toSec() * 1000.0
           << ",\"optimize_ms\":" << t_opt.toSec() * 1000.0
           << ",\"optimizer_cost\":" << cost
           << ",\"has_initial\":" << (has_initial ? "true" : "false")
           << ",\"has_teacher\":" << (has_teacher ? "true" : "false");
      json << ",\"expert_settings\":{\"optimizer\":\"" << jsonEscape(ploy_traj_opt_->name())
           << "\",\"multitopology\":" << (pp_.use_multitopology_trajs ? "true" : "false")
           << ",\"mapless_pointcloud\":" << (mapless_mode_ ? "true" : "false")
           << ",\"map_resolution_m\":" << (grid_map_ ? grid_map_->getResolution() : -1.0)
           << ",\"map_inflation_m\":" << teacher_map_inflation_
           << ",\"obstacle_clearance_m\":" << teacher_obstacle_clearance_
           << ",\"obstacle_clearance_soft_m\":" << teacher_obstacle_clearance_soft_ << '}';
      json << ",\"initial_map_check_status\":\""
           << jsonEscape(initial_map_check_status) << "\""
           << ",\"initial_constraint_status\":\""
           << jsonEscape(initial_map_check_status) << "\""
           << ",\"initial_constraint_source\":\"" << jsonEscape(initial_constraint_source) << "\""
           << ",\"final_constraint_source\":\"" << jsonEscape(final_constraint_source) << "\"";
      if (initial_labels_ready || final_labels_ready)
        json << ",\"cps_num_pre_piece\":" << ploy_traj_opt_->get_cps_num_prePiece_();
      if (initial_labels_ready)
      {
        json << ',';
        appendAStarConstraintLabelsJson(json, mapless_mode_ ? "learned_initial_constraints" : "astar_initial_constraints", initial_constraint_labels);
      }
      if (final_labels_ready)
      {
        json << ',';
        appendAStarConstraintLabelsJson(json, mapless_mode_ ? "learned_final_constraints" : "astar_final_constraints", final_constraint_labels);
      }
      if (has_initial)
      {
        json << ',';
        appendTrajectoryJson(json, "initial", initMJO);
      }
      if (has_teacher)
      {
        json << ',';
        appendTrajectoryJson(json, "teacher", best_MJO);
      }
      if (learned_verification.now > 0.0)
      {
        const auto append_stamps = [&](const std::vector<double> &stamps) {
          json << '[';
          for (std::size_t i = 0; i < stamps.size(); ++i)
          {
            if (i) json << ',';
            json << stamps[i];
          }
          json << ']';
        };
        json << ",\"mapless_replay\":{\"version\":2,\"now\":" << learned_verification.now
             << ",\"start_time\":" << learned_verification.start_time
             << ",\"candidate_budget_s\":" << mapless_candidate_deadline - plan_stamp_sec
             << ",\"planned_switch_time\":" << planned_switch_time
             << ",\"emergency_hold\":" << (learned_verification.emergency_hold ? "true" : "false")
             << ",\"route_ceiling\":";
        if (std::isfinite(lateral_ceiling)) json << lateral_ceiling;
        else json << "null";
        json << ",\"command\":[" << learned_verification.command_stamp << ','
             << learned_verification.command_yaw << ',' << learned_verification.command_rate << ']'
             << ",\"failure\":\"" << jsonEscape(learned_verification_failure.reason
                    ? learned_verification_failure.reason : "") << '"'
             << ",\"live_trajectory_accepted\":" << (has_teacher ? "true" : "false")
             << ",\"failure_time_s\":" << learned_verification_failure.time_sec
             << ",\"ray_stamps\":";
        append_stamps(learned_verification.ray_stamps);
        json << ",\"odom_stamps\":";
        append_stamps(learned_verification.odom_stamps);
        const auto append_verification = [&](const MaplessVerificationTrace &trace) {
          json << "{\"now\":" << trace.now << ",\"start_time\":" << trace.start_time
               << ",\"emergency_hold\":" << (trace.emergency_hold ? "true" : "false")
               << ",\"command\":[" << trace.command_stamp << ',' << trace.command_yaw << ','
               << trace.command_rate << "],\"ray_stamps\":";
          append_stamps(trace.ray_stamps);
          json << ",\"odom_stamps\":";
          append_stamps(trace.odom_stamps);
          json << '}';
        };
        json << ",\"activation\":{\"attempted\":" << (activation_trace.attempted ? "true" : "false")
             << ",\"old_prefix_checked\":" << (activation_trace.old_prefix_checked ? "true" : "false")
             << ",\"old_prefix_passed\":" << (activation_trace.old_prefix_passed ? "true" : "false")
             << ",\"candidate_checked\":" << (activation_trace.candidate_checked ? "true" : "false")
             << ",\"candidate_passed\":" << (activation_trace.candidate_passed ? "true" : "false")
             << ",\"committed\":" << (activation_trace.committed ? "true" : "false")
             << ",\"planned_switch_time\":" << activation_trace.planned_switch_time
             << ",\"first_schedule_check_time\":" << activation_trace.first_schedule_check_time
             << ",\"validation_start_time\":" << activation_trace.validation_start_time
             << ",\"activation_time\":" << activation_trace.activation_time
             << ",\"old_prefix_from\":" << activation_trace.old_prefix_from
             << ",\"old_prefix_horizon\":" << activation_trace.old_prefix_horizon
             << ",\"pva_delta\":[" << activation_trace.position_delta << ','
             << activation_trace.velocity_delta << ',' << activation_trace.acceleration_delta
             << "],\"old_prefix\":";
        append_verification(activation_trace.old_prefix);
        json << ",\"candidate\":";
        append_verification(activation_trace.candidate);
        json << '}';
        if (recorded_learned_candidate.getPieceNum() > 0)
        {
          json << ',';
          appendTrajectoryJson(json, "learned_candidate", recorded_learned_candidate);
        }
        if (recorded_previous_trajectory_id >= 0)
        {
          json << ",\"previous_trajectory_id\":" << recorded_previous_trajectory_id;
          if (recorded_previous_trajectory.getPieceNum() > 0)
          {
            json << ",\"previous_trajectory_start_time\":" << recorded_previous_trajectory_start << ',';
            appendTrajectoryJson(json, "previous_trajectory", recorded_previous_trajectory);
            if (planned_switch_time > 0.0)
            {
              const double previous_t = planned_switch_time - recorded_previous_trajectory_start;
              if (previous_t >= 0.0 && previous_t <= recorded_previous_trajectory.getTotalDuration())
              {
                json << ",\"previous_state_at_switch\":{\"position\":";
                appendVec3Json(json, recorded_previous_trajectory.getPos(previous_t));
                json << ",\"velocity\":";
                appendVec3Json(json, recorded_previous_trajectory.getVel(previous_t));
                json << ",\"acceleration\":";
                appendVec3Json(json, recorded_previous_trajectory.getAcc(previous_t));
                json << '}';
              }
            }
            if (activation_trace.activation_time > 0.0)
            {
              const double previous_t = activation_trace.activation_time - recorded_previous_trajectory_start;
              if (previous_t >= 0.0 && previous_t <= recorded_previous_trajectory.getTotalDuration())
              {
                json << ",\"previous_state_at_activation\":{\"position\":";
                appendVec3Json(json, recorded_previous_trajectory.getPos(previous_t));
                json << ",\"velocity\":";
                appendVec3Json(json, recorded_previous_trajectory.getVel(previous_t));
                json << ",\"acceleration\":";
                appendVec3Json(json, recorded_previous_trajectory.getAcc(previous_t));
                json << '}';
              }
            }
          }
        }
        json << '}';
      }
      if (teacher_stage_record_enabled_)
      {
        const auto &stages = ploy_traj_opt_->getTeacherStages();
        json << ",\"teacher_stage_trace\":{\"contract\":\"mocha_construction_stage_trace_v1\""
             << ",\"astar_route_trace_contract\":\"mocha_astar_routes_v1\""
             << ",\"recording_error\":" << (ploy_traj_opt_->teacherStageError() ? "true" : "false")
             << ",\"dropped_events\":" << ploy_traj_opt_->teacherStagesDropped()
             << ",\"anchor_semantics\":\"inflated_voxel_boundary_not_raw_obstacle_surface\""
             << ",\"sensor_policy\":\"bag_causal_alignment_required_not_frozen_sensor_snapshot\""
             << ",\"events\":[";
        for (std::size_t i = 0; i < stages.size(); ++i)
        {
          const auto &stage = stages[i];
          if (i) json << ',';
          json << "{\"event_id\":" << i << ",\"solve_id\":" << stage.solve_id
               << ",\"inner_id\":" << stage.inner_id << ",\"kind\":\"" << stage.kind
               << "\",\"result_code\":" << stage.result_code
               << ",\"source_stamp_sec\":" << stage.source_stamp_sec
               << ",\"record_stamp_sec\":" << stage.stamp_sec << ',';
          appendTrajectoryJson(json, "source_trajectory", stage.trajectory);
          json << ',';
          appendAStarConstraintLabelsJson(json, "constraints_before", stage.constraints_before);
          json << ',';
          appendAStarConstraintLabelsJson(json, "constraints_after", stage.constraints_after);
          json << ",\"open_collision_interval\":"
               << (stage.open_collision_interval ? "true" : "false")
               << ",\"astar_segments\":[";
          for (std::size_t segment_id = 0; segment_id < stage.astar_segments.size(); ++segment_id)
          {
            if (segment_id) json << ',';
            const auto &segment = stage.astar_segments[segment_id];
            json << "{\"entry_query\":" << segment.entry_query
                 << ",\"exit_query\":" << segment.exit_query << ",\"path\":[";
            for (std::size_t p = 0; p < segment.path.size(); ++p)
            {
              if (p) json << ',';
              appendVec3Json(json, segment.path[p]);
            }
            json << "],\"plane_refs\":[";
            for (std::size_t p = 0; p < segment.plane_refs.size(); ++p)
            {
              if (p) json << ',';
              json << '[' << segment.plane_refs[p].first << ',' << segment.plane_refs[p].second << ']';
            }
            json << "]}";
          }
          json << ']';
          json << '}';
        }
        json << "]}";
      }
      json << '}';
      std_msgs::String msg;
      msg.data = json.str();
      teacher_record_pub_.publish(msg);
    };

    static int count = 0;
    cout << "\033[47;30m\n[" << t_start << "] Drone " << pp_.drone_id << " Replan " << count++ << "\033[0m" << endl;
    // cout.precision(3);
    // cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
    //      << endl;
    // if ((start_pt - local_target_pt).norm() < 0.2)
    //   cout << "Close to goal" << endl;

    /*** STEP 1: INIT ***/
    ploy_traj_opt_->setIfTouchGoal(touch_goal);
    double ts = pp_.polyTraj_piece_length / pp_.max_vel_;

    if (!computeInitState(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
                          flag_polyInit, flag_randomPolyTraj, ts, initMJO, planned_switch_time))
    {
      publish_teacher_record("compute_init_failed", false, false, -1.0);
      return false;
    }

    Eigen::MatrixXd cstr_pts = initMJO.getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
    vector<std::pair<int, int>> segments;
    TrajectoryOptimizer::CHK_RET initial_constraint_result = TrajectoryOptimizer::CHK_RET::ERR;
    const auto optimize_from_seed = [&](const poly_traj::Trajectory &seed, double &cost) {
      const int pieces = seed.getPieceNum();
      const Eigen::MatrixXd positions = seed.getPositions();
      Eigen::Matrix3d head, tail;
      head << seed.getJuncPos(0), seed.getJuncVel(0), seed.getJuncAcc(0);
      tail << seed.getJuncPos(pieces), seed.getJuncVel(pieces), seed.getJuncAcc(pieces);
      return ploy_traj_opt_->optimizeTrajectory(head, tail, positions.middleCols(1, pieces - 1),
                                                seed.getDurations(), cost);
    };
    bool use_nominal_candidate = false;
    bool use_deferred_candidate = false;
    bool use_overhead_candidate = false;
    bool use_ring_vertical_candidate = false;
    bool use_ring_candidate = false;
    bool use_ring_approach = false;
    bool use_learned_prefix = false;
    bool faster_learned_entry = false;
    bool have_ring_approach_fallback = false;
    poly_traj::MinJerkOpt ring_approach_fallback;
    ConstraintPoints ring_approach_labels;
    double ring_approach_cost = 0.0;
    ObservedRing fitted_ring;
    bool pending_route_intent = false;
    bool pending_intent_has_exit = false;
    Eigen::Vector3d pending_intent_obstacle = Eigen::Vector3d::Zero();
    Eigen::Vector3d pending_intent_tangent = Eigen::Vector3d::UnitX();
    Eigen::Vector3d pending_intent_side = Eigen::Vector3d::Zero();
    Eigen::Vector3d pending_intent_exit = Eigen::Vector3d::Zero();
    MaplessCollisionWitness nominal_witness;
    MaplessVerificationFailure nominal_failure;
    poly_traj::Trajectory nominal_seed;
    Eigen::MatrixXd nominal_queries;
    ConstraintPoints learned_constraints;
    std::vector<ConstraintPoints> alternate_learned_constraints;
    std::vector<Eigen::Vector3d> world_guide;
    const char *cache_flag = std::getenv("DF_GUIDE_CACHE");
    const bool cache_guides = cache_flag && std::strcmp(cache_flag, "1") == 0;
    bool guide_reused = false;
    bool initial_guide_verified = false;
    poly_traj::Trajectory column_entry_candidate;
    bool used_column_entry = false;
    const char *column_guide = std::getenv("DF_COLUMN_GUIDE");
    const bool near_entry_guide = column_guide && std::strcmp(column_guide, "entry") == 0;
    const char *guide_retry_flag = std::getenv("DF_GUIDED_ENTRY_RETRY");
    const bool guide_retry_enabled = guide_retry_flag && std::strcmp(guide_retry_flag, "1") == 0;
    const char *speed_release_flag = std::getenv("DF_FRESH_SPEED_RELEASE");
    const bool speed_release_enabled = speed_release_flag && std::strcmp(speed_release_flag, "1") == 0;
    const char *entry_flag = std::getenv("DF_OBSERVED_ENTRY");
    const bool observed_entry_enabled = entry_flag && std::strcmp(entry_flag, "1") == 0;
    const char *shadow_flag = std::getenv("DF_OBSERVED_ENTRY_SHADOW");
    const bool observed_entry_shadow = shadow_flag && std::strcmp(shadow_flag, "1") == 0;
    bool used_observed_entry = false;
    bool used_guide_retry = false;
    poly_traj::Trajectory continuous_bend_candidate;
    double teacher_cost = -1.0;
    const char *margin_trial = std::getenv("DF_HANDOFF_MARGIN_TRIAL");
    const bool compare_handoff = margin_trial && std::strcmp(margin_trial, "1") == 0;
    const bool preparing_moving_candidate = mapless_pipelined_replan_ && planned_switch_time > 0.0;
    const char *clear_handoff_trial = std::getenv("DF_CLEAR_HANDOFF");
    const bool allow_clear_handoff = mapless_mode_ && observation_continuation &&
        preparing_moving_candidate && !touch_goal && !mapless_emergency_hold_latched_ &&
        !mapless_ring_approach_active_ && clear_handoff_trial &&
        std::strcmp(clear_handoff_trial, "1") == 0;
    const double braking_preview_s = mapless_rolling_entry_trial_ && observation_continuation
        ? 2.0 * mapless_observation_max_age_ : 0.0;
    if (mapless_mode_ && mapless_route_reuse_trial_ && mapless_deferred_route_stamp_ > 0.0 &&
        (observation_continuation || mapless_emergency_hold_latched_ || maplessObservationApproachActive()) &&
        ros::Time::now().toSec() + 0.035 < mapless_candidate_deadline)
    {
      Eigen::Matrix3d head;
      head << start_pt, start_vel, start_acc;
      if (rebuildDeferredMaplessRoute(head, local_target_pt, touch_goal, best_MJO))
      {
        MaplessCollisionWitness hit;
        bool blocked_return = false;
        const auto route = best_MJO.getTraj();
        const double now = ros::Time::now().toSec();
        const double horizon = mapless_emergency_hold_latched_ ? route.getTotalDuration()
            : mapless_verification_horizon_ + mapless_replan_period_s_;
        use_deferred_candidate = verifyMaplessTrajectory(route, std::max(now, planned_switch_time), 0.0,
            horizon, false, &blocked_return, &hit, false, &deferred_route_failure, nullptr,
            false, true, braking_preview_s,
            std::numeric_limits<double>::quiet_NaN(), nullptr, preparing_moving_candidate);
        if (use_deferred_candidate)
        {
          initial_constraint_result = TrajectoryOptimizer::CHK_RET::OBS_FREE;
          initial_map_check_status = "deferred_route_sensor_verified";
          ROS_INFO("Mapless refreshed the deferred route from the current switch state");
        }
        else
        {
          if (hit.valid || blocked_return)
            mapless_deferred_route_stamp_ = 0.0;
          ROS_INFO_THROTTLE(0.5, "Mapless deferred route recheck failed: %s",
                            deferred_route_failure.reason ? deferred_route_failure.reason : "unspecified");
        }
      }
    }
    // An observation handoff cannot publish the nominal fast path. Give its
    // learned replan the time that this unusable solve would have consumed.
    if (mapless_mode_ && !use_deferred_candidate &&
        !(preparing_moving_candidate && observation_continuation))
    {
      ploy_traj_opt_->setMaplessRouteCeiling(lateral_ceiling);
      // Look for known hits one replan ahead before skipping neural guidance.
      // Ray coverage is still required only for the rolling execution window.
      ConstraintPoints nominal_constraints;
      nominal_constraints.resize_cp(cstr_pts.cols());
      nominal_constraints.points = cstr_pts;
      ploy_traj_opt_->setConstraintPoints(nominal_constraints);
      const ros::Time nominal_solve_start = ros::Time::now();
      double nominal_cost;
      const bool nominal_solved = optimize_from_seed(initMJO.getTraj(), nominal_cost);
      t_opt += ros::Time::now() - nominal_solve_start;
      if (nominal_solved)
      {
        const auto &nominal = ploy_traj_opt_->getMinJerkOpt();
        const auto nominal_traj = nominal.getTraj();
        const double verification_horizon = mapless_emergency_hold_latched_
            ? nominal_traj.getTotalDuration() : mapless_verification_horizon_ + mapless_replan_period_s_;
        use_nominal_candidate = verifyMaplessTrajectory(
            nominal_traj, ros::Time::now().toSec(), 0.0, verification_horizon, false,
            nullptr, &nominal_witness, false, (observation_yaw || observed_entry_enabled) ? &nominal_failure : nullptr,
            teacher_record_enabled_ ? &learned_verification : nullptr, false, touch_goal) &&
            staysBelowRouteCeiling(nominal_traj, 0.0, lateral_ceiling);
        if (nominal_witness.valid)
        {
          nominal_seed = nominal_traj;
          nominal_queries = nominal.getInitConstraintPoints(getCpsNumPrePiece());
          if (!touch_goal && nominal_witness.trajectory_time_sec > mapless_verification_horizon_)
            ROS_INFO("Mapless skipped nominal fast path: observed obstacle at t=%.3fs beyond the %.3fs prefix",
                     nominal_witness.trajectory_time_sec, mapless_verification_horizon_);
        }
        // During an observation move, an ordinary unguided replan can
        // repeatedly approach the same obstruction and trigger another stop.
        use_nominal_candidate = use_nominal_candidate && !observation_continuation;
        // Simulation-only switch arbitration. Compare the paths at the same
        // spatial progress past the switch, rather than at matching timestamps.
        if (early_side_gate && use_nominal_candidate && !touch_goal)
        {
          const auto &active = traj_.local_traj;
          const double offset = planned_switch_time - active.start_time;
          if (offset >= 0.0 && active.duration > offset + 0.35 &&
              maplessUnfinishedBypass(start_pt, plan_stamp_sec, active.traj_id))
          {
            const auto side = mapless_route_intent_side_;
            const auto forward = mapless_route_intent_tangent_;
            const auto lateral_at = [&](const poly_traj::Trajectory &path, double begin,
                                        double station, double &lateral) {
              const double end = std::min(path.getTotalDuration(), begin + 1.8);
              Eigen::Vector3d prev = path.getPos(begin);
              double along_prev = (prev - start_pt).dot(forward);
              for (double t = std::min(end, begin + 0.04); t > begin; t = std::min(end, t + 0.04))
              {
                const Eigen::Vector3d pt = path.getPos(t);
                const double along = (pt - start_pt).dot(forward);
                if (along_prev < station && along >= station)
                {
                  const double ratio = (station - along_prev) / (along - along_prev);
                  lateral = (prev + ratio * (pt - prev) - start_pt).dot(side);
                  return true;
                }
                if (t >= end)
                  break;
                along_prev = along;
                prev = pt;
              }
              return false;
            };
            double departure = 0.0;
            int matches = 0;
            for (double station : {0.30, 0.60, 0.90, 1.20})
            {
              double old_lateral, new_lateral;
              if (lateral_at(active.traj, offset, station, old_lateral) &&
                  lateral_at(nominal_traj, 0.0, station, new_lateral))
              {
                ++matches;
                departure = std::max(departure, old_lateral - new_lateral);
              }
            }
            bool veto = false;
            const double now = ros::Time::now().toSec();
            MaplessVerificationFailure old_failure;
            if (matches >= 1 && departure >= 0.24)
            {
              const double now_t = std::max(0.0, now - active.start_time);
              const double hold_until = offset + 0.12;
              // If we discard the early candidate, the old path must still
              // cover the normal replanning window and its braking envelope.
              veto = active.duration >= hold_until + 0.08 && hold_until > now_t &&
                  verifyMaplessTrajectory(active.traj, active.start_time, now_t,
                      hold_until - now_t, true, nullptr, nullptr, true, &old_failure,
                      nullptr, true);
            }
            ROS_INFO("DF_EARLY_SIDE_GATE id=%d matched=%d lateral_m=%.3f veto=%d reason=%s",
                     active.traj_id, matches, departure, veto,
                     old_failure.reason ? old_failure.reason : "none");
            if (veto)
              return false;  // Regular replanning and the safety timer remain active.
          }
        }
        if (use_nominal_candidate)
        {
          best_MJO = nominal;
          teacher_cost = nominal_cost;
          initial_constraint_result = TrajectoryOptimizer::CHK_RET::OBS_FREE;
          initial_map_check_status = "nominal_candidate_sensor_verified";
          if (teacher_record_enabled_)
          {
            initial_constraint_labels = nominal_constraints;
            final_constraint_labels = ploy_traj_opt_->getControlPoints();
            initial_labels_ready = final_labels_ready = true;
            initial_constraint_source = "nominal_no_planes";
            final_constraint_source = "nominal_optimizer_result";
          }
        }
      }
    }
    if (mapless_mode_ && mapless_geometry_detours_ && !observation_continuation &&
        !use_deferred_candidate && !use_nominal_candidate && nominal_witness.valid)
    {
      const ros::Time ring_start = ros::Time::now();
      const bool continuing_bypass = mapless_route_intent_has_exit_ &&
          (nominal_witness.obstacle_point - mapless_route_intent_obstacle_).norm() <= 0.95;
      use_ring_candidate = planObservedRing(nominal_seed, nominal_witness,
                                            mapless_candidate_deadline,
                                            !observation_continuation && !touch_goal &&
                                                !mapless_ring_approach_active_ && !continuing_bypass,
                                            best_MJO, teacher_cost, use_ring_approach, fitted_ring);
      t_opt += ros::Time::now() - ring_start;
      if (use_ring_candidate && use_ring_approach)
      {
        // Keep an observation-only approach as a fallback. A verified route
        // past the obstruction can finish the bypass without stopping here.
        have_ring_approach_fallback = true;
        ring_approach_fallback = best_MJO;
        ring_approach_cost = teacher_cost;
        if (teacher_record_enabled_)
          ring_approach_labels = ploy_traj_opt_->getControlPoints();
        use_ring_candidate = use_ring_approach = false;
      }
      if (use_ring_candidate)
      {
        initial_constraint_result = TrajectoryOptimizer::CHK_RET::OBS_FREE;
        initial_map_check_status = "observed_ring_candidate_sensor_verified";
        if (teacher_record_enabled_)
        {
          final_constraint_labels = ploy_traj_opt_->getControlPoints();
          final_labels_ready = true;
          final_constraint_source = use_ring_approach ? "observed_ring_approach" : "observed_ring_channel";
        }
      }
    }
    if (mapless_mode_ && !use_deferred_candidate && !use_nominal_candidate && !use_ring_candidate)
    {
      // Reserve time before the candidate deadline for geometry, braking or
      // recovery. A dropped request supplies no plane and no safety evidence.
      const double remaining = mapless_candidate_deadline - ros::Time::now().toSec();
      const double recovery_reserve = preparing_moving_candidate && observation_continuation
          ? std::min(0.022, 0.28 * std::max(0.0, remaining))
          : std::min(0.08, 0.5 * std::max(0.0, remaining));
      const auto network_start = ros::WallTime::now();
      below_route_gate = false;
      const auto infer_begin = ros::WallTime::now();
      NeuralConstraintStatus inference_status = buildNeuralConstraints(
          initMJO.getTraj(), cstr_pts, start_pt, learned_constraints, alternate_learned_constraints, world_guide,
          plan_stamp_sec, touch_goal,
          mapless_candidate_deadline - recovery_reserve, cache_guides, guide_reused);
      if (offline_) offline_->inference_ms=(ros::WallTime::now()-infer_begin).toSec()*1000;
      if (mapless_benchmark_timing_)
        ROS_DEBUG("DF_BENCH stage=%s ms=%.3f budget_ms=%.3f observation_move=%d",
                     (guide_reused ? "cached_guide_prepare" : "network_prepare_and_request"),
                 (ros::WallTime::now() - network_start).toSec() * 1000.0,
                 (remaining - recovery_reserve) * 1000.0, observation_continuation);
#include "abstain_keep.inc"
      network_unavailable = inference_status == NeuralConstraintStatus::INFERENCE_ERROR;
      if (network_unavailable)
      {
        learned_constraints.resize_cp(cstr_pts.cols());
        learned_constraints.points = cstr_pts;
        ROS_WARN_THROTTLE(1.0, "Mapless inference unavailable; continuing with independently verified candidates");
      }
      // An abstention is not an obstacle or a free-space certificate. It may
      // produce a candidate with no extra planes; setLocalTrajFromOpt still
      // requires the independent point-cloud/odometry checks before use.
      // constraints was freshly initialized by buildNeuralConstraints, so
      // this never reuses planes from a previous planning attempt.
      ploy_traj_opt_->setConstraintPoints(learned_constraints);
      has_network_guidance = inference_status == NeuralConstraintStatus::CONSTRAINTS ||
                             inference_status == NeuralConstraintStatus::GUIDE_ONLY;
      initial_constraint_result = TrajectoryOptimizer::CHK_RET::OBS_FREE;
      const bool no_proposal = inference_status == NeuralConstraintStatus::NO_PROPOSAL;
      initial_map_check_status = network_unavailable ? "network_unavailable_independent_gate_required"
          : no_proposal ? "network_no_proposal_independent_gate_required"
          : (inference_status == NeuralConstraintStatus::CLEAR
                 ? "network_clear_independent_gate_required"
                 : (inference_status == NeuralConstraintStatus::GUIDE_ONLY
                        ? "network_guides_independent_gate_required"
                        : "network_planes_independent_gate_required"));
      if (no_proposal)
        ROS_WARN_THROTTLE(1.0, "Mapless network abstained without planes: optimizing an unguided candidate; independent sensor checks remain required");
      if (teacher_record_enabled_)
      {
        initial_constraint_labels = learned_constraints;
        initial_labels_ready = true;
        initial_constraint_source = network_unavailable ? "network_unavailable"
            : no_proposal ? "network_no_proposal"
            : (inference_status == NeuralConstraintStatus::CLEAR
                   ? "network_clear_state" : "neural_trajectory_planes");
      }
    }
    else if (!mapless_mode_)
    {
      initial_constraint_result = ploy_traj_opt_->finelyCheckAndSetConstraintPoints(segments, initMJO, true);
      if (teacher_record_enabled_)
      {
        initial_constraint_labels = ploy_traj_opt_->getControlPoints();
        initial_labels_ready = true;
        initial_constraint_source = "initial_map_check";
      }
    }
    if (initial_constraint_result == TrajectoryOptimizer::CHK_RET::ERR)
    {
      initial_map_check_status = "error";
      t_init = ros::Time::now() - t_start;
      publish_teacher_record(mapless_mode_ ? "initial_constraint_setup_failed" : "initial_map_check_failed", true, false, -1.0);
      return false;
    }
    if (!mapless_mode_)
    {
      initial_map_check_status = initial_constraint_result == TrajectoryOptimizer::CHK_RET::OBS_FREE
                                     ? "no_collision_intervals"
                                     : "collision_intervals_processed";
    }

    t_init = ros::Time::now() - t_start - t_opt;

    std::vector<Eigen::Vector3d> point_set;
    for (int i = 0; i < cstr_pts.cols(); ++i)
      point_set.push_back(cstr_pts.col(i));
    visualization_->displayInitPathList(point_set, 0.2, 0);

    t_start = ros::Time::now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_success = false;
    vector<vector<Eigen::Vector3d>> vis_trajs;

    // ROS_ERROR("BBBB");

    const bool try_clear_handoff = allow_clear_handoff && !network_unavailable && !has_network_guidance &&
        ros::Time::now().toSec() + 0.018 < mapless_candidate_deadline;
    if (try_clear_handoff && !use_deferred_candidate && !use_nominal_candidate && !use_ring_candidate)
      ROS_INFO("DF_CLEAR_HANDOFF attempting no-plane continuation");
    if (use_deferred_candidate || use_nominal_candidate || use_ring_candidate)
    {
      flag_success = true;
    }
    else if (mapless_mode_ &&
             (network_unavailable || (!mapless_geometry_detours_ && !has_network_guidance && !try_clear_handoff)))
    {
      // The no-plane solve already ran. Leave its witness available to the
      // geometric and short-recovery branches instead of solving it again.
      flag_success = false;
    }
    else if (pp_.use_multitopology_trajs)
    {
      std::vector<ConstraintPoints> trajs = ploy_traj_opt_->distinctiveTrajs(segments);
      Eigen::VectorXi success = Eigen::VectorXi::Zero(trajs.size());
      poly_traj::Trajectory initTraj = initMJO.getTraj();
      int PN = initTraj.getPieceNum();
      Eigen::MatrixXd all_pos = initTraj.getPositions();
      Eigen::MatrixXd innerPts = all_pos.block(0, 1, 3, PN - 1);
      Eigen::Matrix<double, 3, 3> headState, tailState;
      headState << initTraj.getJuncPos(0), initTraj.getJuncVel(0), initTraj.getJuncAcc(0);
      tailState << initTraj.getJuncPos(PN), initTraj.getJuncVel(PN), initTraj.getJuncAcc(PN);
      double final_cost, min_cost = 999999.0;

      for (int i = trajs.size() - 1; i >= 0; i--)
      {
        ploy_traj_opt_->setConstraintPoints(trajs[i]);
        ploy_traj_opt_->setUseMultitopologyTrajs(true);
        if (ploy_traj_opt_->optimizeTrajectory(headState, tailState,
                                               innerPts, initTraj.getDurations(), final_cost))
        {
          success[i] = true;

          if (final_cost < min_cost)
          {
            min_cost = final_cost;
            best_MJO = ploy_traj_opt_->getMinJerkOpt();
            if (teacher_record_enabled_)
            {
              initial_constraint_labels = trajs[i];
              final_constraint_labels = ploy_traj_opt_->getControlPoints();
              initial_labels_ready = final_labels_ready = true;
              initial_constraint_source = "best_multitopology_initial";
              final_constraint_source = "best_multitopology_result";
            }
            flag_success = true;
          }

          // visualization
          Eigen::MatrixXd ctrl_pts_temp = ploy_traj_opt_->getMinJerkOpt().getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
          std::vector<Eigen::Vector3d> point_set;
          for (int j = 0; j < ctrl_pts_temp.cols(); j++)
          {
            point_set.push_back(ctrl_pts_temp.col(j));
          }
          vis_trajs.push_back(point_set);
        }
      }

      t_opt = ros::Time::now() - t_start;

      if (trajs.size() > 1)
      {
        cout << "\033[1;33m"
             << "multi-trajs=" << trajs.size() << ",\033[1;0m"
             << " Success:fail=" << success.sum() << ":" << success.size() - success.sum() << endl;
      }

      visualization_->displayMultiOptimalPathList(vis_trajs, 0.1); // This visuallization will take up several milliseconds.
      if (flag_success)
        teacher_cost = min_cost;
    }
    else
    {
      auto seed = initMJO.getTraj();
      bool p125_guided=false;
      int p125_added=0;
      const auto geometry_begin = ros::WallTime::now();
      if (offline_) {
        offline_->guides = world_guide;
        offline_->sampled = guide_audit_request_points;
        if (!offline_->dense.empty()) guide_audit_request_points = offline_->dense;
      }
#include "live.inc"
      if (offline_) offline_->geometry_ms=(ros::WallTime::now()-geometry_begin).toSec()*1000;
      ConstraintPoints entry_planes;
      const auto prepare_observed_entry = [&]() {
        const int pieces = seed.getPieceNum();
        if (!mapless_mode_ || !has_network_guidance || world_guide.size() != 8 ||
            pieces < 2 || touch_goal ||
            ros::Time::now().toSec() + 0.025 >= mapless_candidate_deadline)
          return false;
        MaplessCollisionWitness entry_witness = nominal_witness;
        MaplessVerificationFailure entry_failure = nominal_failure;
        if (!entry_witness.valid && !entry_failure.has_ray_hit && observation_continuation)
          verifyMaplessTrajectory(seed, std::max(ros::Time::now().toSec(), planned_switch_time),
                                  0.0, 0.65, false, nullptr, &entry_witness, false, &entry_failure);
        if (!entry_witness.valid && !entry_failure.has_ray_hit)
          return false;
        const Eigen::Vector3d obstacle = entry_failure.has_ray_hit
            ? entry_failure.ray_hit : entry_witness.obstacle_point;
        Eigen::Vector3d forward = seed.getJuncPos(pieces) - start_pt;
        forward.z() = 0.0;
        if (forward.norm() < 0.5)
          return false;
        forward.normalize();
        Eigen::Vector3d side(-forward.y(), forward.x(), 0.0);
        const double along = forward.dot(obstacle - start_pt);
        if (along < 0.12 || along > 1.70 || std::abs(obstacle.z() - start_pt.z()) > 0.55)
          return false;

        // Choose the network's side near this obstruction. Ignore guides
        // past a different obstacle and abstain on conflicting directions.
        int left = 0, right = 0;
        for (const auto &point : world_guide)
        {
          if (!point.allFinite() || std::abs(forward.dot(point - obstacle)) > 1.25)
            continue;
          const double across = side.dot(point - obstacle);
          left += across > 0.12;
          right += across < -0.12;
        }
        if (std::max(left, right) < 2 || std::min(left, right) != 0)
          return false;
        if (right > left)
          side = -side;

        double edge = 0.0;
        {
          std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
          for (const auto &frame : neural_cloud_history_)
          {
            const double age = plan_stamp_sec - frame.stamp;
            if (age < 0.0 || age > 0.35 || frame.frame_id != neural_odom_frame_)
              continue;
            for (const auto &p : frame.points)
            {
              const Eigen::Vector3d delta = Eigen::Vector3d(p[0], p[1], p[2]) - obstacle;
              if (std::abs(delta.z()) <= 0.55 && delta.head<2>().squaredNorm() <= 0.45 * 0.45)
                edge = std::max(edge, side.dot(delta));
            }
          }
        }
        const double body_guard = 0.5 *
            Eigen::Vector3d(mapless_body_x_, mapless_body_y_, mapless_body_z_).norm();
        const Eigen::Vector3d boundary = obstacle + (edge + body_guard + 0.06) * side;
        const double shift = side.dot(boundary - start_pt);
        if (shift <= 0.05 || shift > 0.95)
          return false;

        Eigen::MatrixXd knots = seed.getPositions().middleCols(1, pieces - 1);
        const double first_along = forward.dot(knots.col(0) - start_pt);
        if (first_along < 0.15)
          return false;
        const double entry_along = std::min(first_along, std::max(0.15, along - body_guard));
        knots.col(0) = start_pt + entry_along * forward + shift * side;
        if (pieces > 2 && forward.dot(knots.col(1) - obstacle) < 0.45)
          knots.col(1) += std::max(0.0, side.dot(boundary - knots.col(1))) * side;

        Eigen::Matrix3d head, tail;
        head << start_pt, start_vel, start_acc;
        tail << seed.getJuncPos(pieces), seed.getJuncVel(pieces), seed.getJuncAcc(pieces);
        Eigen::VectorXd times = seed.getDurations();
        times(0) = std::max(times(0), (knots.col(0) - start_pt).norm() /
                                         std::max(0.25, 0.65 * pp_.max_vel_));
        poly_traj::MinJerkOpt entry;
        entry.reset(head, tail, pieces);
        entry.generate(knots, times);
        auto entry_seed = entry.getTraj();
        MaplessVerificationFailure failure;
        // Verify through the entry knot, including the observed space to brake.
        const double stamp = std::max(ros::Time::now().toSec(), planned_switch_time);
        const bool observed = verifyMaplessTrajectory(entry_seed, stamp, 0.0, times(0), false,
            nullptr, nullptr, true, &failure, nullptr, true);
        if (!observed || ros::Time::now().toSec() + 0.015 >= mapless_candidate_deadline)
        {
          ROS_INFO("DF_OBS_ENTRY seed_rejected call=%llu t=%.3f reason=%s",
                   static_cast<unsigned long long>(neural_inference_calls_), failure.time_sec,
                   failure.reason ? failure.reason : "deadline");
          return false;
        }
        entry_planes = learned_constraints;
        const int junction = getCpsNumPrePiece();
        // Keep a side-of-obstacle penalty during optimization. The following
        // query rows retain the planes predicted by the same network request.
        for (int q = junction; q <= std::min(junction + 1, entry_planes.cp_size - 2); ++q)
        {
          entry_planes.direction[q].push_back(side);
          entry_planes.base_point[q].push_back(boundary);
        }
        seed = std::move(entry_seed);
        return true;
      };
      used_observed_entry = !compare_plane_sources && observed_entry_enabled && prepare_observed_entry();
      const char *bend_room_flag = std::getenv("DF_BEND_ROOM");
      const bool bend_room_enabled = bend_room_flag && std::strcmp(bend_room_flag, "1") == 0;
      const bool bend_room_shadow = bend_room_flag && std::strcmp(bend_room_flag, "shadow") == 0;
      const auto prepare_bend_room = [&]() {
        const int pieces = seed.getPieceNum();
        if (!mapless_mode_ || !has_network_guidance || world_guide.size() != 8 ||
            !nominal_witness.valid || pieces < 2 || touch_goal ||
            ros::Time::now().toSec() + 0.035 >= mapless_candidate_deadline)
          return false;
        const Eigen::Vector3d obstacle = nominal_witness.obstacle_point;
        Eigen::Vector3d forward = seed.getJuncPos(pieces) - start_pt;
        forward.z() = 0.0;
        if (forward.norm() < 0.5)
          return false;
        forward.normalize();
        Eigen::Vector3d side(-forward.y(), forward.x(), 0.0);
        const double obstacle_along = forward.dot(obstacle - start_pt);
        if (obstacle_along < 0.4 || obstacle_along > 3.2 ||
            std::abs(obstacle.z() - start_pt.z()) > 0.55)
          return false;

        int left = 0, right = 0;
        for (const auto &point : world_guide)
        {
          if (!point.allFinite() || std::abs(forward.dot(point - obstacle)) > 1.4)
            continue;
          const double across = side.dot(point - obstacle);
          left += across > 0.15;
          right += across < -0.15;
        }
        if (left == right || std::min(left, right) != 0)
          return false;
        if (right > left)
          side = -side;

        const int rows_per_piece = getCpsNumPrePiece();
        int knot = 0;
        double best_error = 1.3;
        const int last_row = ConstraintPoints::two_thirds_id(cstr_pts, touch_goal);
        for (int i = 1; i < pieces && i * rows_per_piece <= last_row; ++i)
        {
          const double along = forward.dot(seed.getJuncPos(i) - start_pt);
          const double error = std::abs(along - (obstacle_along - 0.35));
          if (along > 0.15 && along < obstacle_along + 0.25 && error < best_error)
          {
            knot = i;
            best_error = error;
          }
        }
        if (knot == 0)
          return false;
        const int row = knot * rows_per_piece;
        Eigen::MatrixXd knots = seed.getPositions().middleCols(1, pieces - 1);
        constexpr double shift = 0.18;
        const Eigen::MatrixXd original_knots = knots;
        knots.col(knot - 1) += shift * side;
        Eigen::Matrix3d head, tail;
        head << start_pt, start_vel, start_acc;
        tail << seed.getJuncPos(pieces), seed.getJuncVel(pieces), seed.getJuncAcc(pieces);
        const Eigen::VectorXd times = seed.getDurations();
        poly_traj::MinJerkOpt wider;
        wider.reset(head, tail, pieces);
        wider.generate(knots, times);
        auto wider_seed = wider.getTraj();
        const double stamp = std::max(ros::Time::now().toSec(), planned_switch_time);
        const char *early_env = std::getenv("DF_BEND_EARLY_OBSERVED");
        const bool early_enabled = early_env && std::strcmp(early_env, "1") == 0;
        if (early_enabled && std::abs(obstacle.z() - start_pt.z()) <= 0.40 &&
            ros::Time::now().toSec() + 0.05 < mapless_candidate_deadline)
        {
          double observed_edge = 0.0;
          std::size_t nearby_points = 0;
          {
            std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
            for (auto it = neural_cloud_history_.rbegin(); it != neural_cloud_history_.rend(); ++it)
            {
              const double age = plan_stamp_sec - it->stamp;
              if (age < 0.0 || age > 0.35 || it->frame_id != neural_odom_frame_)
                continue;
              for (const auto &point : it->points)
              {
                const Eigen::Vector3d delta = Eigen::Vector3d(point[0], point[1], point[2]) - obstacle;
                if (std::abs(delta.z()) <= 0.40 && delta.head<2>().squaredNorm() <= 0.50 * 0.50)
                {
                  observed_edge = std::max(observed_edge, side.dot(delta));
                  ++nearby_points;
                }
              }
              break;
            }
          }
          const double across = side.dot(original_knots.col(knot - 1) - obstacle);
          const double body_radius = 0.5 * std::hypot(mapless_body_x_, mapless_body_y_);
          const double needed_shift = observed_edge + body_radius + 0.07 - across;
          const double distance_along = forward.dot(original_knots.col(knot - 1) - start_pt);
          const double lead = std::max(0.0, std::min(0.30, distance_along -
              std::max(0.20, obstacle_along - 0.65)));
          if (nearby_points >= 3 && needed_shift <= 0.48 && (needed_shift > shift + 0.04 || lead > 0.05))
          {
            Eigen::MatrixXd early_knots = original_knots;
            const double outward = std::max(shift, needed_shift);
            early_knots.col(knot - 1) += outward * side - lead * forward;
            poly_traj::MinJerkOpt early;
            early.reset(head, tail, pieces);
            early.generate(early_knots, times);
            const auto early_seed = early.getTraj();
            MaplessVerificationFailure early_failure;
            MaplessVerificationTrace early_trace, reference_trace;
            const double prefix = times.head(knot).sum();
            const double cutoff = ros::Time::now().toSec();
            const bool early_pass = verifyMaplessTrajectory(early_seed, stamp, 0.0, prefix,
                false, nullptr, nullptr, true, &early_failure, &early_trace, true, false, 0.0,
                std::numeric_limits<double>::quiet_NaN(), nullptr, false, cutoff);
            const bool reference_pass = verifyMaplessTrajectory(wider_seed, stamp, 0.0, prefix,
                false, nullptr, nullptr, true, nullptr, &reference_trace, true, false, 0.0,
                std::numeric_limits<double>::quiet_NaN(), nullptr, false, cutoff);
            const bool paired = !early_trace.ray_stamps.empty() &&
                early_trace.ray_stamps == reference_trace.ray_stamps &&
                early_trace.odom_stamps == reference_trace.odom_stamps;
            ROS_INFO("DF_BEND_EARLY_PROBE call=%llu knot=%d lead=%.2f shift=%.2f early=%d ref=%d paired=%d reason=%s",
                     static_cast<unsigned long long>(neural_inference_calls_), knot, lead, outward,
                     early_pass, reference_pass, paired, early_failure.reason ? early_failure.reason : "none");
            if (early_pass && ros::Time::now().toSec() + 0.015 < mapless_candidate_deadline)
            {
              wider_seed = early_seed;
              knots = std::move(early_knots);
              ROS_INFO("DF_BEND_EARLY_SELECTED call=%llu",
                       static_cast<unsigned long long>(neural_inference_calls_));
            }
          }
        }
        MaplessVerificationFailure failure;
        if (!verifyMaplessTrajectory(wider_seed, stamp, 0.0, times.head(knot).sum(), false,
                                     nullptr, nullptr, true, &failure, nullptr, true))
        {
          ROS_INFO("DF_BEND_ROOM probe_rejected t=%.3f reason=%s", failure.time_sec,
                   failure.reason ? failure.reason : "unknown");
          return false;
        }
        if (ros::Time::now().toSec() + 0.015 >= mapless_candidate_deadline)
          return false;
        entry_planes = learned_constraints;
        // Put the wider knot at the soft-clearance boundary. The existing
        // 0.02 m clearance term begins 0.48 m inward from this preference.
        constexpr double soft_clearance = 0.50;
        entry_planes.direction[row].push_back(side);
        entry_planes.base_point[row].push_back(knots.col(knot - 1) - soft_clearance * side);
        seed = wider_seed;
        ROS_INFO("DF_BEND_ROOM prepared call=%llu knot=%d shift=%.2f",
                 static_cast<unsigned long long>(neural_inference_calls_), knot, shift);
        return true;
      };
      const bool used_bend_room = !compare_plane_sources && !used_observed_entry &&
          (bend_room_enabled || bend_room_shadow) && prepare_bend_room();
      const double verify_stamp = std::max(ros::Time::now().toSec(), planned_switch_time);
      MaplessVerificationTrace baseline_entry_trace;
      const auto report_entry_candidate = [&](const char *mode, bool solved, double solve_ms) {
        MaplessVerificationFailure failure;
        MaplessCollisionWitness hit;
        MaplessVerificationTrace trace;
        const bool passed = solved && verifyMaplessTrajectory(ploy_traj_opt_->getMinJerkOpt().getTraj(),
            verify_stamp, 0.0, mapless_verification_horizon_ + mapless_replan_period_s_,
            false, nullptr, &hit, false, &failure, &trace, false, touch_goal);
        const bool baseline = std::strcmp(mode, "guarded") == 0;
        if (baseline)
          baseline_entry_trace = trace;
        const bool same_observation = !trace.ray_stamps.empty() && !trace.odom_stamps.empty() &&
            trace.ray_stamps == baseline_entry_trace.ray_stamps &&
            trace.odom_stamps == baseline_entry_trace.odom_stamps &&
            trace.command_stamp == baseline_entry_trace.command_stamp &&
            trace.emergency_hold == baseline_entry_trace.emergency_hold;
        ROS_INFO("DF_OBS_ENTRY_PAIR call=%llu mode=%s solved=%d half=%d horizon=%d ms=%.3f t=%.3f same_obs=%d "
                 "probe=%.3f,%.3f,%.3f ray_hit=%d,%.3f,%.3f,%.3f body_hit=%d,%.3f,%.3f,%.3f reason=%s",
                 static_cast<unsigned long long>(neural_inference_calls_), mode, solved,
                 solved && (passed || (failure.reason && failure.time_sec > 0.5)), passed,
                 solve_ms, failure.time_sec, same_observation, failure.ray_probe.x(), failure.ray_probe.y(), failure.ray_probe.z(),
                 failure.has_ray_hit, failure.ray_hit.x(), failure.ray_hit.y(), failure.ray_hit.z(),
                 hit.valid, hit.obstacle_point.x(), hit.obstacle_point.y(), hit.obstacle_point.z(),
                 failure.reason ? failure.reason : "none");
      };
      if ((observed_entry_shadow && used_observed_entry) || (bend_room_shadow && used_bend_room))
      {
        double cost;
        const auto start = ros::WallTime::now();
        const bool solved = optimize_from_seed(initMJO.getTraj(), cost);
        report_entry_candidate("guarded", solved, (ros::WallTime::now() - start).toSec() * 1000.0);
      }
      if (used_observed_entry || used_bend_room)
        ploy_traj_opt_->setConstraintPoints(entry_planes);
      double final_cost;
      const auto solve_start = ros::WallTime::now();
      flag_success = optimize_from_seed(seed, final_cost);
      if (offline_) {
        offline_->solve_ms=(ros::WallTime::now()-solve_start).toSec()*1000;
        // Snapshot the first MOCHA result before retries or activation.
        offline_->guided = p125_guided && world_guide.size() == 8;
        offline_->solved = flag_success;
        if (flag_success) offline_->candidate = ploy_traj_opt_->getMinJerkOpt().getTraj();
        p124::weight.resize(0);
        return false; // Never commit a replay candidate.
      }
      if(p125_guided) {
        const int tracked=(p124::weight.array()>0).count();
        p124::weight.resize(0);
        ROS_INFO("DF_P125_SOLVE variant=%c added=%d tracked=%d solved=%d",live_mode(),p125_added,tracked,int(flag_success));
      }
      if (used_observed_entry)
      {
        const double solve_ms = (ros::WallTime::now() - solve_start).toSec() * 1000.0;
        ROS_INFO("DF_OBS_ENTRY solve call=%llu solved=%d ms=%.3f",
                 static_cast<unsigned long long>(neural_inference_calls_), flag_success, solve_ms);
        if (observed_entry_shadow)
          report_entry_candidate("entry", flag_success, solve_ms);
      }
      if (used_bend_room)
      {
        ROS_INFO("DF_BEND_ROOM solve call=%llu solved=%d ms=%.3f",
                 static_cast<unsigned long long>(neural_inference_calls_), flag_success,
                 (ros::WallTime::now() - solve_start).toSec() * 1000.0);
        if (bend_room_shadow)
          report_entry_candidate("bend_room", flag_success,
                                 (ros::WallTime::now() - solve_start).toSec() * 1000.0);
        // Keep the reference flight in paired mode and recover from a failed solve.
        if (bend_room_shadow || !flag_success)
        {
          ploy_traj_opt_->setConstraintPoints(learned_constraints);
          flag_success = optimize_from_seed(initMJO.getTraj(), final_cost);
        }
      }
      best_MJO = ploy_traj_opt_->getMinJerkOpt();
      if (flag_success && used_column_entry)
        column_entry_candidate = best_MJO.getTraj();
      if (teacher_record_enabled_)
      {
        final_constraint_labels = ploy_traj_opt_->getControlPoints();
        final_labels_ready = true;
        final_constraint_source = "single_optimizer_result";
      }
      if (flag_success)
        teacher_cost = final_cost;

      t_opt += ros::Time::now() - t_start;
    }

    MaplessCollisionWitness viewpoint_witness = nominal_witness;
    bool candidate_selected = true;
    double turn_look_yaw = std::numeric_limits<double>::quiet_NaN();
    const char *selected_source = use_deferred_candidate ? "deferred_learned_side" : "none";
    if (mapless_mode_ && !use_deferred_candidate && !use_nominal_candidate && !use_ring_candidate)
    {
      candidate_selected = false;
      bool learned_solved = flag_success;
      poly_traj::MinJerkOpt learned_candidate = best_MJO;
      double learned_cost = teacher_cost;
      ConstraintPoints learned_result_planes = final_constraint_labels;
      MaplessCollisionWitness witness = nominal_witness;
      Eigen::Vector3d forward = local_target_pt - start_pt;
      forward.z() = 0.0;
      if (forward.norm() > 1e-6)
        forward.normalize();

      const auto has_time = [&]() {
        return ros::Time::now().toSec() < mapless_candidate_deadline;
      };
      const auto certify = [&](const poly_traj::Trajectory &candidate, bool overhead,
                               MaplessCollisionWitness *hit = nullptr,
                               MaplessVerificationFailure *failure = nullptr,
                               MaplessVerificationTrace *trace = nullptr,
                               bool extended_preview = false) {
        const double horizon = mapless_emergency_hold_latched_ ? candidate.getTotalDuration()
            : extended_preview ? mapless_verification_horizon_ + mapless_replan_period_s_ : -1.0;
        return verifyMaplessTrajectory(candidate, ros::Time::now().toSec(), 0.0, horizon,
                                       false, nullptr, hit, overhead, failure, trace, false, touch_goal);
      };
      const auto forward_progress = [&](const poly_traj::Trajectory &candidate) {
        const double t = std::min(mapless_verification_horizon_, candidate.getTotalDuration());
        return (candidate.getPos(t) - start_pt).dot(forward);
      };
      const auto terminal_forward_progress = [&](const poly_traj::Trajectory &candidate) {
        return (candidate.getPos(candidate.getTotalDuration()) - start_pt).dot(forward);
      };
      const auto route_intent_matches_witness = [&]() {
        return mapless_route_intent_active_ && witness.valid &&
               (witness.obstacle_point - mapless_route_intent_obstacle_).norm() <= 0.80;
      };
      const auto side_score = [&](const poly_traj::Trajectory &candidate) {
        // Prefer staying near the route height when progress is similar.
        // A side climb can win if it offers materially more forward progress.
        constexpr double level_progress_bonus_m = 0.15;
        double score = forward_progress(candidate) + (staysBelowRouteCeiling(candidate, 0.0, lateral_ceiling)
                                                       ? level_progress_bonus_m : 0.0);
        if (route_intent_matches_witness())
        {
          const double t = std::max(0.0, std::min(witness.trajectory_time_sec,
                                                 candidate.getTotalDuration()));
          if ((candidate.getPos(t) - witness.obstacle_point).dot(mapless_route_intent_side_) > 0.05)
            score += 0.30;
        }
        return score;
      };
      const double body_radius = 0.5 * Eigen::Vector3d(mapless_body_x_, mapless_body_y_, mapless_body_z_).norm();
      const double body_half_x = 0.5 * mapless_body_x_;
      const double body_half_y = 0.5 * mapless_body_y_;
      const double body_half_z = 0.5 * mapless_body_z_;
      // Bound the cuboid's world-vertical support from the planner's
      // acceleration limit. For |a| <= max_acc, the thrust/body-z axis is
      // within asin(max_acc/g) of vertical. This preserves a conservative
      // whole-body margin without using the much larger circumsphere radius
      // for ring-top and ring-bottom decisions.
      constexpr double kGravity = 9.8;
      const double max_tilt = std::asin(std::min(1.0,
          std::max(0.0, pp_.max_acc_) / kGravity));
      const double vertical_support =
          std::hypot(body_half_x, body_half_y) * std::sin(max_tilt) +
          body_half_z * std::cos(max_tilt);
      const auto passes_above_hit = [&](const poly_traj::Trajectory &candidate) {
        if (!witness.valid)
          return false;
        const double duration = candidate.getTotalDuration();
        const int samples = static_cast<int>(std::max(1.0, std::min(1024.0, std::ceil(duration / 0.025))));
        for (int i = 0; i <= samples; ++i)
        {
          const Eigen::Vector3d delta = candidate.getPos(duration * i / samples) - witness.obstacle_point;
          if (delta.z() > 0.0 && delta.dot(forward) >= 0.0 &&
              delta.head<2>().norm() <= body_radius + mapless_clearance_)
            return true;
        }
        return false;
      };
      const auto ring_crossing_z_bounds = [&](const poly_traj::Trajectory &candidate,
                                               double &minimum_z, double &maximum_z) {
        if (fitted_ring.sectors < 7 || candidate.getTotalDuration() <= 0.0)
          return false;
        const double plane_half_width = body_radius + mapless_clearance_;
        const int samples = static_cast<int>(std::max(1.0, std::min(2048.0,
            std::ceil(candidate.getTotalDuration() / 0.01))));
        bool has_entry = false;
        bool has_crossing = false;
        minimum_z = std::numeric_limits<double>::infinity();
        maximum_z = -std::numeric_limits<double>::infinity();
        for (int i = 0; i <= samples; ++i)
        {
          const Eigen::Vector3d position = candidate.getPos(candidate.getTotalDuration() * i / samples);
          const double signed_distance = fitted_ring.normal.dot(position - fitted_ring.center);
          if (signed_distance < -plane_half_width)
            has_entry = true;
          if (has_entry && std::abs(signed_distance) <= plane_half_width)
          {
            has_crossing = true;
            minimum_z = std::min(minimum_z, position.z());
            maximum_z = std::max(maximum_z, position.z());
          }
        }
        return has_crossing;
      };
      const auto store_candidate = [&](const poly_traj::MinJerkOpt &solution, double cost,
                                       bool overhead, const char *source) {
        if (teacher_record_enabled_)
        {
          final_constraint_labels = ploy_traj_opt_->getControlPoints();
          final_labels_ready = true;
          final_constraint_source = source;
        }
        best_MJO = solution;
        teacher_cost = cost;
        candidate_selected = true;
        use_overhead_candidate = overhead;
        selected_source = source;
      };

      // Prefer a verified guided solution close to the route altitude. Keep a
      // verified side-and-climb solution available while trying the two sides.
      bool learned_side_valid = false;
      bool repair_seed_from_network = false;
      double best_side_score = -std::numeric_limits<double>::infinity();
      const auto verify_learned = [&](const poly_traj::Trajectory &candidate,
                                      MaplessCollisionWitness &hit, MaplessVerificationFailure &failure,
                                      MaplessBrakingPreview *advice = nullptr,
                                      double look_yaw = std::numeric_limits<double>::quiet_NaN()) {
        if (braking_preview_s <= 0.0 && !advice && !preparing_moving_candidate)
          return certify(candidate, false, &hit, &failure,
                         teacher_record_enabled_ ? &learned_verification : nullptr,
                         !has_network_guidance || observation_continuation);
        double horizon = mapless_emergency_hold_latched_ ? candidate.getTotalDuration()
            : (observation_continuation || braking_preview_s > 0.0)
                ? mapless_verification_horizon_ + mapless_replan_period_s_ : -1.0;
        const char *ahead = std::getenv("DF_HANDOFF_HIT_LOOKAHEAD");
        if (ahead && std::strcmp(ahead, "1") == 0 && preparing_moving_candidate &&
            has_network_guidance && !touch_goal && !mapless_emergency_hold_latched_)
          horizon = std::max(horizon, mapless_verification_horizon_ + 0.60);
        return verifyMaplessTrajectory(candidate, std::max(ros::Time::now().toSec(), planned_switch_time), 0.0,
            horizon, false, nullptr, &hit, false, &failure,
            teacher_record_enabled_ ? &learned_verification : nullptr, false, touch_goal, braking_preview_s,
            look_yaw, advice, preparing_moving_candidate);
      };
      if (learned_solved)
      {
        MaplessCollisionWitness learned_witness;
        MaplessBrakingPreview preview;
        const bool adaptive = mapless_adaptive_braking_ && has_network_guidance;
        auto fast = learned_candidate.getTraj();
        bool verified = verify_learned(fast, learned_witness, learned_verification_failure,
                                       adaptive ? &preview : nullptr);
#include "frozen_startup_entry.inc"
        initial_guide_verified = verified;
        const char *trace_path = std::getenv("DF_HANDOFF_TRACE");
        if (trace_path && std::strcmp(trace_path, "1") == 0 && has_network_guidance)
        {
          std::ostringstream samples;
          samples << std::fixed << std::setprecision(3);
          for (double t = 0.0; t <= std::min(3.2, fast.getTotalDuration()); t += 0.20)
          {
            const auto pt = fast.getPos(t);
            samples << " " << pt.x() << "," << pt.y() << "," << pt.z();
          }
          const auto point = learned_witness.obstacle_point;
          ROS_INFO("DF_HANDOFF_MOCHA call=%llu passed=%d reason=%s t=%.3f known=%d hit=%.3f,%.3f,%.3f points=%s",
              static_cast<unsigned long long>(neural_inference_calls_), verified,
              learned_verification_failure.reason ? learned_verification_failure.reason : "none",
              learned_verification_failure.time_sec, learned_witness.valid,
              point.x(), point.y(), point.z(), samples.str().c_str());
        }
        if (guide_retry_enabled && !verified && learned_witness.valid &&
            learned_verification_failure.time_sec >= 0.0 && learned_verification_failure.time_sec <= 0.65 &&
            world_guide.size() == 8 && ros::Time::now().toSec() + 0.045 < mapless_candidate_deadline)
        {
          const auto seed = initMJO.getTraj();
          const int pieces = seed.getPieceNum();
          Eigen::Vector3d heading = seed.getJuncPos(pieces) - seed.getJuncPos(0);
          heading.z() = 0.0;
          if (pieces > 1 && heading.norm() > 0.25)
          {
            heading.normalize();
            const Eigen::Vector3d side(-heading.y(), heading.x(), 0.0);
            Eigen::MatrixXd knots = seed.getPositions().middleCols(1, pieces - 1);
            const Eigen::Vector3d origin = seed.getJuncPos(0);
            double max_offset = 0.0;
            for (int k = 0; k < std::min(2, pieces - 1); ++k)
            {
              const double station = heading.dot(knots.col(k) - origin);
              double previous_station = 0.0, previous_side = 0.0;
              for (const auto &point : world_guide)
              {
                const double along = heading.dot(point - origin);
                if (along <= previous_station + 0.01)
                  continue;
                const double lateral = side.dot(point - origin);
                if (along >= station && station > 0.02)
                {
                  const double ratio = (station - previous_station) / (along - previous_station);
                  const double lateral_delta = previous_side + ratio * (lateral - previous_side) -
                      side.dot(knots.col(k) - origin);
                  const double offset = std::max(-0.65, std::min(0.65, lateral_delta));
                  knots.col(k) += offset * side;
                  max_offset = std::max(max_offset, std::abs(offset));
                  break;
                }
                previous_station = along;
                previous_side = lateral;
              }
            }
            if (max_offset >= 0.08)
            {
              const auto retry_start = ros::WallTime::now();
              const double first_failure = learned_verification_failure.time_sec;
              const auto original_planes = ploy_traj_opt_->getControlPoints();
              ploy_traj_opt_->setConstraintPoints(learned_constraints);
              Eigen::Matrix3d head, tail;
              head << seed.getJuncPos(0), seed.getJuncVel(0), seed.getJuncAcc(0);
              tail << seed.getJuncPos(pieces), seed.getJuncVel(pieces), seed.getJuncAcc(pieces);
              double retry_cost = 0.0;
              const bool solved = ploy_traj_opt_->optimizeTrajectory(head, tail, knots, seed.getDurations(), retry_cost);
              MaplessVerificationFailure retry_failure;
              MaplessCollisionWitness retry_hit;
              MaplessBrakingPreview retry_preview;
              bool passed = false;
              if (solved && ros::Time::now().toSec() + 0.015 < mapless_candidate_deadline)
              {
                const auto retry = ploy_traj_opt_->getMinJerkOpt();
                const auto path = retry.getTraj();
                // MOCHA applies its normal dynamics and constraint checks to
                // both seeds. Use the same independent observation gate too.
                passed = verify_learned(path, retry_hit, retry_failure, adaptive ? &retry_preview : nullptr);
                if (passed && ros::Time::now().toSec() + 0.008 < mapless_candidate_deadline)
                {
                  learned_candidate = retry;
                  learned_cost = retry_cost;
                  fast = path;
                  verified = used_guide_retry = true;
                  learned_witness = retry_hit;
                  learned_verification_failure = retry_failure;
                  preview = retry_preview;
                }
              }
              if (!used_guide_retry)
                ploy_traj_opt_->setConstraintPoints(original_planes);
              ROS_INFO("DF_GUIDE_RETRY call=%llu original_t=%.3f retry_t=%.3f solved=%d first_half=%d passed=%d selected=%d ms=%.3f reason=%s",
                       static_cast<unsigned long long>(neural_inference_calls_), first_failure,
                       retry_failure.time_sec, solved, passed || retry_failure.time_sec > 0.50,
                       passed, used_guide_retry, (ros::WallTime::now() - retry_start).toSec() * 1000.0,
                       retry_failure.reason ? retry_failure.reason :
                           (passed ? "passed" : solved ? "time_budget" : "mocha_rejected"));
            }
          }
        }
        if (adaptive)
        {
          const double previous_cap = mapless_adaptive_speed_limit_;
          const bool fresh = preview.scan_stamp > mapless_adaptive_scan_stamp_;
          updateMaplessSpeedLimit(preview, verified);
          const bool clear_scan = preview.checked && verified && !learned_witness.valid &&
              !std::isfinite(preview.speed_limit) && fresh;
          const bool bypass_stale_cap = speed_release_enabled && clear_scan &&
              mapless_adaptive_clear_scans_ >= 3 && std::isfinite(mapless_adaptive_speed_limit_);
          if (bypass_stale_cap)
            mapless_adaptive_speed_limit_ = std::numeric_limits<double>::infinity();
          if (preview.checked || std::isfinite(previous_cap))
            ROS_INFO("DF_SPEED_CAP source=%s before=%.3f after=%.3f live=%.3f checked=%d verified=%d fresh=%d clears=%d bypass=%d",
                     observation_continuation ? "observation" : "normal", previous_cap,
                     mapless_adaptive_speed_limit_, preview.speed_limit, preview.checked, verified,
                     fresh, mapless_adaptive_clear_scans_, bypass_stale_cap);
        }
        bool retimed_entry = false;
        double stretch = 1.0;
        double retime_through = 0.0;
        if (adaptive && !learned_witness.valid && std::isfinite(mapless_adaptive_speed_limit_) &&
            (verified || (learned_verification_failure.incomplete_observation &&
                          learned_verification_failure.braking_probe)) &&
            ros::Time::now().toSec() + 0.018 < mapless_candidate_deadline)
        {
          retime_through = std::min(fast.getTotalDuration(), std::max(0.65, preview.time_sec + 0.25));
          double peak = fast.getVel(retime_through).norm();
          for (double t = 0.0; t < retime_through; t += 0.05)
            peak = std::max(peak, fast.getVel(t).norm());
          // Keep the first adjustment modest when the mandatory window
          // is clear. A hard braking coverage rejection can need a larger change.
          stretch = std::min(verified ? 1.55 : 2.0, peak / mapless_adaptive_speed_limit_);
        }
        else if (!adaptive && !verified && braking_preview_s > 0.0 && has_network_guidance &&
                 !learned_witness.valid && learned_verification_failure.outside_fov && has_time())
          stretch = 1.5;
        const bool brake_ray_retime = compare_handoff && adaptive && observation_continuation &&
            !verified && !learned_witness.valid && learned_verification_failure.braking_probe &&
            learned_verification_failure.has_ray_hit && has_time() &&
            ros::Time::now().toSec() + 0.018 < mapless_candidate_deadline;
        if (brake_ray_retime)
        {
          stretch = std::max(stretch, 1.30);
          retime_through = std::max(retime_through, learned_verification_failure.time_sec + 0.25);
        }
        if (stretch > 1.10)
        {
          // Keep state continuous at the switch and preserve the learned
          // spatial knots. The rebuilt polynomial must pass its own checks.
          const int pieces = fast.getPieceNum();
          Eigen::VectorXd times = fast.getDurations();
          double piece_start = 0.0;
          for (int i = 0; i < pieces && (i == 0 || piece_start < retime_through); ++i)
          {
            piece_start += times(i);
            times(i) *= stretch;
          }
          Eigen::Matrix3d head, tail;
          head << fast.getJuncPos(0), fast.getJuncVel(0), fast.getJuncAcc(0);
          tail << fast.getJuncPos(pieces), fast.getJuncVel(pieces), fast.getJuncAcc(pieces);
          poly_traj::MinJerkOpt slower;
          slower.reset(head, tail, pieces);
          const Eigen::MatrixXd positions = fast.getPositions();
          slower.generate(positions.middleCols(1, pieces - 1), times);
          const auto slow = slower.getTraj();
          MaplessCollisionWitness slow_hit;
          MaplessVerificationFailure slow_failure;
          if (slow.checkMaxVelRate(pp_.max_vel_ + 1e-6) &&
              slow.checkMaxAccRate(pp_.max_acc_ + 1e-6) && verify_learned(slow, slow_hit, slow_failure))
          {
            if (brake_ray_retime)
              ROS_INFO("DF_HANDOFF_MARGIN_RETIME verified stretch=%.2f", stretch);
            learned_candidate = slower;
            learned_verification_failure = MaplessVerificationFailure{};
            verified = retimed_entry = true;
            ROS_INFO("Mapless retimed learned entry: adaptive=%d stretch=%.2f preview_t=%.3fs",
                     adaptive, stretch, preview.time_sec);
          }
        }
        const char *speed_trial = std::getenv("DF_FASTER_LEARNED_ENTRY");
        const bool measure_on_route = speed_trial && std::strcmp(speed_trial, "2") == 0;
        if ((measure_on_route || (speed_trial && std::strcmp(speed_trial, "1") == 0)) && verified &&
            has_network_guidance && observation_continuation && preparing_moving_candidate &&
            maplessObservationApproachActive() && !touch_goal &&
            ros::Time::now().toSec() + 0.020 < mapless_candidate_deadline)
        {
          constexpr double evaluation_s = 0.8;
          const auto original = learned_candidate.getTraj();
          const int pieces = original.getPieceNum();
          if (pieces > 0 && original.getTotalDuration() > evaluation_s + 0.25 &&
              original.getVel(evaluation_s).dot(forward) < 0.70)
          {
            Eigen::VectorXd times = original.getDurations();
            times(0) *= 0.88;
            Eigen::Matrix3d head, tail;
            head << original.getJuncPos(0), original.getJuncVel(0), original.getJuncAcc(0);
            tail << original.getJuncPos(pieces), original.getJuncVel(pieces), original.getJuncAcc(pieces);
            poly_traj::MinJerkOpt faster;
            faster.reset(head, tail, pieces);
            const Eigen::MatrixXd positions = original.getPositions();
            faster.generate(positions.middleCols(1, pieces - 1), times);
            const auto proposed = faster.getTraj();
            double original_t = 0.0, proposed_t = 0.0, deviation = 0.0;
            const Eigen::VectorXd original_times = original.getDurations();
            for (int piece = 0; piece < pieces; ++piece)
            {
              for (double fraction : {0.25, 0.50, 0.75})
                deviation = std::max(deviation,
                    (original.getPos(original_t + fraction * original_times(piece)) -
                     proposed.getPos(proposed_t + fraction * times(piece))).norm());
              original_t += original_times(piece);
              proposed_t += times(piece);
            }
            const double goal_gain = (proposed.getPos(evaluation_s) - original.getPos(evaluation_s)).dot(forward);
            const double goal_speed_gain = (proposed.getVel(evaluation_s) - original.getVel(evaluation_s)).dot(forward);

            // Sample the original horizontal curve, then project both
            // candidates onto this same reference at the same time.
            constexpr int samples = 28;
            constexpr int evaluated_sample = 16;  // 16 * 0.05 s = 0.8 s.
            std::array<Eigen::Vector2d, samples + 1> reference;
            std::array<double, samples + 1> arc_length{};
            for (int i = 0; i <= samples; ++i)
            {
              reference[i] = original.getPos(std::min(i * 0.05, original.getTotalDuration())).head<2>();
              if (i > 0)
                arc_length[i] = arc_length[i - 1] + (reference[i] - reference[i - 1]).norm();
            }
            const auto project_to_reference = [&](const Eigen::Vector2d &point) {
              double best_distance_squared = std::numeric_limits<double>::infinity();
              double best_arc = 0.0;
              for (int i = 1; i <= samples; ++i)
              {
                const Eigen::Vector2d segment = reference[i] - reference[i - 1];
                const double length_squared = segment.squaredNorm();
                if (length_squared < 1e-10)
                  continue;
                const double f = std::max(0.0, std::min(1.0,
                    (point - reference[i - 1]).dot(segment) / length_squared));
                const double distance_squared = (point - reference[i - 1] - f * segment).squaredNorm();
                if (distance_squared < best_distance_squared)
                {
                  best_distance_squared = distance_squared;
                  best_arc = arc_length[i - 1] + f * std::sqrt(length_squared);
                }
              }
              return best_arc;
            };
            double last_arc = 0.0, backwards_m = 0.0;
            for (int i = 1; i <= evaluated_sample; ++i)
            {
              const double arc = project_to_reference(proposed.getPos(i * 0.05).head<2>());
              backwards_m += std::max(0.0, last_arc - arc);
              last_arc = arc;
            }
            const double route_gain = last_arc - arc_length[evaluated_sample];
            const Eigen::Vector2d tangent = reference[evaluated_sample + 1] - reference[evaluated_sample - 1];
            const bool have_route_tangent = tangent.norm() > 1e-4;
            const double route_speed_gain = have_route_tangent ?
                (proposed.getVel(evaluation_s) - original.getVel(evaluation_s)).head<2>().dot(tangent.normalized()) : 0.0;
            const bool goal_gain_ok = goal_gain >= 0.04 && goal_speed_gain >= 0.05;
            const bool route_gain_ok = have_route_tangent && route_gain >= 0.04 &&
                route_speed_gain >= 0.05 && backwards_m <= 0.06;
            const double gain = measure_on_route ? route_gain : goal_gain;
            const double speed_gain = measure_on_route ? route_speed_gain : goal_speed_gain;
            MaplessCollisionWitness faster_hit;
            MaplessVerificationFailure faster_failure;
            MaplessBrakingPreview faster_preview;
            const char *result = "insufficient_gain_or_shape_change";
            if ((measure_on_route ? route_gain_ok : goal_gain_ok) && deviation <= 0.15)
            {
              if (!proposed.checkMaxVelRate(pp_.max_vel_ + 1e-6) ||
                  !proposed.checkMaxAccRate(pp_.max_acc_ + 1e-6))
                result = "dynamics";
              else
              {
                const bool sensor_verified = [&]() {
                  struct PreviewTrace
                  {
                    PreviewTrace() { trace_faster_braking_preview = true; }
                    ~PreviewTrace() { trace_faster_braking_preview = false; }
                  } trace;
                  return verify_learned(proposed, faster_hit, faster_failure, &faster_preview);
                }();
                if (!sensor_verified)
                  result = "sensor_gate";
                else if (!faster_preview.checked)
                  result = "braking_preview_unchecked";
                else if (std::isfinite(faster_preview.speed_limit))
                  result = "braking_preview_limited";
                else if (ros::Time::now().toSec() + 0.008 >= mapless_candidate_deadline)
                  result = "deadline_reserve";
                else
                {
                  learned_candidate = faster;
                  faster_learned_entry = retimed_entry = true;
                  result = "selected";
                }
                ROS_INFO("DF_FASTER_BRAKING_RESULT checked=%d first_limit_s=%.3f speed_limit_mps=%.3f "
                         "lowest_limit_t=%.3f sensor_reason=%s",
                         faster_preview.checked, faster_preview.first_limited_time_sec,
                         faster_preview.speed_limit, faster_preview.time_sec,
                         faster_failure.reason ? faster_failure.reason : "none");
              }
            }
            ROS_INFO("DF_FASTER_ENTRY result=%s progress_gain_m=%.3f speed_gain_mps=%.3f deviation_m=%.3f "
                     "goal_pass=%d route_pass=%d route_gain_m=%.3f goal_gain_m=%.3f backwards_m=%.3f",
                     result, gain, speed_gain, deviation, goal_gain_ok, route_gain_ok,
                     route_gain, goal_gain, backwards_m);
          }
        }
        const char *turn_trial = std::getenv("DF_TURN_PREVIEW");
        if (turn_trial && std::strcmp(turn_trial, "1") == 0 &&
            preparing_moving_candidate && observation_look_supported &&
            adaptive && !touch_goal && !mapless_emergency_hold_latched_ &&
            !learned_witness.valid && preview.checked &&
            std::isfinite(preview.first_limited_time_sec) &&
            start_vel.head<2>().norm() >= 0.40 &&
            (verified || (learned_verification_failure.incomplete_observation &&
                          learned_verification_failure.braking_probe)))
        {
          const auto guide = learned_candidate.getTraj();
          const Eigen::Vector2d entry_direction = start_vel.head<2>();
          const double entry_yaw = std::atan2(entry_direction.y(), entry_direction.x());
          double turn_t = 0.0;
          double bend = 0.0;
          const double scan_end = std::min(1.15, guide.getTotalDuration() - 0.12);
          const double scan_start = std::max(0.25, preview.first_limited_time_sec);
          for (double t = scan_start; t <= scan_end; t += 0.10)
          {
            const Eigen::Vector2d direction = guide.getVel(t).head<2>();
            if (direction.norm() < 0.25)
              continue;
            const double angle = std::remainder(std::atan2(direction.y(), direction.x()) - entry_yaw,
                                                2.0 * M_PI);
            if (std::abs(angle) >= 0.18 && std::abs(angle) <= 1.25)
            {
              turn_t = t;
              bend = angle;
              break;
            }
          }
          if (turn_t == 0.0)
            ROS_INFO("DF_TURN_RESULT result=no_turn_in_preview limited_ahead_s=%.3f",
                     preview.first_limited_time_sec);
          if (turn_t > 0.0)
          {
            double yaw = entry_yaw + std::max(-0.65, std::min(0.65, bend));
            if (std::isfinite(mapless_active_look_yaw_) &&
                std::abs(std::remainder(yaw - mapless_active_look_yaw_, 2.0 * M_PI)) < 0.30)
              yaw = mapless_active_look_yaw_;
            const char *turn_result = "switch_budget";
            if (ros::Time::now().toSec() + 0.015 < mapless_candidate_deadline)
            {
              for (const double stretch : {1.18, 1.28, 1.38, 1.48})
              {
                if (ros::Time::now().toSec() + 0.015 >= mapless_candidate_deadline)
                  break;
                const int pieces = guide.getPieceNum();
                Eigen::VectorXd times = guide.getDurations();
                double original_start = 0.0;
                for (int i = 0; i < pieces && original_start < turn_t; ++i)
                {
                  original_start += times(i);
                  times(i) *= stretch;
                }
                Eigen::Matrix3d head, tail;
                head << guide.getJuncPos(0), guide.getJuncVel(0), guide.getJuncAcc(0);
                tail << guide.getJuncPos(pieces), guide.getJuncVel(pieces), guide.getJuncAcc(pieces);
                poly_traj::MinJerkOpt slower;
                slower.reset(head, tail, pieces);
                slower.generate(guide.getPositions().middleCols(1, pieces - 1), times);
                const auto turning = slower.getTraj();
                const double speed_before = guide.getVel(turn_t).norm();
                const double speed_after = turning.getVel(turn_t * stretch).norm();
                const double spatial_change =
                    (turning.getPos(turn_t * stretch) - guide.getPos(turn_t)).norm();
                MaplessCollisionWitness turn_hit;
                MaplessVerificationFailure turn_failure;
                turn_result = "dynamics_or_speed_or_shape";
                const bool vel_ok = turning.checkMaxVelRate(pp_.max_vel_ + 1e-6);
                const bool acc_ok = turning.checkMaxAccRate(pp_.max_acc_ + 1e-6);
                if (speed_after <= speed_before - 0.05 && spatial_change <= 0.15 && vel_ok && acc_ok)
                {
                  turn_result = "sensor_gate";
                  if (verify_learned(turning, turn_hit, turn_failure, nullptr, yaw))
                  {
                    turn_result = "switch_budget_after_verification";
                    if (ros::Time::now().toSec() + 0.008 < mapless_candidate_deadline)
                    {
                      learned_candidate = slower;
                      learned_verification_failure = MaplessVerificationFailure{};
                      verified = retimed_entry = true;
                      turn_look_yaw = yaw;
                      turn_result = "selected";
                    }
                  }
                  else if (turn_failure.reason)
                    turn_result = turn_failure.reason;
                }
                ROS_INFO("DF_TURN_PREVIEW speed_before=%.3f speed_after=%.3f spatial_change=%.3f stretch=%.2f vel_ok=%d acc_ok=%d",
                         speed_before, speed_after, spatial_change, stretch, vel_ok, acc_ok);
                if (verified && turn_look_yaw == yaw)
                  break;
              }
            }
            ROS_INFO("DF_TURN_RESULT result=%s limited_ahead_s=%.3f bend_rad=%.3f yaw=%.3f",
                     turn_result, preview.first_limited_time_sec, bend, yaw);
          }
        }
        const auto candidate = learned_candidate.getTraj();
        if (teacher_record_enabled_)
          recorded_learned_candidate = candidate;
        if (learned_witness.valid && (!witness.valid || mapless_observed_side_retry_))
        {
          witness = learned_witness;
          nominal_seed = candidate;
          nominal_queries = learned_candidate.getInitConstraintPoints(getCpsNumPrePiece());
          repair_seed_from_network = has_network_guidance;
        }
        // Passing above one measured surface return does not imply that the
        // vehicle is overtopping the obstacle. A verified lateral route may
        // legitimately include some climb, so clearance and route progress,
        // not this point heuristic, decide whether it is admissible.
        // Let a verified no-plane candidate resume normal flight only if it
        // provides sustained progress from the switch state.
        bool resume_clear_handoff = false;
        if (try_clear_handoff && verified && !witness.valid)
        {
          constexpr double preview_s = 0.8;
          constexpr double min_progress_m = 0.30;
          constexpr double min_forward_speed_mps = 0.40;
          if (candidate.getTotalDuration() >= preview_s + mapless_replan_period_s_)
          {
            const double progress = (candidate.getPos(preview_s) - start_pt).dot(forward);
            const double exit_speed = candidate.getVel(preview_s).dot(forward);
            resume_clear_handoff = progress >= min_progress_m && exit_speed >= min_forward_speed_mps;
            const char *exit_trial = std::getenv("DF_RESUME_EXIT_CHECK");
            if (resume_clear_handoff && exit_trial && std::strcmp(exit_trial, "1") == 0)
            {
              constexpr double exit_horizon_s = 1.0;
              MaplessVerificationFailure exit_failure;
              const char *result = "insufficient_time_or_horizon";
              resume_clear_handoff = false;
              if (candidate.getTotalDuration() >= exit_horizon_s &&
                  ros::Time::now().toSec() + 0.018 < mapless_candidate_deadline)
              {
                struct StrictExitScope
                {
                  StrictExitScope() { strict_resume_exit = true; }
                  ~StrictExitScope() { strict_resume_exit = false; }
                } strict_exit;
                resume_clear_handoff = verifyMaplessTrajectory(
                    candidate, std::max(ros::Time::now().toSec(), planned_switch_time),
                    0.0, exit_horizon_s, false, nullptr, nullptr, true,
                    &exit_failure, nullptr, true, false, 0.0,
                    std::numeric_limits<double>::quiet_NaN(), nullptr, preparing_moving_candidate);
                result = resume_clear_handoff ? "verified" :
                    (exit_failure.reason ? exit_failure.reason : "verification failed");
                if (resume_clear_handoff &&
                    ros::Time::now().toSec() + 0.008 >= mapless_candidate_deadline)
                {
                  resume_clear_handoff = false;
                  result = "verification exhausted switch budget";
                }
              }
              ROS_INFO("DF_RESUME_EXIT accepted=%d reason=%s", resume_clear_handoff, result);
            }
            ROS_INFO("DF_CLEAR_HANDOFF candidate_eligible=%d progress_m=%.3f exit_speed_mps=%.3f",
                     resume_clear_handoff, progress, exit_speed);
          }
        }
        learned_side_valid = verified && (!observation_continuation || has_network_guidance || resume_clear_handoff) &&
            (!witness.valid || forward_progress(candidate) > 0.02);
        if (learned_side_valid)
        {
          store_candidate(learned_candidate, retimed_entry ? -1.0 : learned_cost, false,
                          resume_clear_handoff ? "clear_observation_handoff" :
                          has_network_guidance ? "learned_side" : "unguided_optimizer");
          best_side_score = side_score(candidate);
        }
        else if (has_network_guidance)
        {
          if (learned_verification_failure.incomplete_observation && !learned_witness.valid &&
              forward_progress(candidate) > 0.02)
          {
            deferMaplessRoute(candidate, touch_goal);
            // Fit two pieces through the learned route, with a reachable
            // stop endpoint and room for a rolling handoff.
            if (shortObservationEnabledInTrial() && adaptive &&
                (!observation_continuation || !mapless_route_prefix_active_) &&
                (learned_verification_failure.braking_probe || learned_verification_failure.outside_fov ||
                 learned_verification_failure.checked_through_sec >= 0.0))
            {
              // Locate short spatial prefixes even if the learned polynomial
              // spends its first second accelerating from almost zero speed.
              const std::array<double, 3> cut_distances{{0.25, 0.45, 0.70}};
              std::array<double, 3> cuts{}, midpoints{};
              Eigen::Vector3d previous = start_pt;
              double travelled = 0.0;
              const double search_end = std::min(3.0, candidate.getTotalDuration() * 0.82);
              for (double t = 0.05; t <= search_end && cuts.back() == 0.0; t += 0.05)
              {
                const Eigen::Vector3d position = candidate.getPos(t);
                travelled += (position - previous).norm();
                previous = position;
                for (std::size_t i = 0; i < cut_distances.size(); ++i)
                {
                  if (midpoints[i] == 0.0 && travelled >= 0.5 * cut_distances[i])
                    midpoints[i] = t;
                  if (cuts[i] == 0.0 && travelled >= cut_distances[i])
                    cuts[i] = t;
                }
              }
              for (int i = static_cast<int>(cuts.size()) - 1; i >= 0; --i)
              {
                if (ros::Time::now().toSec() + 0.014 >= mapless_candidate_deadline)
                  break;
                if (cuts[i] == 0.0 || midpoints[i] >= cuts[i])
                  continue;
                const Eigen::Vector3d midpoint = candidate.getPos(midpoints[i]);
                const Eigen::Vector3d endpoint = candidate.getPos(cuts[i]);
                const double distance = (midpoint - start_pt).norm() + (endpoint - midpoint).norm();
                if ((endpoint - start_pt).dot(forward) < 0.10)
                  continue;
                const double entry_speed = std::max(0.40, std::min(0.63, mapless_adaptive_speed_limit_));
                const double duration = std::max(0.65, 1.85 * distance / entry_speed);
                Eigen::Matrix3d head, tail = Eigen::Matrix3d::Zero();
                head << start_pt, start_vel, start_acc;
                tail.col(0) = endpoint;
                poly_traj::MinJerkOpt prefix;
                prefix.reset(head, tail, 2);
                Eigen::MatrixXd knot(3, 1);
                knot.col(0) = midpoint;
                prefix.generate(knot, Eigen::Vector2d::Constant(duration / 2.0));
                const auto segment = prefix.getTraj();
                if (segment.checkMaxVelRate(pp_.max_vel_ + 1e-6) &&
                    segment.checkMaxAccRate(pp_.max_acc_ + 1e-6) &&
                    verifyMaplessTrajectory(segment, std::max(ros::Time::now().toSec(), planned_switch_time),
                        0.0, -1.0, false, nullptr, nullptr, true))
                {
                  store_candidate(prefix, -1.0, false, "learned_observed_prefix");
                  use_learned_prefix = true;
                  ROS_INFO("Mapless learned prefix verified: distance=%.3fm duration=%.3fs", distance, duration);
                  break;
                }
              }
            }
          }
          ROS_INFO_THROTTLE(0.5,
              "Mapless learned candidate rejected: %s (t=%.3fs, known_hit=%d)",
              verified ? "insufficient forward progress" :
                  (learned_verification_failure.reason ? learned_verification_failure.reason : "verification failed"),
              learned_verification_failure.time_sec, learned_witness.valid);
        }
      }

      // The primary route keeps priority across scans. Spend the remaining
      // solve budget on alternatives only if it has no full verified handoff.
      for (std::size_t index = 0; !learned_side_valid && index < alternate_learned_constraints.size(); ++index)
      {
        if (ros::Time::now().toSec() + 0.018 >= mapless_candidate_deadline)
          break;
        const auto &alternate = alternate_learned_constraints[index];
        ploy_traj_opt_->setConstraintPoints(alternate);
        double alternate_cost = -1.0;
        if (!optimize_from_seed(initMJO.getTraj(), alternate_cost))
        {
          ROS_INFO_THROTTLE(0.5, "Flow alternate %zu rejected: optimizer failed", index + 1);
          continue;
        }
        const auto optimized = ploy_traj_opt_->getMinJerkOpt();
        const auto trajectory = optimized.getTraj();
        MaplessCollisionWitness alternate_hit;
        MaplessVerificationFailure alternate_failure;
        if (!has_time() || !verify_learned(trajectory, alternate_hit, alternate_failure) ||
            forward_progress(trajectory) <= 0.02)
        {
          ROS_INFO_THROTTLE(0.5, "Flow alternate %zu rejected: %s", index + 1,
                            alternate_failure.reason ? alternate_failure.reason : "deadline or progress");
          continue;
        }
        if (!has_time())
          break;
        learned_candidate = optimized;
        learned_cost = alternate_cost;
        flag_success = learned_solved = learned_side_valid = true;
        if (teacher_record_enabled_)
        {
          initial_constraint_labels = alternate;
          learned_result_planes = ploy_traj_opt_->getControlPoints();
          recorded_learned_candidate = trajectory;
        }
        store_candidate(optimized, alternate_cost, false, "learned_flow_alternate");
        best_side_score = side_score(trajectory);
        use_learned_prefix = false;
        mapless_deferred_route_stamp_ = 0.0;
        ROS_INFO("Flow alternate %zu passed the rolling checks", index + 1);
      }

      unsigned sides_tried = 0;
      // Let a verified, progressing learned route reach the normal handoff.
      // The route altitude is an optimization preference, so a side climb can
      // still pass. The independent check above enforces the configured ceiling.
      const bool should_try_sides = !learned_side_valid ||
          (!mapless_prefer_learned_guidance_ &&
           (!touch_goal || !staysBelowRouteCeiling(learned_candidate.getTraj(), 0.0, lateral_ceiling) ||
            (route_intent_matches_witness() &&
             (learned_candidate.getTraj().getPos(std::max(0.0, std::min(
                  witness.trajectory_time_sec, learned_candidate.getTraj().getTotalDuration()))) -
              witness.obstacle_point).dot(mapless_route_intent_side_) <= 0.05)));
      const bool retry_alternate_side = mapless_observed_side_retry_ && !learned_side_valid &&
                                        has_network_guidance && repair_seed_from_network && witness.valid;
      if ((mapless_geometry_detours_ || retry_alternate_side) && witness.valid && forward.squaredNorm() > 0.5 &&
          nominal_queries.cols() > 2 && should_try_sides)
      {
        Eigen::Vector3d tangent = nominal_seed.getVel(witness.trajectory_time_sec);
        tangent.z() = 0.0;
        if (tangent.norm() < 0.1)
          tangent = forward;
        tangent.normalize();
        const Eigen::Vector3d left(-tangent.y(), tangent.x(), 0.0);
        double first_side = (witness.body_position - witness.obstacle_point).dot(left) < 0.0 ? -1.0 : 1.0;
        if (route_intent_matches_witness())
        {
          const double alignment = mapless_route_intent_side_.dot(left);
          if (std::abs(alignment) > 0.5)
          {
            first_side = alignment > 0.0 ? 1.0 : -1.0;
            ROS_INFO("Mapless reusing verified route side around same obstacle (alignment=%.2f)",
                     alignment);
          }
        }
        const Eigen::Vector3d half_body = 0.5 * Eigen::Vector3d(mapless_body_x_, mapless_body_y_, mapless_body_z_);
        const bool ring_fitted = fitted_ring.sectors >= 7;
        const Eigen::Vector3d obstacle = ring_fitted ? fitted_ring.center : witness.obstacle_point;
        const double body_guard = half_body.norm() + mapless_clearance_;
        std::array<double, 2> side_extent{{0.0, 0.0}};
        double along_extent = 0.0;
        if (ring_fitted)
        {
          const Eigen::Vector3d ring_side(-fitted_ring.normal.y(), fitted_ring.normal.x(), 0.0);
          side_extent.fill(fitted_ring.half_width * std::abs(left.dot(ring_side)));
          along_extent = fitted_ring.half_width * std::abs(tangent.dot(ring_side));
        }
        if (!touch_goal)
        {
          // Use recent returns near this obstruction to place the exit outside
          // its measured edge. These extents seed the solver; other returns
          // and visibility are still checked by the independent verifier.
          std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
          for (const auto &frame : neural_cloud_history_)
          {
            const double age = plan_stamp_sec - frame.stamp;
            if (age < 0.0 || age > 0.35 || frame.frame_id != neural_odom_frame_)
              continue;
            for (const auto &point : frame.points)
            {
              const Eigen::Vector3d delta(point[0] - obstacle.x(), point[1] - obstacle.y(),
                                           point[2] - obstacle.z());
              const double patch_radius = ring_fitted ? fitted_ring.half_width + 0.18 : 0.65;
              if (std::abs(delta.z()) > 0.70 || delta.head<2>().squaredNorm() > patch_radius * patch_radius)
                continue;
              const double across = left.dot(delta);
              side_extent[0] = std::max(side_extent[0], across);
              side_extent[1] = std::max(side_extent[1], -across);
              along_extent = std::max(along_extent, std::abs(tangent.dot(delta)));
            }
          }
        }
        const auto try_side_exit = [&](const Eigen::Vector3d &side, double extent, double &cost) {
          const double goal_shift = std::max(0.0, extent + body_guard + mapless_collision_repair_buffer_ -
                                                        side.dot(start_pt - obstacle));
          const double range = std::min(mapless_max_plan_distance_,
                                       mapless_sensor_max_range_ - body_guard - mapless_body_probe_ahead_);
          if (range <= 0.65 || goal_shift >= 0.85 * range)
            return false;
          const double obstacle_along = tangent.dot(obstacle - start_pt);
          const double desired_along = obstacle_along + along_extent + body_guard + 0.30;
          const double end_along = std::min(desired_along,
                                            std::sqrt(range * range - goal_shift * goal_shift));
          if (end_along <= 0.55)
            return false;
          const double turn_along = std::max(0.18 * end_along, std::min(0.55 * end_along,
              obstacle_along - along_extent - body_guard - 0.20));
          Eigen::Matrix<double, 3, 2> knots;
          knots.col(0) = start_pt + turn_along * tangent + goal_shift * side;
          knots.col(1) = start_pt + 0.5 * (turn_along + end_along) * tangent + goal_shift * side;
          const Eigen::Vector3d exit = start_pt + end_along * tangent + goal_shift * side;
          const double speed = 0.50 * pp_.max_vel_;
          Eigen::Matrix3d head, tail;
          head << start_pt, start_vel, start_acc;
          tail << exit, speed * tangent, Eigen::Vector3d::Zero();
          Eigen::Vector3d times;
          times << std::max(0.45, (knots.col(0) - start_pt).norm() / speed),
                   std::max(0.45, (knots.col(1) - knots.col(0)).norm() / speed),
                   std::max(0.45, (exit - knots.col(1)).norm() / speed);
          poly_traj::MinJerkOpt seed;
          seed.reset(head, tail, 3);
          seed.generate(knots, times);
          ConstraintPoints planes;
          const Eigen::MatrixXd queries = seed.getInitConstraintPoints(getCpsNumPrePiece());
          planes.resize_cp(queries.cols());
          planes.points = queries;
          for (int q = 1; q < queries.cols() - 1; ++q)
          {
            if (std::abs(tangent.dot(queries.col(q) - obstacle)) > along_extent + body_guard)
              continue;
            planes.direction[q].push_back(side);
            planes.base_point[q].push_back(obstacle + (extent + half_body.norm()) * side);
          }
          ploy_traj_opt_->setConstraintPoints(planes);
          if (!optimize_from_seed(seed.getTraj(), cost))
            return false;
          const auto candidate = ploy_traj_opt_->getMinJerkOpt().getTraj();
          MaplessVerificationFailure failure;
          if (verifyMaplessTrajectory(candidate, ros::Time::now().toSec(), 0.0,
                                      candidate.getTotalDuration(), false, nullptr, nullptr, false, &failure))
            return true;
          ROS_INFO_THROTTLE(0.5, "Mapless corridor target (%.2f,%.2f,%.2f) rejected at t=%.3fs: %s",
                            exit.x(), exit.y(), exit.z(), failure.time_sec,
                            failure.reason ? failure.reason : "unspecified rejection");
          return false;
        };
        const auto replace_hit_planes = [&](ConstraintPoints &planes, std::vector<bool> &learned_rows,
                                            const MaplessCollisionWitness &hit,
                                            const Eigen::Vector3d &direction, double buffer) {
          int query = 1;
          double closest = std::numeric_limits<double>::infinity();
          for (int q = 1; q < planes.cp_size - 1; ++q)
          {
            const double d = (planes.points.col(q) - hit.body_position).squaredNorm();
            if (d < closest)
            {
              query = q;
              closest = d;
            }
          }
          const double support = half_body.dot((hit.body_rotation.transpose() * direction).cwiseAbs());
          const Eigen::Vector3d anchor = hit.obstacle_point + (support + buffer) * direction;
          for (int q = std::max(1, query - 1); q <= std::min(planes.cp_size - 2, query + 1); ++q)
          {
            learned_rows[q] = false;
            planes.direction[q].assign(1, direction);
            planes.base_point[q].assign(1, anchor);
          }
        };
        for (const double sign : {first_side, -first_side})
        {
          if (retry_alternate_side && sign == first_side)
            continue;
          const double side_start = ros::Time::now().toSec();
          if (side_start >= mapless_candidate_deadline)
            break;
          // Always leave the opposite side a share of the time remaining after
          // inference. A vertical ring fallback can only follow both sides,
          // so its reserve must not prevent either initial lateral solve.
          const double repair_share = retry_alternate_side ? 1.0 : sides_tried == 0 ? 0.5 :
              (fitted_ring.sectors >= 7 ? 0.75 : 1.0);
          const double repair_deadline = side_start +
              repair_share * (mapless_candidate_deadline - side_start);
          ++sides_tried;
          const Eigen::Vector3d direction = sign * left;
          double corridor_cost = 0.0;
          if (!retry_alternate_side && !touch_goal &&
              try_side_exit(direction, side_extent[sign > 0.0 ? 0 : 1], corridor_cost))
          {
            const auto &solution = ploy_traj_opt_->getMinJerkOpt();
            const auto candidate = solution.getTraj();
            const double score = side_score(candidate);
            if (!pending_intent_has_exit || score > best_side_score)
            {
              store_candidate(solution, corridor_cost, false, sign > 0.0 ? "left_corridor" : "right_corridor");
              flag_success = true;
              best_side_score = score;
              pending_route_intent = true;
              pending_intent_has_exit = true;
              pending_intent_obstacle = witness.obstacle_point;
              pending_intent_tangent = tangent;
              pending_intent_side = direction;
              pending_intent_exit = candidate.getPos(candidate.getTotalDuration());
            }
            continue;
          }
          if (ros::Time::now().toSec() >= repair_deadline)
            continue;
          ConstraintPoints planes = learned_constraints;
          planes.points = nominal_queries;
          std::vector<bool> learned_rows(planes.cp_size, false);
          if (has_network_guidance)
            for (int q = 0; q < planes.cp_size; ++q)
              learned_rows[q] = !planes.direction[q].empty();
          // The two sides have separate planes around this same obstacle.
          // Keep learned guidance further along the candidate for other obstacles.
          replace_hit_planes(planes, learned_rows, witness, direction, mapless_collision_repair_buffer_);
          // Repairs re-use the preceding solution as the next seed, so the
          // final path can still depend on the model even after later planes
          // have been replaced.
          const bool mixed = repair_seed_from_network ||
              std::any_of(learned_rows.begin(), learned_rows.end(), [](bool learned) { return learned; });
          ploy_traj_opt_->setConstraintPoints(planes);
          double cost;
          if (!optimize_from_seed(nominal_seed, cost))
            continue;
          flag_success = true;
          auto candidate = ploy_traj_opt_->getMinJerkOpt().getTraj();
          MaplessCollisionWitness remaining_hit;
          bool verified = retry_alternate_side
              ? candidate.checkMaxVelRate(pp_.max_vel_ + 1e-6) &&
                candidate.checkMaxAccRate(pp_.max_acc_ + 1e-6) &&
                verifyMaplessTrajectory(candidate, std::max(ros::Time::now().toSec(), planned_switch_time),
                    0.0, mapless_verification_horizon_ + mapless_replan_period_s_, false,
                    nullptr, &remaining_hit, false, nullptr, nullptr, false, touch_goal,
                    braking_preview_s, std::numeric_limits<double>::quiet_NaN(), nullptr,
                    preparing_moving_candidate)
              : certify(candidate, false, &remaining_hit);
          std::vector<Eigen::Vector3d> repaired_obstacles{witness.obstacle_point};
          unsigned repair_count = 0;
          // Multi-pillar and ring scenes can expose a sequence of distinct
          // first-return hits along one candidate. Bound retries by the
          // already enforced handoff deadline, not an arbitrary three hits.
          constexpr unsigned kMaxAdditionalObstacleRepairs = 8;
          unsigned same_surface_stagnation = 0;
          bool same_surface_reseed_used = false;
          while (!retry_alternate_side && !verified && remaining_hit.valid && repair_count < kMaxAdditionalObstacleRepairs &&
                 ros::Time::now().toSec() < repair_deadline)
          {
            const MaplessCollisionWitness hit_before_repair = remaining_hit;
            bool same_surface = false;
            for (const Eigen::Vector3d &previous : repaired_obstacles)
              if ((remaining_hit.obstacle_point - previous).norm() < 0.65)
              {
                same_surface = true;
                break;
              }

            Eigen::Vector3d repair_direction = direction;
            if (!same_surface)
            {
              // Resolve each newly encountered obstacle in the local route
              // frame. Keep this candidate on the side its body already
              // occupies when possible; this permits route turns between
              // obstacles without applying one global left/right choice.
              Eigen::Vector3d local_tangent = candidate.getVel(remaining_hit.trajectory_time_sec);
              local_tangent.z() = 0.0;
              if (local_tangent.norm() < 0.1)
                local_tangent = tangent;
              local_tangent.normalize();
              const Eigen::Vector3d local_left(-local_tangent.y(), local_tangent.x(), 0.0);
              const double lateral_side =
                  (remaining_hit.body_position - remaining_hit.obstacle_point).dot(local_left);
              const double local_sign = std::abs(lateral_side) > 0.02
                  ? (lateral_side < 0.0 ? -1.0 : 1.0) : sign;
              repair_direction = local_sign * local_left;
              repaired_obstacles.push_back(remaining_hit.obstacle_point);
            }
            if (!same_surface)
            {
              same_surface_stagnation = 0;
              same_surface_reseed_used = false;
            }

            // A witnessed collision outranks learned planes at the affected
            // neighboring query knots. Preserve other learned constraints.
            planes.points = ploy_traj_opt_->getMinJerkOpt().getInitConstraintPoints(
                getCpsNumPrePiece());
            const double repair_buffer = same_surface
                ? 2.0 * mapless_collision_repair_buffer_
                : mapless_collision_repair_buffer_;
            ROS_INFO("Mapless %s obstacle repair %u/%u: hit_t=%.3fs clearance=%.4fm same_surface=%d buffer=%.3fm",
                     sign > 0.0 ? "left" : "right", repair_count + 1,
                     kMaxAdditionalObstacleRepairs, remaining_hit.trajectory_time_sec,
                     remaining_hit.box_surface_distance, same_surface, repair_buffer);
            replace_hit_planes(planes, learned_rows, remaining_hit, repair_direction, repair_buffer);
            ploy_traj_opt_->setConstraintPoints(planes);
            const poly_traj::Trajectory previous_candidate = candidate;
            poly_traj::Trajectory repair_seed = previous_candidate;
            if (same_surface && same_surface_stagnation > 0 && !same_surface_reseed_used)
            {
              // MOCHA may make almost no progress when its tangent-normal
              // update has little component along the selected route side.
              // Shift only the two MINCO knots adjacent to this collision,
              // then let MOCHA restore a smooth trajectory under the same
              // PVA boundary states and obstacle planes.
              const int piece_count = previous_candidate.getPieceNum();
              if (piece_count >= 2 && std::isfinite(remaining_hit.trajectory_time_sec))
              {
                const Eigen::VectorXd durations = previous_candidate.getDurations();
                Eigen::MatrixXd positions = previous_candidate.getPositions();
                Eigen::MatrixXd inner_positions = positions.middleCols(1, piece_count - 1);
                double piece_start = 0.0;
                int hit_piece = piece_count - 1;
                for (int piece = 0; piece < piece_count; ++piece)
                {
                  if (remaining_hit.trajectory_time_sec <= piece_start + durations[piece] + 1e-9)
                  {
                    hit_piece = piece;
                    break;
                  }
                  piece_start += durations[piece];
                }
                const int left_knot = std::max(1, std::min(piece_count - 1, hit_piece));
                const int right_knot = std::max(1, std::min(piece_count - 1, hit_piece + 1));
                const double lateral_seed_shift =
                    std::max(0.08, std::min(0.18, mapless_collision_repair_buffer_));
                inner_positions.col(left_knot - 1) += lateral_seed_shift * repair_direction;
                if (right_knot != left_knot)
                  inner_positions.col(right_knot - 1) += lateral_seed_shift * repair_direction;
                Eigen::Matrix3d repair_head, repair_tail;
                repair_head << previous_candidate.getJuncPos(0),
                               previous_candidate.getJuncVel(0),
                               previous_candidate.getJuncAcc(0);
                repair_tail << previous_candidate.getJuncPos(piece_count),
                               previous_candidate.getJuncVel(piece_count),
                               previous_candidate.getJuncAcc(piece_count);
                poly_traj::MinJerkOpt biased_seed;
                biased_seed.reset(repair_head, repair_tail, piece_count);
                biased_seed.generate(inner_positions, durations);
                repair_seed = biased_seed.getTraj();
                same_surface_reseed_used = true;
                ROS_INFO("Mapless %s same-surface MINCO seed shifted %.3fm near knot pair %d/%d",
                         sign > 0.0 ? "left" : "right", lateral_seed_shift,
                         left_knot, right_knot);
              }
            }
            if (!optimize_from_seed(repair_seed, cost))
              break;
            candidate = ploy_traj_opt_->getMinJerkOpt().getTraj();
            ++repair_count;
            remaining_hit = MaplessCollisionWitness{};
            verified = certify(candidate, false, &remaining_hit);
            if (!verified && remaining_hit.valid)
            {
              const bool same_hit_surface =
                  (remaining_hit.obstacle_point - hit_before_repair.obstacle_point).norm() < 0.65;
              const double clearance_gain = remaining_hit.box_surface_distance -
                                            hit_before_repair.box_surface_distance;
              same_surface_stagnation = same_hit_surface && clearance_gain < 0.002
                  ? same_surface_stagnation + 1 : 0;
              if (same_surface_stagnation >= 2)
              {
                ROS_WARN("Mapless %s repair stopped after %u retries on the same surface "
                         "without 2mm clearance progress (gain=%.4fm); trying another route candidate",
                         sign > 0.0 ? "left" : "right", same_surface_stagnation, clearance_gain);
                break;
              }
            }
          }
          const double progress = forward_progress(candidate);
          const double score = side_score(candidate);
          ROS_INFO("Mapless %s candidate: obstacle_repairs=%u verified=%d progress=%.3fm last_hit_clearance=%.4fm",
                   sign > 0.0 ? "left" : "right", repair_count, verified, progress,
                   remaining_hit.valid ? remaining_hit.box_surface_distance : -1.0);
          if (!pending_intent_has_exit && progress > 0.02 && verified && score > best_side_score)
          {
            store_candidate(ploy_traj_opt_->getMinJerkOpt(), cost, false,
                            retry_alternate_side ? "observed_alternate_side" :
                            (mixed ? (sign > 0.0 ? "mixed_left" : "mixed_right")
                                   : (sign > 0.0 ? "observed_left" : "observed_right")));
            best_side_score = score;
          }
        }
      }

      const auto try_overhead = [&](const poly_traj::MinJerkOpt &solution, double cost) {
        const auto candidate = solution.getTraj();
        if (!witness.valid || forward.squaredNorm() < 0.5 || !passes_above_hit(candidate))
          return;
        const double beyond = (candidate.getPos(candidate.getTotalDuration()) - witness.obstacle_point).dot(forward);
        const bool low_obstacle_crossing = staysBelowRouteCeiling(
            candidate, 0.0, lateral_ceiling + 0.20);
        if (beyond <= body_radius + mapless_clearance_ || (sides_tried < 2 && !low_obstacle_crossing) ||
            !has_time() || !certify(candidate, false))
          return;
        store_candidate(solution, cost, true,
                        has_network_guidance ? "learned_overhead" : "verified_overhead");
      };

      if (mapless_geometry_detours_ && !candidate_selected && learned_solved)
      {
        if (teacher_record_enabled_)
          ploy_traj_opt_->setConstraintPoints(learned_result_planes);
        try_overhead(learned_candidate, learned_cost);
      }
      if (!candidate_selected && witness.valid && sides_tried == 2 &&
          fitted_ring.sectors < 7 && has_time())
      {
        // Reuse the initial plane set for an elevated alternative. Remove the preference
        // for the route altitude and keep any configured whole-body ceiling.
        ploy_traj_opt_->setMaplessRouteCeiling(std::numeric_limits<double>::infinity());
        ploy_traj_opt_->setConstraintPoints(learned_constraints);
        double cost;
        if (optimize_from_seed(initMJO.getTraj(), cost))
        {
          flag_success = true;
          const auto &solution = ploy_traj_opt_->getMinJerkOpt();
          const auto candidate = solution.getTraj();
          if (passes_above_hit(candidate))
            try_overhead(solution, cost);
          else if (forward_progress(candidate) > 0.02 && certify(candidate, false))
            store_candidate(solution, cost, false,
                            has_network_guidance ? "learned_side_climb" : "verified_side_climb");
        }
      }
      if (!candidate_selected && witness.valid && sides_tried == 2 &&
          fitted_ring.sectors >= 7 && nominal_queries.cols() > 2 && has_time())
      {
        // Try the lower route before the higher route. A ring whose aperture
        // is too small may still have usable space below its lower rim. This
        // is a separate route hypothesis, not another plane mixed with the
        // upper route. The floor guard is relative to the simulator's z=0
        // ground; the independent point-cloud/body check remains mandatory.
        ploy_traj_opt_->setMaplessRouteCeiling(std::numeric_limits<double>::infinity());
        const poly_traj::Trajectory reference_seed = nominal_seed.getTotalDuration() > 0.0
            ? nominal_seed : initMJO.getTraj();
        const double underflight_anchor_z = fitted_ring.center.z() - fitted_ring.half_height -
            vertical_support - mapless_collision_repair_buffer_;
        const double underflight_seed_height = underflight_anchor_z - mapless_clearance_ - 0.15;
        const double min_center_z = vertical_support + mapless_clearance_ + 0.05;
        const double required_underflight_z = fitted_ring.center.z() - fitted_ring.half_height -
            vertical_support - mapless_clearance_ - 0.03;
        if (required_underflight_z >= min_center_z)
        {
          const int pieces = 5;
          const Eigen::Vector3d start = reference_seed.getJuncPos(0);
          const Eigen::Vector3d target = reference_seed.getJuncPos(reference_seed.getPieceNum());
          const double start_s = fitted_ring.normal.dot(start - fitted_ring.center);
          const double target_s = fitted_ring.normal.dot(target - fitted_ring.center);
          const double crossing_half_width = body_radius + mapless_clearance_ + 0.05;
          const double ramp_in = std::max(0.20, std::min(1.8,
              -start_s - crossing_half_width - 0.15));
          const double ramp_out = std::max(0.20, std::min(1.8,
              target_s - crossing_half_width - 0.15));
          const std::array<double, 4> waypoint_s{{-crossing_half_width - ramp_in,
              -crossing_half_width, crossing_half_width,
              std::min(crossing_half_width + ramp_out, target_s - 0.15)}};
          const double baseline_denominator = std::max(1e-3, target_s - start_s);
          Eigen::MatrixXd inner(3, pieces - 1);
          for (int k = 0; k < pieces - 1; ++k)
          {
            const double ratio = std::max(0.0, std::min(1.0,
                (waypoint_s[k] - start_s) / baseline_denominator));
            const double baseline_z = start.z() + ratio * (target.z() - start.z());
            const double waypoint_z = (k == 0 || k == 3)
                ? baseline_z - 0.40 * std::max(0.0, baseline_z - underflight_seed_height)
                : std::min(baseline_z, underflight_seed_height);
            inner.col(k) = fitted_ring.center + waypoint_s[k] * fitted_ring.normal;
            inner(2, k) = waypoint_z;
          }
          Eigen::Matrix3d head, tail;
          head << start, reference_seed.getJuncVel(0), reference_seed.getJuncAcc(0);
          tail << target, reference_seed.getJuncVel(reference_seed.getPieceNum()),
                  reference_seed.getJuncAcc(reference_seed.getPieceNum());
          Eigen::VectorXd durations(pieces);
          Eigen::Vector3d previous = start;
          for (int k = 0; k < pieces; ++k)
          {
            const Eigen::Vector3d next = k < pieces - 1 ? inner.col(k) : target;
            durations[k] = std::max(0.45, (next - previous).norm() / (0.55 * pp_.max_vel_));
            previous = next;
          }
          poly_traj::MinJerkOpt underflight_seed_opt;
          underflight_seed_opt.reset(head, tail, pieces);
          underflight_seed_opt.generate(inner, durations);
          const poly_traj::Trajectory underflight_seed = underflight_seed_opt.getTraj();
          ConstraintPoints underflight_planes;
          const int points_per_piece = getCpsNumPrePiece();
          underflight_planes.resize_cp(pieces * points_per_piece + 1);
          underflight_planes.points = underflight_seed_opt.getInitConstraintPoints(points_per_piece);
          const int last_query = underflight_planes.points.cols() - 1;
          const double crossing_z = fitted_ring.center.z() - fitted_ring.half_height -
              vertical_support - mapless_clearance_ - 0.03;
          for (int q = 1; q < last_query; ++q)
          {
            const Eigen::Vector3d rel = underflight_planes.points.col(q) - fitted_ring.center;
            if (std::abs(fitted_ring.normal.dot(rel)) <= crossing_half_width + 0.45)
            {
              underflight_planes.direction[q].push_back(-Eigen::Vector3d::UnitZ());
              underflight_planes.base_point[q].push_back(
                  Eigen::Vector3d(fitted_ring.center.x(), fitted_ring.center.y(), crossing_z));
            }
          }
          ploy_traj_opt_->setConstraintPoints(underflight_planes);
          double underflight_cost = 0.0;
          ROS_INFO("Mapless ring underflight candidate: center=(%.3f,%.3f,%.3f) "
                   "opening=(%.3f,%.3f) required_crossing_z<=%.3fm seed_z=%.3fm floor_guard=%.3fm",
                   fitted_ring.center.x(), fitted_ring.center.y(), fitted_ring.center.z(),
                   2.0 * fitted_ring.half_width, 2.0 * fitted_ring.half_height,
                   required_underflight_z, underflight_seed_height, min_center_z);
          if (optimize_from_seed(underflight_seed, underflight_cost))
          {
            flag_success = true;
            const auto solution = ploy_traj_opt_->getMinJerkOpt();
            const auto candidate = solution.getTraj();
            MaplessCollisionWitness underflight_hit;
            const bool certified = certify(candidate, false, &underflight_hit);
            double crossing_min_z = 0.0, crossing_max_z = 0.0;
            const bool below_ring = ring_crossing_z_bounds(candidate, crossing_min_z, crossing_max_z) &&
                                    crossing_max_z <= crossing_z;
            const double progress = terminal_forward_progress(candidate);
            const double early_progress = forward_progress(candidate);
            ROS_INFO("Mapless ring underflight result: below_ring=%d terminal_progress=%.3fm early_progress=%.3fm "
                     "certified=%d rejection_witness=%d clearance=%.4fm t=%.3fs "
                     "body=(%.3f,%.3f,%.3f) obstacle=(%.3f,%.3f,%.3f)",
                     below_ring, progress, early_progress, certified, underflight_hit.valid,
                     underflight_hit.box_surface_distance, underflight_hit.trajectory_time_sec,
                     underflight_hit.body_position.x(), underflight_hit.body_position.y(),
                     underflight_hit.body_position.z(), underflight_hit.obstacle_point.x(),
                     underflight_hit.obstacle_point.y(), underflight_hit.obstacle_point.z());
            if (below_ring && progress > 0.02 && certified)
            {
              store_candidate(solution, underflight_cost, false, "observed_ring_underflight");
              use_ring_vertical_candidate = true;
            }
          }
        }
        else
        {
          ROS_INFO("Mapless ring underflight skipped: required center altitude %.3fm is below floor guard %.3fm",
                   required_underflight_z, min_center_z);
        }
      }
      if (!candidate_selected && witness.valid && sides_tried == 2 &&
          fitted_ring.sectors >= 7 && nominal_queries.cols() > 2 && has_time())
      {
        // When the measured aperture cannot contain the full body, construct
        // a staged climb, overflight, and descent seed after both horizontal
        // candidates fail. MOCHA remains the optimizer; the ring fit supplies
        // geometric guidance only, and live point-cloud/ray checks decide
        // whether the candidate may execute.
        ploy_traj_opt_->setMaplessRouteCeiling(std::numeric_limits<double>::infinity());
        const poly_traj::Trajectory reference_seed = nominal_seed.getTotalDuration() > 0.0
            ? nominal_seed : initMJO.getTraj();
        const double overflight_anchor_z = fitted_ring.center.z() + fitted_ring.half_height +
            vertical_support + mapless_collision_repair_buffer_;
        const double overflight_seed_height = overflight_anchor_z + mapless_clearance_ + 0.20;
        const int overflight_pieces = 5;
        const Eigen::Vector3d overflight_start = reference_seed.getJuncPos(0);
        const Eigen::Vector3d overflight_target = reference_seed.getJuncPos(reference_seed.getPieceNum());
        const double start_s = fitted_ring.normal.dot(overflight_start - fitted_ring.center);
        const double target_s = fitted_ring.normal.dot(overflight_target - fitted_ring.center);
        const double crossing_half_width = body_radius + mapless_clearance_ + 0.05;
        const double max_ramp_distance = 1.8;
        const double ramp_in = std::max(0.20, std::min(max_ramp_distance,
            -start_s - crossing_half_width - 0.15));
        const double ramp_out = std::max(0.20, std::min(max_ramp_distance,
            target_s - crossing_half_width - 0.15));
        const double s_entry_ramp = -crossing_half_width - ramp_in;
        const double s_entry = -crossing_half_width;
        const double s_exit = crossing_half_width;
        const double s_exit_ramp = std::min(crossing_half_width + ramp_out, target_s - 0.15);

        Eigen::MatrixXd overflight_inner(3, overflight_pieces - 1);
        const std::array<double, 4> waypoint_s{{s_entry_ramp, s_entry, s_exit, s_exit_ramp}};
        const double baseline_denominator = std::max(1e-3, target_s - start_s);
        for (int k = 0; k < overflight_pieces - 1; ++k)
        {
          const double ratio = std::max(0.0, std::min(1.0,
              (waypoint_s[k] - start_s) / baseline_denominator));
          const double baseline_z = overflight_start.z() + ratio *
              (overflight_target.z() - overflight_start.z());
          const double waypoint_z = (k == 0 || k == 3)
              ? baseline_z + 0.40 * std::max(0.0, overflight_seed_height - baseline_z)
              : std::max(baseline_z, overflight_seed_height);
          overflight_inner.col(k) = fitted_ring.center + waypoint_s[k] * fitted_ring.normal;
          overflight_inner(2, k) = waypoint_z;
        }
        Eigen::Matrix3d overflight_head, overflight_tail;
        overflight_head << reference_seed.getJuncPos(0), reference_seed.getJuncVel(0),
                           reference_seed.getJuncAcc(0);
        overflight_tail << reference_seed.getJuncPos(reference_seed.getPieceNum()),
                           reference_seed.getJuncVel(reference_seed.getPieceNum()),
                           reference_seed.getJuncAcc(reference_seed.getPieceNum());
        Eigen::VectorXd overflight_durations(overflight_pieces);
        Eigen::Vector3d previous_waypoint = overflight_start;
        for (int k = 0; k < overflight_pieces; ++k)
        {
          const Eigen::Vector3d next_waypoint = k < overflight_pieces - 1
              ? overflight_inner.col(k) : overflight_target;
          overflight_durations[k] = std::max(0.45,
              (next_waypoint - previous_waypoint).norm() / (0.55 * pp_.max_vel_));
          previous_waypoint = next_waypoint;
        }
        poly_traj::MinJerkOpt lifted_seed_opt;
        lifted_seed_opt.reset(overflight_head, overflight_tail, overflight_pieces);
        lifted_seed_opt.generate(overflight_inner, overflight_durations);
        const poly_traj::Trajectory overflight_seed = lifted_seed_opt.getTraj();

        ConstraintPoints overflight_planes;
        const int points_per_piece = getCpsNumPrePiece();
        overflight_planes.resize_cp(overflight_pieces * points_per_piece + 1);
        overflight_planes.points = lifted_seed_opt.getInitConstraintPoints(points_per_piece);
        int closest_query = -1;
        double closest_ring_distance = std::numeric_limits<double>::infinity();
        const int last_cost_query = overflight_planes.points.cols() - 1;
        for (int q = 1; q < last_cost_query; ++q)
        {
          const double distance = (overflight_planes.points.col(q) - fitted_ring.center).squaredNorm();
          if (distance < closest_ring_distance)
          {
            closest_ring_distance = distance;
            closest_query = q;
          }
        }
        if (closest_query > 0)
        {
          const Eigen::Vector3d upward = Eigen::Vector3d::UnitZ();
          for (int q = std::max(1, closest_query - 2);
               q <= std::min(last_cost_query - 1, closest_query + 2); ++q)
          {
            overflight_planes.direction[q].push_back(upward);
            overflight_planes.base_point[q].push_back(
                Eigen::Vector3d(fitted_ring.center.x(), fitted_ring.center.y(), overflight_anchor_z));
          }
          ploy_traj_opt_->setConstraintPoints(overflight_planes);
          double overflight_cost = 0.0;
          ROS_INFO("Mapless ring overflight fallback: center=(%.3f,%.3f,%.3f) opening=(%.3f,%.3f) "
                   "sectors=%d required_z=%.3fm seed_z=%.3fm ramp_in=%.2fm ramp_out=%.2fm "
                   "pieces=%d after both side candidates failed",
                   fitted_ring.center.x(), fitted_ring.center.y(), fitted_ring.center.z(),
                   2.0 * fitted_ring.half_width, 2.0 * fitted_ring.half_height, fitted_ring.sectors,
                   fitted_ring.center.z() + fitted_ring.half_height + vertical_support + mapless_clearance_,
                   overflight_seed_height, ramp_in, ramp_out, overflight_pieces);
          if (optimize_from_seed(overflight_seed, overflight_cost))
          {
            flag_success = true;
            poly_traj::MinJerkOpt solution = ploy_traj_opt_->getMinJerkOpt();
            poly_traj::Trajectory candidate = solution.getTraj();
            const double required_crossing_z = fitted_ring.center.z() + fitted_ring.half_height +
                                               vertical_support + mapless_clearance_;
            unsigned height_reseeds = 0;
            double crossing_min_z = 0.0, crossing_max_z = 0.0;
            bool has_ring_crossing = ring_crossing_z_bounds(candidate, crossing_min_z, crossing_max_z);
            while (has_ring_crossing && crossing_min_z < required_crossing_z &&
                   height_reseeds < 2 && has_time())
            {
              const double target_crossing_z = required_crossing_z + 0.18;
              const double lift_m = target_crossing_z - crossing_min_z;
              if (!std::isfinite(lift_m) || lift_m < 0.03 ||
                  (mapless_ceiling_m_ > 0.0 && target_crossing_z + vertical_support > mapless_ceiling_m_))
                break;

              const int piece_count = candidate.getPieceNum();
              if (piece_count < 2)
                break;
              const Eigen::VectorXd durations = candidate.getDurations();
              const Eigen::MatrixXd positions = candidate.getPositions();
              Eigen::MatrixXd inner_positions = positions.middleCols(1, piece_count - 1);
              int closest_knot = 0;
              double closest_knot_distance = std::numeric_limits<double>::infinity();
              for (int knot = 0; knot < inner_positions.cols(); ++knot)
              {
                const double signed_distance = std::abs(fitted_ring.normal.dot(
                    inner_positions.col(knot) - fitted_ring.center));
                if (signed_distance < closest_knot_distance)
                {
                  closest_knot_distance = signed_distance;
                  closest_knot = knot;
                }
              }
              std::vector<int> knots_to_raise{closest_knot};
              if (closest_knot > 0)
                knots_to_raise.push_back(closest_knot - 1);
              if (closest_knot + 1 < inner_positions.cols())
                knots_to_raise.push_back(closest_knot + 1);
              for (const int knot : knots_to_raise)
                inner_positions(2, knot) += lift_m;

              Eigen::Matrix3d repair_head, repair_tail;
              repair_head << candidate.getJuncPos(0), candidate.getJuncVel(0), candidate.getJuncAcc(0);
              repair_tail << candidate.getJuncPos(piece_count), candidate.getJuncVel(piece_count),
                             candidate.getJuncAcc(piece_count);
              poly_traj::MinJerkOpt raised_seed_opt;
              raised_seed_opt.reset(repair_head, repair_tail, piece_count);
              raised_seed_opt.generate(inner_positions, durations);
              overflight_planes.points = raised_seed_opt.getInitConstraintPoints(points_per_piece);
              const int raised_last_query = overflight_planes.points.cols() - 1;
              for (int q = 1; q < raised_last_query; ++q)
              {
                overflight_planes.direction[q].clear();
                overflight_planes.base_point[q].clear();
                const double signed_distance = fitted_ring.normal.dot(
                    overflight_planes.points.col(q) - fitted_ring.center);
                if (std::abs(signed_distance) <= crossing_half_width + 0.45)
                {
                  overflight_planes.direction[q].push_back(Eigen::Vector3d::UnitZ());
                  overflight_planes.base_point[q].push_back(Eigen::Vector3d(
                      fitted_ring.center.x(), fitted_ring.center.y(), target_crossing_z));
                }
              }
              ploy_traj_opt_->setConstraintPoints(overflight_planes);
              if (!optimize_from_seed(raised_seed_opt.getTraj(), overflight_cost))
                break;
              solution = ploy_traj_opt_->getMinJerkOpt();
              candidate = solution.getTraj();
              ++height_reseeds;
              has_ring_crossing = ring_crossing_z_bounds(candidate, crossing_min_z, crossing_max_z);
              ROS_INFO("Mapless ring overflight reseeded around crossing: attempt=%u lift=%.3fm "
                       "crossing_z_min=%.3fm required=%.3fm",
                       height_reseeds, lift_m, crossing_min_z, required_crossing_z);
            }
            MaplessCollisionWitness overflight_hit;
            bool independently_verified = certify(candidate, false, &overflight_hit);
            std::vector<Eigen::Vector3d> repaired_overflight_obstacles{witness.obstacle_point};
            unsigned overflight_repairs = 0;
            constexpr unsigned kMaxOverflightObstacleRepairs = 6;
            const Eigen::Vector3d half_body(0.5 * mapless_body_x_, 0.5 * mapless_body_y_,
                                            0.5 * mapless_body_z_);
            while (!independently_verified && overflight_hit.valid &&
                   overflight_repairs < kMaxOverflightObstacleRepairs && has_time())
            {
              const MaplessCollisionWitness hit_before_repair = overflight_hit;
              bool same_surface = false;
              for (const Eigen::Vector3d &previous : repaired_overflight_obstacles)
                if ((overflight_hit.obstacle_point - previous).norm() < 0.65)
                {
                  same_surface = true;
                  break;
                }

              Eigen::Vector3d direction;
              if (same_surface)
              {
                // If the overflight still brushes the fitted ring itself,
                // increase vertical separation instead of switching back to
                // an aperture-crossing or lateral route.
                direction = Eigen::Vector3d::UnitZ();
              }
              else
              {
                Eigen::Vector3d tangent = candidate.getVel(overflight_hit.trajectory_time_sec);
                tangent.z() = 0.0;
                if (tangent.norm() < 0.1)
                  tangent = forward;
                tangent.normalize();
                const Eigen::Vector3d local_left(-tangent.y(), tangent.x(), 0.0);
                const double side = (overflight_hit.body_position - overflight_hit.obstacle_point).dot(local_left);
                direction = (side < -0.02 ? -1.0 : 1.0) * local_left;
                repaired_overflight_obstacles.push_back(overflight_hit.obstacle_point);
              }

              overflight_planes.points = solution.getInitConstraintPoints(getCpsNumPrePiece());
              int query = 1;
              double closest = std::numeric_limits<double>::infinity();
              for (int q = 1; q < overflight_planes.cp_size - 1; ++q)
              {
                const double distance = (overflight_planes.points.col(q) -
                    overflight_hit.body_position).squaredNorm();
                if (distance < closest)
                {
                  closest = distance;
                  query = q;
                }
              }
              const double support = half_body.dot(
                  (overflight_hit.body_rotation.transpose() * direction).cwiseAbs());
              const double repair_buffer = same_surface
                  ? 2.0 * mapless_collision_repair_buffer_
                  : mapless_collision_repair_buffer_;
              const Eigen::Vector3d anchor = overflight_hit.obstacle_point +
                                              (support + repair_buffer) * direction;
              for (int q = std::max(1, query - 1);
                   q <= std::min(overflight_planes.cp_size - 2, query + 1); ++q)
              {
                // Keep the ring's upward plane and add a second local plane
                // when another obstacle blocks the same overflight route.
                overflight_planes.direction[q].push_back(direction);
                overflight_planes.base_point[q].push_back(anchor);
              }
              ROS_INFO("Mapless ring overflight obstacle repair %u/%u: t=%.3fs clearance=%.4fm "
                       "same_surface=%d direction=(%.2f,%.2f,%.2f)",
                       overflight_repairs + 1, kMaxOverflightObstacleRepairs,
                       overflight_hit.trajectory_time_sec, overflight_hit.box_surface_distance,
                       same_surface, direction.x(), direction.y(), direction.z());
              ploy_traj_opt_->setConstraintPoints(overflight_planes);
              const poly_traj::Trajectory previous_candidate = candidate;
              poly_traj::Trajectory repair_seed = previous_candidate;
              double vertical_reseed_m = 0.0;
              if (same_surface)
              {
                // MOCHA only moves each MINCO knot in the plane normal to its
                // current tangent. During a near-vertical climb, another
                // upward plane can therefore have almost no usable gradient.
                // Move the two interior knots around the witnessed segment
                // upward first, then let MOCHA refine that new MINCO seed.
                // The displacement is derived from this observed hit and the
                // oriented body support, not from a fixed flight altitude.
                const int piece_count = previous_candidate.getPieceNum();
                if (piece_count >= 2 && std::isfinite(overflight_hit.trajectory_time_sec) &&
                    std::isfinite(overflight_hit.obstacle_point.z()) &&
                    std::isfinite(support) && std::isfinite(repair_buffer))
                {
                  const Eigen::VectorXd durations = previous_candidate.getDurations();
                  Eigen::MatrixXd positions = previous_candidate.getPositions();
                  Eigen::MatrixXd inner_positions = positions.middleCols(1, piece_count - 1);
                  double segment_start = 0.0;
                  int hit_piece = piece_count - 1;
                  for (int piece = 0; piece < piece_count; ++piece)
                  {
                    if (overflight_hit.trajectory_time_sec <= segment_start + durations[piece] + 1e-9)
                    {
                      hit_piece = piece;
                      break;
                    }
                    segment_start += durations[piece];
                  }
                  const int left_knot = std::max(1, std::min(piece_count - 1, hit_piece));
                  const int right_knot = std::max(1, std::min(piece_count - 1, hit_piece + 1));
                  const double target_center_z = overflight_hit.obstacle_point.z() + support +
                      repair_buffer + mapless_clearance_ + 0.05;
                  vertical_reseed_m = std::max(0.25,
                      target_center_z - overflight_hit.body_position.z());
                  if (std::isfinite(vertical_reseed_m) && vertical_reseed_m > 0.0)
                  {
                    inner_positions(2, left_knot - 1) += vertical_reseed_m;
                    if (right_knot != left_knot)
                      inner_positions(2, right_knot - 1) += vertical_reseed_m;
                    Eigen::Matrix3d repair_head, repair_tail;
                    repair_head << previous_candidate.getJuncPos(0),
                                   previous_candidate.getJuncVel(0),
                                   previous_candidate.getJuncAcc(0);
                    repair_tail << previous_candidate.getJuncPos(piece_count),
                                   previous_candidate.getJuncVel(piece_count),
                                   previous_candidate.getJuncAcc(piece_count);
                    poly_traj::MinJerkOpt raised_seed_opt;
                    raised_seed_opt.reset(repair_head, repair_tail, piece_count);
                    raised_seed_opt.generate(inner_positions, durations);
                    repair_seed = raised_seed_opt.getTraj();
                    ROS_INFO("Mapless ring overflight raised MINCO seed around repeated hit: "
                             "piece=%d knots=(%d,%d) delta_z=%.3fm target_center_z=%.3fm",
                             hit_piece, left_knot, right_knot, vertical_reseed_m, target_center_z);
                  }
                }
              }
              if (!optimize_from_seed(repair_seed, overflight_cost))
                break;
              solution = ploy_traj_opt_->getMinJerkOpt();
              candidate = solution.getTraj();
              ++overflight_repairs;
              overflight_hit = MaplessCollisionWitness{};
              independently_verified = certify(candidate, false, &overflight_hit);
              if (!independently_verified && overflight_hit.valid)
              {
                const bool same_hit_surface = (overflight_hit.obstacle_point -
                    hit_before_repair.obstacle_point).norm() < 0.65;
                const double clearance_gain = overflight_hit.box_surface_distance -
                    hit_before_repair.box_surface_distance;
                if (same_hit_surface && clearance_gain < 0.002)
                {
                  ROS_WARN("Mapless ring overflight repair stopped on a repeated surface "
                           "without 2mm clearance progress (gain=%.4fm)", clearance_gain);
                  break;
                }
              }
            }

            if (overflight_repairs > 0)
              has_ring_crossing = ring_crossing_z_bounds(candidate, crossing_min_z, crossing_max_z);
            const bool above_ring = has_ring_crossing && crossing_min_z >= required_crossing_z;
            const double progress = terminal_forward_progress(candidate);
            const double early_progress = forward_progress(candidate);
            double peak_z = -std::numeric_limits<double>::infinity();
            const int z_samples = static_cast<int>(std::max(1.0, std::min(1024.0,
                std::ceil(candidate.getTotalDuration() / 0.025))));
            for (int sample = 0; sample <= z_samples; ++sample)
              peak_z = std::max(peak_z, candidate.getPos(
                  candidate.getTotalDuration() * sample / z_samples).z());
            ROS_INFO("Mapless ring overflight result: peak_z=%.3fm end_z=%.3fm required_crossing_z=%.3fm "
                     "crossing_z_min=%.3fm crossing_z_max=%.3fm height_reseeds=%u "
                     "above_ring=%d terminal_progress=%.3fm early_progress=%.3fm certified=%d repairs=%u rejection_witness=%d "
                     "rejection_clearance=%.4fm rejection_t=%.3fs body=(%.3f,%.3f,%.3f) "
                     "obstacle=(%.3f,%.3f,%.3f) duration=%.3fs",
                     peak_z, candidate.getPos(candidate.getTotalDuration()).z(),
                     required_crossing_z,
                     crossing_min_z, crossing_max_z, height_reseeds,
                     above_ring, progress, early_progress, independently_verified, overflight_repairs, overflight_hit.valid,
                     overflight_hit.box_surface_distance, overflight_hit.trajectory_time_sec,
                     overflight_hit.body_position.x(), overflight_hit.body_position.y(),
                     overflight_hit.body_position.z(), overflight_hit.obstacle_point.x(),
                     overflight_hit.obstacle_point.y(), overflight_hit.obstacle_point.z(),
                     candidate.getTotalDuration());
            if (above_ring && progress > 0.02 && independently_verified)
            {
              store_candidate(solution, overflight_cost, true, "observed_ring_overflight");
              use_ring_vertical_candidate = true;
            }
          }
          else
          {
            ROS_WARN("Mapless ring overflight optimizer failed before producing a candidate "
                     "(query=%d, query_distance=%.3fm)",
                     closest_query, std::sqrt(closest_ring_distance));
          }
        }
      }
      if (!pending_intent_has_exit && candidate_selected && witness.valid && !use_overhead_candidate &&
          !use_ring_vertical_candidate &&
          forward.squaredNorm() > 0.5 && nominal_seed.getTotalDuration() > 0.0)
      {
        Eigen::Vector3d intent_tangent = nominal_seed.getVel(witness.trajectory_time_sec);
        intent_tangent.z() = 0.0;
        if (intent_tangent.norm() < 0.1)
          intent_tangent = forward;
        intent_tangent.normalize();
        const Eigen::Vector3d intent_left(-intent_tangent.y(), intent_tangent.x(), 0.0);
        const auto chosen_path = best_MJO.getTraj();
        const double intent_t = std::max(0.0, std::min(witness.trajectory_time_sec,
                                                      chosen_path.getTotalDuration()));
        const double lateral_offset =
            (chosen_path.getPos(intent_t) - witness.obstacle_point).dot(intent_left);
        if (std::abs(lateral_offset) > 0.08)
        {
          pending_route_intent = true;
          pending_intent_obstacle = witness.obstacle_point;
          pending_intent_tangent = intent_tangent;
          pending_intent_side = lateral_offset > 0.0 ? intent_left : -intent_left;
        }
      }
      viewpoint_witness = witness;
      ROS_INFO("Mapless candidate selection: side_attempts=%u side_admissible=%d overhead_admissible=%d source=%s learned_solved=%d learned_usable=%d",
               sides_tried, candidate_selected && !use_overhead_candidate, use_overhead_candidate,
               selected_source, has_network_guidance && learned_solved,
               has_network_guidance && learned_side_valid);
    }

    use_learned_prefix = std::strcmp(selected_source, "learned_observed_prefix") == 0;
    if (observation_continuation && !use_deferred_candidate && !use_learned_prefix &&
        std::strcmp(selected_source, "learned_flow_alternate") != 0 &&
        std::strcmp(selected_source, "learned_side") != 0 &&
        std::strcmp(selected_source, "observed_alternate_side") != 0 &&
        std::strcmp(selected_source, "clear_observation_handoff") != 0)
      candidate_selected = false;

    if (!candidate_selected && have_ring_approach_fallback)
    {
      best_MJO = ring_approach_fallback;
      teacher_cost = ring_approach_cost;
      if (teacher_record_enabled_)
      {
        final_constraint_labels = ring_approach_labels;
        final_labels_ready = true;
        final_constraint_source = "observed_ring_approach";
      }
      flag_success = candidate_selected = use_ring_candidate = use_ring_approach = true;
    }

    const bool use_braking_candidate = mapless_mode_ && !observation_continuation && !candidate_selected &&
        solveMaplessBraking(planned_switch_time, best_MJO, teacher_cost);
    if (use_braking_candidate)
    {
      if (teacher_record_enabled_)
      {
        final_constraint_labels = ploy_traj_opt_->getControlPoints();
        final_labels_ready = true;
        final_constraint_source = "observed_braking_segment";
      }
      candidate_selected = flag_success = true;
    }

    ShortRecovery viewpoint;
    bool use_viewpoint_candidate = false;
    if (mapless_mode_ && !candidate_selected && planned_switch_time == 0.0 && start_vel.norm() < 0.10)
    {
      const Eigen::Vector3d view_target = fitted_ring.sectors >= 7 ? fitted_ring.center
          : (viewpoint_witness.valid ? viewpoint_witness.obstacle_point : local_target_pt);
      Eigen::Matrix3d head;
      head << start_pt, start_vel, start_acc;
      rememberMaplessBrakingProbe(mapless_deferred_route_stamp_ > 0.0 && deferred_route_failure.outside_fov
          ? deferred_route_failure : learned_verification_failure);
      const auto *look_probe = !touch_goal ? recentMaplessBrakingProbe(observation_look_supported) : nullptr;
      const bool try_direct_finish = touch_goal && mapless_terminal_recovery_max_m_ > 0.0 &&
          (local_target_pt - start_pt).norm() <= mapless_terminal_recovery_max_m_;
      const bool have_viewpoint = shortObservationEnabledInTrial() &&
          solveMaplessShortRecovery(head, local_target_pt, view_target, touch_goal,
                                                            mapless_candidate_deadline, viewpoint, try_direct_finish,
                                                            &viewpoint_witness, look_probe);
      // A blocked route is also a reason to acquire a new view: the obstacle
      // can be known while its sides and the next free corridor remain hidden.
      const bool needs_new_view = nominal_failure.outside_fov ||
          learned_verification_failure.outside_fov || viewpoint_witness.valid;
      // A verified stop at a new position can reveal space hidden from the
      // current position. Use a stationary scan only when no such move fits.
      if (observation_yaw && !have_viewpoint && needs_new_view &&
          maplessTurnClearOfObservedReturns(start_pt))
      {
        double yaw;
        {
          std::lock_guard<std::mutex> lock(neural_cloud_mutex_);
          yaw = neural_odom_yaw_;
        }
        const double turn = 2.0 * M_PI;
        // Scan toward the evidence that rejected the nominal or learned candidate.
        Eigen::Vector3d probe = local_target_pt;
        if (nominal_failure.outside_fov)
          probe = nominal_failure.ray_probe;
        else if (learned_verification_failure.outside_fov)
          probe = learned_verification_failure.ray_probe;
        else if (viewpoint_witness.valid)
          probe = viewpoint_witness.obstacle_point;
        const Eigen::Vector2d direction = (probe - start_pt).head<2>();
        if (direction.norm() > 0.25)
        {
          const double delta = std::remainder(std::atan2(direction.y(), direction.x()) - yaw, turn);
          *observation_yaw = yaw + (std::abs(delta) > 0.25
              ? std::max(-1.25, std::min(1.25, delta)) : 0.70);
          if(active128() && viewpoint_witness.valid && !nominal_failure.outside_fov &&
             !learned_verification_failure.outside_fov){
            const Eigen::Vector2d goal128=(local_target_pt-start_pt).head<2>();
            const double cross=direction.x()*goal128.y()-direction.y()*goal128.x();
            const double side=cross<0?-1.0:1.0;
            const double offset=std::remainder(delta+side*0.80,turn);
            *observation_yaw=yaw+std::max(-1.25,std::min(1.25,offset));
            ROS_INFO("DF_P128_SCAN delta=%.4f",*observation_yaw-yaw);
          }
        }
      }
      if (have_viewpoint)
      {
        best_MJO = viewpoint.trajectory;
        teacher_cost = viewpoint.cost;
        if (teacher_record_enabled_)
        {
          final_constraint_labels = viewpoint.planes;
          final_labels_ready = true;
          final_constraint_source = "observed_viewpoint_segment";
        }
        flag_success = candidate_selected = use_viewpoint_candidate = true;
      }
    }

    // A successful solver return is not enough for a usable replan: the
    // manager must also accept and store the trajectory before it is recorded
    // as a teacher or reported to the FSM as a successful replan.
    const bool optimizer_success = flag_success;
    if (teacher_record_enabled_ && learned_verification.now > 0.0)
    {
      const auto &previous = traj_.local_traj;
      recorded_previous_trajectory_id = previous.traj_id;
      if (!learned_verification.emergency_hold && previous.traj_id > 0 &&
          previous.duration > 0.0 && previous.traj.getPieceNum() > 0)
      {
        recorded_previous_trajectory_start = previous.start_time;
        recorded_previous_trajectory = previous.traj;
      }
    }
    const bool use_turn_look = std::isfinite(turn_look_yaw) &&
        std::strcmp(selected_source, "learned_side") == 0;
    bool retain_active_for_margin = five_frame_review_active_;
    const auto &active = traj_.local_traj;
    const double old_from = planned_switch_time - active.start_time;
    if ((compare_handoff || five_frame_review_active_) && mapless_mode_ && observation_continuation &&
        optimizer_success && candidate_selected && !maplessObservationApproachActive() &&
        !maplessBrakingActive() && !mapless_emergency_hold_latched_ &&
        !touch_goal && !use_learned_prefix && !use_ring_approach && !use_turn_look &&
        planned_switch_time >= ros::Time::now().toSec() + 0.016 &&
        active.traj_id > 0 && old_from >= 0.0 && old_from < active.duration)
    {
      // Compare the two paths at the agreed switch using the same observation
      // cutoff. ROS can receive new scans while checking, so accept the margin
      // comparison only if both calls saw the same observation history.
      const double comparison_window = five_frame_review_active_ ? 2.80 : 0.50;
      const double observation_cutoff = ros::Time::now().toSec();
      const auto old_path = active.traj;
      const auto new_path = best_MJO.getTraj();
      MaplessVerificationTrace old_trace, new_trace;
      MaplessVerificationFailure old_failure, new_failure;
      const double old_window = std::min(comparison_window, active.duration - old_from);
      const double new_window = std::min(comparison_window, new_path.getTotalDuration());
      const bool old_pass = verifyMaplessTrajectory(old_path, planned_switch_time, old_from,
          old_window, false, nullptr, nullptr, true, &old_failure, &old_trace, true, false, 0.0,
          mapless_active_look_yaw_, nullptr, false, observation_cutoff);
      const bool new_pass = verifyMaplessTrajectory(new_path, planned_switch_time, 0.0,
          new_window, false, nullptr, nullptr, true, &new_failure, &new_trace, true, false, 0.0,
          std::numeric_limits<double>::quiet_NaN(), nullptr, false, observation_cutoff);
      const bool paired = !old_trace.ray_stamps.empty() && !old_trace.odom_stamps.empty() &&
          old_trace.ray_stamps == new_trace.ray_stamps && old_trace.odom_stamps == new_trace.odom_stamps &&
          old_trace.command_stamp == new_trace.command_stamp &&
          old_trace.command_yaw == new_trace.command_yaw && old_trace.command_rate == new_trace.command_rate;
      const double old_clear = old_pass ? old_window : std::max(0.0, old_failure.checked_through_sec - old_from);
      const double new_clear = new_pass ? new_window : std::max(0.0, new_failure.checked_through_sec);
      const double reserve = std::max(0.30, planned_switch_time - observation_cutoff + 0.20);
      // Only defer an advisory switch while the old route has verified room.
      // A failed old-path check never vetoes the normal activation path.
      retain_active_for_margin = paired && old_pass && old_clear >= reserve &&
          new_clear < old_clear + 0.10;
      if (five_frame_review_active_)
        retain_active_for_margin = !paired || new_clear < old_clear + 0.12;
      ROS_INFO("DF_HANDOFF_MARGIN old_id=%d source=%s paired=%d old_pass=%d new_pass=%d "
               "old_s=%.3f new_s=%.3f retain=%d old_reason=%s new_reason=%s",
               active.traj_id, selected_source, paired, old_pass, new_pass,
               old_clear, new_clear, retain_active_for_margin,
               old_failure.reason ? old_failure.reason : "none",
               new_failure.reason ? new_failure.reason : "none");
    }
    bool trajectory_accepted = false;
    if (optimizer_success && candidate_selected && !retain_active_for_margin)
      trajectory_accepted = setLocalTrajFromOpt(best_MJO, touch_goal && !use_learned_prefix, planned_switch_time,
                                                use_learned_prefix || use_ring_approach ||
                                                    use_braking_candidate || use_viewpoint_candidate,
                                                teacher_record_enabled_ ? &activation_trace : nullptr,
                                                observation_continuation || use_deferred_candidate || use_nominal_candidate ||
                                                    std::strcmp(selected_source, "unguided_optimizer") == 0,
                                                braking_preview_s, use_turn_look ? turn_look_yaw : viewpoint.look_yaw,
                                                use_deferred_candidate || use_learned_prefix);
    if (!trajectory_accepted && !retain_active_for_margin && optimizer_success && candidate_selected &&
        (std::strcmp(selected_source, "learned_side") == 0 ||
         std::strcmp(selected_source, "learned_flow_alternate") == 0))
      deferMaplessRoute(best_MJO.getTraj(), touch_goal);
    if (cache_guides)
    {
      const bool guide_committed = initial_guide_verified && trajectory_accepted &&
          std::strcmp(selected_source, "learned_side") == 0 && world_guide.size() == 8 &&
          !use_learned_prefix && !use_braking_candidate && !use_viewpoint_candidate;
      if (guide_committed && !guide_reused)
      {
        cached_world_guide_ = world_guide;
        cached_guide_origin_ = start_pt;
        cached_guide_target_ = cstr_pts.col(cstr_pts.cols() - 1);
        cached_guide_stamp_ = plan_stamp_sec;
        cached_guide_touch_goal_ = touch_goal;
      }
      else if (!guide_committed)
      {
        cached_world_guide_.clear();
        if (guide_reused)
          ROS_INFO("DF_GUIDE_CACHE_INVALIDATED failed_handoff=1");
      }
      if (guide_committed && guide_reused)
        ROS_INFO("DF_GUIDE_CACHE_COMMIT id=%d", traj_.local_traj.traj_id);
    }
    if (mapless_mode_ && optimizer_success && candidate_selected)
    {
      if (use_nominal_candidate)
        selected_source = "nominal_no_planes";
      else if (use_ring_candidate)
        selected_source = use_ring_approach ? "observed_ring_approach" : "observed_ring_channel";
      else if (use_braking_candidate)
        selected_source = "observed_braking_segment";
      else if (use_viewpoint_candidate)
        selected_source = "observed_viewpoint_segment";
      proposal.finish(initial_guide_verified && trajectory_accepted,guide_reused,use_learned_prefix,selected_source,world_guide.size());
      diag::log("source",trajectory_accepted?traj_.local_traj.traj_id:0,0,0,selected_source);
      ROS_INFO("Mapless handoff: source=%s accepted=%d trajectory_id=%d wall_ms=%.3f",
               selected_source, trajectory_accepted, trajectory_accepted ? traj_.local_traj.traj_id : 0,
               (ros::WallTime::now() - replan_wall_start).toSec() * 1000.0);
    }
    if (used_observed_entry)
      ROS_INFO("DF_OBS_ENTRY_HANDOFF call=%llu committed=%d trajectory_id=%d",
               static_cast<unsigned long long>(neural_inference_calls_),
               trajectory_accepted && std::strcmp(selected_source, "learned_side") == 0,
               trajectory_accepted ? traj_.local_traj.traj_id : 0);
    if (trajectory_accepted && continuous_bend_candidate.getPieceNum() > 0)
    {
      const auto path = best_MJO.getTraj();
      const double duration = continuous_bend_candidate.getTotalDuration();
      bool same_curve = std::abs(path.getTotalDuration() - duration) < 1e-8;
      for (double fraction : {0.15, 0.40, 0.70, 0.95})
        same_curve = same_curve &&
            (path.getPos(fraction * duration) -
             continuous_bend_candidate.getPos(fraction * duration)).norm() < 1e-8;
      if (same_curve)
        ROS_INFO("DF_CONTINUOUS_BEND_COMMIT source=%s trajectory_id=%d", selected_source,
                 traj_.local_traj.traj_id);
    }
    if (trajectory_accepted && column_entry_candidate.getPieceNum() > 0)
    {
      const auto path = best_MJO.getTraj();
      const double duration = column_entry_candidate.getTotalDuration();
      bool same_curve = std::abs(path.getTotalDuration() - duration) < 1e-8;
      for (double fraction : {0.15, 0.40, 0.70, 0.95})
        same_curve = same_curve && (path.getPos(fraction * duration) -
            column_entry_candidate.getPos(fraction * duration)).norm() < 1e-8;
      if (same_curve)
        ROS_INFO("DF_COLUMN_ENTRY_COMMIT source=%s trajectory_id=%d", selected_source, traj_.local_traj.traj_id);
    }
    if (used_guide_retry)
      ROS_INFO("DF_GUIDE_RETRY_HANDOFF committed=%d trajectory_id=%d",
               trajectory_accepted && std::strcmp(selected_source, "learned_side") == 0,
               trajectory_accepted ? traj_.local_traj.traj_id : 0);
    if (faster_learned_entry && trajectory_accepted && std::strcmp(selected_source, "learned_side") == 0)
      ROS_INFO("DF_FASTER_ENTRY committed trajectory_id=%d", traj_.local_traj.traj_id);
    if (trajectory_accepted && use_turn_look)
      ROS_INFO("DF_TURN_PREVIEW committed trajectory_id=%d yaw=%.3f",
               traj_.local_traj.traj_id, turn_look_yaw);
    flag_success = trajectory_accepted;
    if (trajectory_accepted)
    {
      const char *review_trial = std::getenv("DF_TRIAL_FIVE_REVIEW");
      if (review_trial && std::strcmp(review_trial, "1") == 0 && first_trajectory &&
          neural_inference_calls_ > initial_inference_calls && last_successful_cloud_frames_ < 5 &&
          (std::strcmp(selected_source, "learned_side") == 0 ||
           std::strcmp(selected_source, "learned_flow_alternate") == 0))
      {
        five_frame_review_id_ = traj_.local_traj.traj_id;
        five_frame_review_deadline_ = ros::Time::now().toSec() + 0.80;
        ROS_INFO("DF_FIVE_REVIEW_ARM id=%d frames=%zu", five_frame_review_id_, last_successful_cloud_frames_);
      }
      if (!use_viewpoint_candidate && !use_braking_candidate && !use_ring_approach && !use_learned_prefix)
        mapless_deferred_route_stamp_ = 0.0;
      mapless_ring_approach_active_ = use_ring_approach;
      mapless_braking_active_ = use_braking_candidate;
      mapless_viewpoint_active_ = use_viewpoint_candidate;
      mapless_route_prefix_active_ = use_learned_prefix;
      if (use_braking_candidate)
        ROS_INFO("Mapless activated a sensor-verified braking segment while retaining the goal");
      if (use_viewpoint_candidate)
      {
        ROS_INFO("Mapless activated a short observed movement to obtain a new viewpoint");
        if (viewpoint.terminal)
          ROS_INFO("Mapless terminal recovery committed: trajectory_id=%d distance=%.3fm",
                   traj_.local_traj.traj_id, viewpoint.progress);
        rememberMaplessLateralRecovery(viewpoint);
      }
      if (std::isfinite(mapless_active_look_yaw_))
        ROS_INFO("Mapless committed moving observation: yaw=%.3f trajectory_id=%d",
                 mapless_active_look_yaw_, traj_.local_traj.traj_id);
      if (use_ring_approach && fitted_ring.sectors >= 7)
      {
        mapless_ring_approach_attempted_ = true;
        mapless_ring_approach_center_ = fitted_ring.center;
        mapless_ring_approach_attempt_stamp_ = ros::Time::now().toSec();
      }
      mapless_verified_bypass_id_ = -1;
      if (pending_route_intent)
      {
        if (std::strcmp(selected_source, "learned_side") == 0 ||
            std::strcmp(selected_source, "learned_flow_alternate") == 0)
          mapless_verified_bypass_id_ = traj_.local_traj.traj_id;
        mapless_route_intent_active_ = true;
        mapless_route_intent_has_exit_ = pending_intent_has_exit;
        mapless_route_intent_obstacle_ = pending_intent_obstacle;
        mapless_route_intent_tangent_ = pending_intent_tangent;
        mapless_route_intent_side_ = pending_intent_side;
        mapless_route_intent_stamp_ = ros::Time::now().toSec();
        if (pending_intent_has_exit)
        {
          mapless_route_intent_exit_ = pending_intent_exit;
          ROS_INFO("Mapless committed corridor target (%.2f,%.2f,%.2f)",
                   pending_intent_exit.x(), pending_intent_exit.y(), pending_intent_exit.z());
        }
        ROS_INFO("Mapless committed verified route-side intent: obstacle=(%.2f,%.2f,%.2f) side=(%.2f,%.2f,%.2f)",
                 mapless_route_intent_obstacle_.x(), mapless_route_intent_obstacle_.y(),
                 mapless_route_intent_obstacle_.z(), mapless_route_intent_side_.x(),
                 mapless_route_intent_side_.y(), mapless_route_intent_side_.z());
      }
    }

    publish_teacher_record(!optimizer_success ? "optimizer_failed"
                                               : (trajectory_accepted ? "optimizer_success"
                                                                     : "trajectory_manager_rejected"),
                           true, trajectory_accepted, teacher_cost);

    /*** STEP 3: Store and display results ***/
    cout << "Success=" << (flag_success ? "yes" : "no") << endl;
    if (flag_success)
    {
      if (use_ring_candidate)
        ROS_INFO("Mapless ring %s accepted with rolling ray coverage and body clearance",
                 use_ring_approach ? "approach" : "passage");
      if (use_overhead_candidate)
        ROS_INFO("Mapless overhead candidate accepted with rolling ray coverage and body clearance");
      if (use_ring_vertical_candidate)
        ROS_INFO("Mapless ring vertical bypass accepted: %s",
                 use_overhead_candidate ? "above" : "below");
      if (use_nominal_candidate)
        ROS_INFO("Mapless nominal MINCO trajectory accepted by the independent sensor gate");
      if (use_viewpoint_candidate)
        ROS_INFO("Mapless observed viewpoint move accepted: yaw=%.3frad progress=%.3fm obstacle_approach=%.3fm",
                 viewpoint.yaw, viewpoint.progress, viewpoint.obstacle_approach);
      static double sum_time = 0;
      static int count_success = 0;
      sum_time += (t_init + t_opt).toSec();
      count_success++;
      printf("Time:\033[42m%.3fms,\033[0m init:%.3fms, optimize:%.3fms, avg=%.3fms\n",
             (t_init + t_opt).toSec() * 1000, t_init.toSec() * 1000, t_opt.toSec() * 1000, sum_time / count_success * 1000);
      // cout << "total time:\033[42m" << (t_init + t_opt).toSec()
      //      << "\033[0m,init:" << t_init.toSec()
      //      << ",optimize:" << t_opt.toSec()
      //      << ",avg_time=" << sum_time / count_success << endl;

      cstr_pts = best_MJO.getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
      visualization_->displayOptimalList(cstr_pts, 0);

      continous_failures_count_ = 0;
    }
    else
    {
      cstr_pts = ploy_traj_opt_->getMinJerkOpt().getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
      visualization_->displayFailedList(cstr_pts, 0);

      continous_failures_count_++;
    }

    return flag_success;
  }

  bool DiffPlannerManager::computeInitState(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
      const Eigen::Vector3d &local_target_pt, const Eigen::Vector3d &local_target_vel,
      const bool flag_polyInit, const bool flag_randomPolyTraj, const double &ts,
      poly_traj::MinJerkOpt &initMJO, const double planned_switch_time)
  {

    static bool flag_first_call = true;

    if (flag_first_call || flag_polyInit || (mapless_cleared_corridor_ && !mapless_route_intent_has_exit_))
    {
      flag_first_call = false;

      /* basic params */
      Eigen::Matrix3d headState, tailState;
      Eigen::MatrixXd innerPs;
      Eigen::VectorXd piece_dur_vec;
      int piece_nums;
      constexpr double init_of_init_totaldur = kInitialPolynomialDurationS;
      headState << start_pt, start_vel, start_acc;
      tailState << local_target_pt, local_target_vel, Eigen::Vector3d::Zero();

      /* determined or random inner point */
      if (!flag_randomPolyTraj)
      {
        if (innerPs.cols() != 0)
        {
          ROS_ERROR("innerPs.cols() != 0");
        }

        piece_nums = 1;
        piece_dur_vec.resize(1);
        piece_dur_vec(0) = init_of_init_totaldur;
      }
      else
      {
        Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
        Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
        innerPs.resize(3, 1);
        innerPs = (start_pt + local_target_pt) / 2 +
                  (((double)rand()) / RAND_MAX - 0.5) *
                      (start_pt - local_target_pt).norm() *
                      horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                  (((double)rand()) / RAND_MAX - 0.5) *
                      (start_pt - local_target_pt).norm() *
                      vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);

        piece_nums = 2;
        piece_dur_vec.resize(2);
        piece_dur_vec = Eigen::Vector2d(init_of_init_totaldur / 2, init_of_init_totaldur / 2);
      }

      /* generate the init of init trajectory */
      initMJO.reset(headState, tailState, piece_nums);
      initMJO.generate(innerPs, piece_dur_vec);
      poly_traj::Trajectory initTraj = initMJO.getTraj();

      /* generate the real init trajectory */
      piece_nums = round((headState.col(0) - tailState.col(0)).norm() / pp_.polyTraj_piece_length);
      if (piece_nums < 2)
        piece_nums = 2;
      double piece_dur = init_of_init_totaldur / (double)piece_nums;
      piece_dur_vec.resize(piece_nums);
      piece_dur_vec = Eigen::VectorXd::Constant(piece_nums, ts);
      innerPs.resize(3, piece_nums - 1);
      int id = 0;
      double t_s = piece_dur, t_e = init_of_init_totaldur - piece_dur / 2;
      for (double t = t_s; t < t_e; t += piece_dur)
      {
        innerPs.col(id++) = initTraj.getPos(t);
      }
      if (id != piece_nums - 1)
      {
        ROS_ERROR("Should not happen! x_x");
        return false;
      }
      initMJO.reset(headState, tailState, piece_nums);
      initMJO.generate(innerPs, piece_dur_vec);
    }
    else /*** case 2: initialize from previous optimal trajectory ***/
    {
      if (traj_.global_traj.last_glb_t_of_lc_tgt < 0.0)
      {
        ROS_ERROR("You are initialzing a trajectory from a previous optimal trajectory, but no previous trajectories up to now.");
        return false;
      }

      /* the trajectory time system is a little bit complicated... */
      const double reference_time = planned_switch_time > 0.0
          ? planned_switch_time : ros::Time::now().toSec();
      const double passed_t_on_lctraj = reference_time - traj_.local_traj.start_time;
      double t_to_lc_end = traj_.local_traj.duration - passed_t_on_lctraj;
      if (t_to_lc_end < 0)
      {
        ROS_INFO("t_to_lc_end < 0, exit and wait for another call.");
        return false;
      }
      double t_to_lc_tgt = t_to_lc_end +
                           (traj_.global_traj.glb_t_of_lc_tgt - traj_.global_traj.last_glb_t_of_lc_tgt);
      int piece_nums = ceil((start_pt - local_target_pt).norm() / pp_.polyTraj_piece_length);
      if (piece_nums < 2)
        piece_nums = 2;

      Eigen::Matrix3d headState, tailState;
      Eigen::MatrixXd innerPs(3, piece_nums - 1);
      Eigen::VectorXd piece_dur_vec = Eigen::VectorXd::Constant(piece_nums, t_to_lc_tgt / piece_nums);
      headState << start_pt, start_vel, start_acc;
      tailState << local_target_pt, local_target_vel, Eigen::Vector3d::Zero();

      double t = piece_dur_vec(0);
      for (int i = 0; i < piece_nums - 1; ++i)
      {
        if (t < t_to_lc_end)
        {
          innerPs.col(i) = traj_.local_traj.traj.getPos(t + passed_t_on_lctraj);
        }
        else if (t <= t_to_lc_tgt)
        {
          double glb_t = t - t_to_lc_end + traj_.global_traj.last_glb_t_of_lc_tgt - traj_.global_traj.global_start_time;
          innerPs.col(i) = traj_.global_traj.traj.getPos(glb_t);
        }
        else
        {
          ROS_ERROR("Should not happen! x_x 0x88 t=%.2f, t_to_lc_end=%.2f, t_to_lc_tgt=%.2f", t, t_to_lc_end, t_to_lc_tgt);
        }

        t += piece_dur_vec(i + 1);
      }

      initMJO.reset(headState, tailState, piece_nums);
      initMJO.generate(innerPs, piece_dur_vec);
    }

    return true;
  }

  void DiffPlannerManager::getLocalTarget(
      const double planning_horizen, const Eigen::Vector3d &start_pt,
      const Eigen::Vector3d &global_end_pt, Eigen::Vector3d &local_target_pos,
      Eigen::Vector3d &local_target_vel, bool &touch_goal)
  {
    double t;
    touch_goal = false;

    traj_.global_traj.last_glb_t_of_lc_tgt = traj_.global_traj.glb_t_of_lc_tgt;

    bool leaving_corridor = false;
    if (mapless_route_intent_has_exit_)
    {
      const double now = ros::Time::now().toSec();
      const Eigen::Vector3d delta = mapless_route_intent_exit_ - start_pt;
      const double remaining_along_route = delta.dot(mapless_route_intent_tangent_);
      leaving_corridor = remaining_along_route <= 0.15;
      if (now >= mapless_route_intent_stamp_ && now - mapless_route_intent_stamp_ <= 8.0 && !leaving_corridor)
      {
        local_target_pos = mapless_route_intent_exit_;
        double exit_speed = 0.50 * pp_.max_vel_;
        if (mapless_emergency_hold_latched_)
        {
          // For a rest-to-exit quintic, an excessive terminal speed makes
          // the initial seed move backwards. Limit v*T to twice the distance
          // along the exit tangent, below the reversal boundary of 2.5*d.
          const double restart_speed = 2.0 * remaining_along_route / kInitialPolynomialDurationS;
          if (restart_speed < exit_speed)
          {
            exit_speed = restart_speed;
            ROS_INFO_THROTTLE(1.0, "Mapless short corridor restart: distance=%.3fm exit_speed=%.3fm/s",
                              remaining_along_route, exit_speed);
          }
        }
        local_target_vel = exit_speed * mapless_route_intent_tangent_;
        return;
      }
    }

    if (mapless_mode_ && (mapless_cleared_corridor_ || leaving_corridor))
    {
      // Rejoin the goal bearing from the current position after a bypass.
      // Returning to the old global centerline would steer back toward the
      // clutter the vehicle just avoided, even when another passage is open.
      const Eigen::Vector3d to_goal = global_end_pt - start_pt;
      const double remaining = to_goal.norm();
      const double horizon = std::min(planning_horizen, mapless_max_plan_distance_);
      if (remaining <= horizon)
      {
        local_target_pos = global_end_pt;
        local_target_vel.setZero();
        touch_goal = true;
      }
      else
      {
        const Eigen::Vector3d direction = to_goal / remaining;
        const double allowed_speed = std::sqrt(2.0 * pp_.max_acc_ * (remaining - horizon));
        local_target_pos = start_pt + horizon * direction;
        local_target_vel = std::min(pp_.max_vel_, allowed_speed) * direction;
      }
      return;
    }

    const double effective_horizon = mapless_mode_
                                         ? std::min(planning_horizen, mapless_max_plan_distance_)
                                         : planning_horizen;
    double t_step = effective_horizon / 20 / pp_.max_vel_;
    // double dist_min = 9999, dist_min_t = 0.0;
    for (t = traj_.global_traj.glb_t_of_lc_tgt;
         t < (traj_.global_traj.global_start_time + traj_.global_traj.duration);
         t += t_step)
    {
      Eigen::Vector3d pos_t = traj_.global_traj.traj.getPos(t - traj_.global_traj.global_start_time);
      double dist = (pos_t - start_pt).norm();

      if (dist >= effective_horizon)
      {
        local_target_pos = pos_t;
        traj_.global_traj.glb_t_of_lc_tgt = t;
        break;
      }
    }

    if ((t - traj_.global_traj.global_start_time) >= traj_.global_traj.duration - 1e-5) // Last global point
    {
      local_target_pos = global_end_pt;
      traj_.global_traj.glb_t_of_lc_tgt = traj_.global_traj.global_start_time + traj_.global_traj.duration;
      touch_goal = true;
    }

    if ((global_end_pt - local_target_pos).norm() < (pp_.max_vel_ * pp_.max_vel_) / (2 * pp_.max_acc_))
    {
      local_target_vel = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel = traj_.global_traj.traj.getVel(t - traj_.global_traj.global_start_time);
    }
  }

  bool DiffPlannerManager::setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal,
                                             const double planned_switch_time,
                                             const bool require_full_observation,
                                             MaplessActivationTrace *activation_trace,
                                             const bool extended_preview,
                                             const double braking_preview_s,
                                             const double look_yaw,
                                             const bool check_known_hits_to_end)
  {
    if (activation_trace)
    {
      *activation_trace = MaplessActivationTrace{};
      activation_trace->attempted = true;
      activation_trace->planned_switch_time = planned_switch_time;
    }
    poly_traj::Trajectory traj = opt.getTraj();
    if (mapless_mode_ && planned_switch_time != 0.0)
    {
      // Do not retime the candidate to the solver's completion time: its head
      // PVA was sampled from the old polynomial at this agreed ROS time.
      const ros::WallTime wait_start = ros::WallTime::now();
      const double first_now = ros::Time::now().toSec();
      if (activation_trace)
        activation_trace->first_schedule_check_time = first_now;
      if (!maplessSwitchScheduleValid(first_now, planned_switch_time,
              traj_.local_traj.start_time + traj_.local_traj.duration) || mapless_emergency_hold_latched_ ||
          traj_.local_traj.traj_id <= 0)
      {
        ROS_WARN_THROTTLE(1.0, "Mapless agreed switch rejected: deadline missed, too distant, or no active continuation");
        return false;
      }
      while (ros::ok())
      {
        const double now = ros::Time::now().toSec();
        const double remaining = planned_switch_time - now;
        if (!std::isfinite(now) || now < first_now ||
            (ros::WallTime::now() - wait_start).toSec() > 0.6)
        {
          mapless_switch_wait_s_ = ros::Time::now().toSec() - first_now;
          return false;
        }
        const double old_t = now - traj_.local_traj.start_time;
        // Verify only the part of the old plan that will actually execute
        // before handoff. The new plan receives the full normal horizon below.
        const double old_prefix_horizon = std::max(0.005, remaining);
        const bool old_prefix_in_range = old_t >= 0.0 &&
            old_t + std::max(0.0, remaining) <= traj_.local_traj.duration;
        const bool old_prefix_observed = old_prefix_in_range &&
            verifyMaplessTrajectory(traj_.local_traj.traj, traj_.local_traj.start_time,
                                    old_t, old_prefix_horizon, true, nullptr, nullptr,
                                    false, nullptr,
                                    activation_trace ? &activation_trace->old_prefix : nullptr, true);
        if (activation_trace)
        {
          activation_trace->old_prefix_checked = old_prefix_in_range;
          activation_trace->old_prefix_passed = old_prefix_observed;
          activation_trace->old_prefix_from = old_t;
          activation_trace->old_prefix_horizon = old_prefix_horizon;
        }
        if (!old_prefix_observed)
        {
          mapless_switch_wait_s_ = (ros::Time::now().toSec() - first_now);
          ROS_WARN_THROTTLE(1.0, "Mapless agreed switch rejected: old execution prefix is not certified");
          return false;
        }
        if (remaining <= 0.0)
          break;
        // Sensor callbacks use their own queue/spinner. Do not spin the FSM
        // recursively while this synchronous planning attempt is in flight.
        ros::WallDuration(std::min(0.005, remaining)).sleep();
      }
      mapless_switch_wait_s_ = ros::Time::now().toSec() - first_now;
      if (!ros::ok() || ros::Time::now().toSec() > planned_switch_time + 0.02)
        return false;
    }
    const double validation_start_time = ros::Time::now().toSec();
    if (activation_trace)
      activation_trace->validation_start_time = validation_start_time;
    const ros::WallTime local_commit_start = ros::WallTime::now();
    Eigen::MatrixXd cps = opt.getInitConstraintPoints(getCpsNumPrePiece());
    PtsChk_t pts_to_check;
    bool ret = ploy_traj_opt_->computePointsToCheck(traj, ConstraintPoints::two_thirds_id(cps, touch_goal), pts_to_check);
    const bool trajectory_check_complete =
        ret && !pts_to_check.empty() && !pts_to_check.back().empty();
    if (!trajectory_check_complete)
      return false;
    const double verification_horizon = mapless_emergency_hold_latched_ ? traj.getTotalDuration()
        : extended_preview ? mapless_verification_horizon_ + mapless_replan_period_s_ : -1.0;
    const char *trace_env = std::getenv("DF_HANDOFF_TRACE");
    const bool trace_candidate = trace_env && std::strcmp(trace_env, "1") == 0;
    MaplessVerificationFailure commit_failure;
    MaplessCollisionWitness commit_hit;
    diag::Commit commit132;
    std::vector<Pose129> actual129;
    actual129.reserve(64);
    struct Capture129 {
      explicit Capture129(std::vector<Pose129>& p){capture129=&p;}
      ~Capture129(){capture129=nullptr;}
    } trace129(actual129);
    const bool candidate_observed = !mapless_mode_ || verifyMaplessTrajectory(
        traj, validation_start_time, 0.0, verification_horizon, true, nullptr,
        trace_candidate ? &commit_hit : nullptr,
        require_full_observation, trace_candidate ? &commit_failure : nullptr,
        activation_trace ? &activation_trace->candidate : nullptr, false, touch_goal || check_known_hits_to_end,
        braking_preview_s, look_yaw);
    diag::log("T17",candidate_observed);
    capture129=nullptr;
    if (mapless_mode_)
      ROS_INFO("DF_SPEED_SWITCH_GATE old_id=%d checked=%d requested=%.6f planned_v=%.3f",
               traj_.local_traj.traj_id, candidate_observed, planned_switch_time, traj.getVel(0.0).norm());
    if (activation_trace)
    {
      activation_trace->candidate_checked = mapless_mode_;
      activation_trace->candidate_passed = candidate_observed;
    }
    if (!candidate_observed)
    {
      if (trace_candidate)
      {
        const auto point = commit_hit.obstacle_point;
        const auto at = traj.getPos(std::max(0.0, std::min(traj.getTotalDuration(), commit_failure.time_sec)));
        ROS_INFO("DF_HANDOFF_COMMIT_REJECT call=%llu old_id=%d t=%.3f known=%d hit=%.3f,%.3f,%.3f body=%.3f,%.3f,%.3f reason=%s",
                 static_cast<unsigned long long>(neural_inference_calls_), traj_.local_traj.traj_id,
                 commit_failure.time_sec, commit_hit.valid, point.x(), point.y(), point.z(),
                 at.x(), at.y(), at.z(), commit_failure.reason ? commit_failure.reason : "none");
      }
      ROS_WARN_THROTTLE(1.0, "Mapless trajectory rejected before activation: current observations do not certify %s",
                        mapless_emergency_hold_latched_ ? "the full recovery trajectory" : "the execution horizon");
      return false;
    }
    const double activation_time = ros::Time::now().toSec();
    if(mapless_mode_ && planned_switch_time==0.0 && arm128()!="control" && late128() &&
       (returned128<0 && guard128)){
      ROS_INFO("DF_P128_LATE_COMMIT elapsed_ms=%.2f",1000*(ros::WallTime::now().toSec()-started128));
      return false;
    }
    if (five_frame_review_active_ && activation_time > five_frame_review_deadline_)
    {
      ROS_INFO("DF_FIVE_REVIEW_DEADLINE missed at commit");
      return false;
    }
    if (activation_trace)
      activation_trace->activation_time = activation_time;
    if (mapless_mode_ && planned_switch_time > 0.0 &&
        !maplessSwitchScheduleValid(activation_time, planned_switch_time,
            traj_.local_traj.start_time + traj_.local_traj.duration))
    {
      ROS_WARN_THROTTLE(1.0, "Mapless agreed switch rejected: candidate validation missed the handoff deadline");
      return false;
    }
    if (mapless_mode_ && !maplessLocalCommitWithinBudget(
            validation_start_time, activation_time,
            (ros::WallTime::now() - local_commit_start).toSec(), mapless_observation_max_age_))
    {
      ROS_WARN_THROTTLE(1.0, "Mapless local trajectory commit exceeded the observation-age budget");
      return false;
    }
    if (mapless_mode_ && !mapless_emergency_hold_latched_ && traj_.local_traj.traj_id > 0 &&
        std::isfinite(traj_.local_traj.start_time) &&
        std::isfinite(traj_.local_traj.duration) && traj_.local_traj.duration > 0.0)
    {
      const double old_t = activation_time - traj_.local_traj.start_time;
      if (!std::isfinite(old_t) || old_t < -1e-3)
      {
        ROS_WARN_THROTTLE(1.0, "Mapless switch rejected: active trajectory clock is invalid at commit");
        return false;
      }
      const double old_t_clamped = std::max(0.0, std::min(traj_.local_traj.duration, old_t));
      const Eigen::Vector3d position_delta = traj.getPos(0.0) - traj_.local_traj.traj.getPos(old_t_clamped);
      const Eigen::Vector3d velocity_delta = traj.getVel(0.0) - traj_.local_traj.traj.getVel(old_t_clamped);
      const Eigen::Vector3d acceleration_delta = traj.getAcc(0.0) - traj_.local_traj.traj.getAcc(old_t_clamped);
      if (activation_trace)
      {
        activation_trace->position_delta = position_delta.norm();
        activation_trace->velocity_delta = velocity_delta.norm();
        activation_trace->acceleration_delta = acceleration_delta.norm();
      }
      if (!maplessPvaTransitionWithinTolerance(
              traj.getPos(0.0), traj.getVel(0.0), traj.getAcc(0.0),
              traj_.local_traj.traj.getPos(old_t_clamped),
              traj_.local_traj.traj.getVel(old_t_clamped),
              traj_.local_traj.traj.getAcc(old_t_clamped),
              mapless_switch_position_tolerance_, mapless_switch_velocity_tolerance_,
              mapless_switch_acceleration_tolerance_))
      {
        ROS_WARN_THROTTLE(1.0, "Mapless switch rejected: PVA deltas p=%.4fm v=%.4fm/s a=%.4fm/s^2; agreed_time=%.6f actual_time=%.6f wait=%.4fs",
            (traj.getPos(0.0)-traj_.local_traj.traj.getPos(old_t_clamped)).norm(),
            (traj.getVel(0.0)-traj_.local_traj.traj.getVel(old_t_clamped)).norm(),
            (traj.getAcc(0.0)-traj_.local_traj.traj.getAcc(old_t_clamped)).norm(),
            planned_switch_time, activation_time, mapless_switch_wait_s_);
        return false;
      }
      if (planned_switch_time > 0.0)
        ROS_INFO_THROTTLE(1.0, "Mapless agreed switch accepted: lateness=%.4fs wait=%.4fs PVA=(%.4f,%.4f,%.4f)",
            activation_time-planned_switch_time, mapless_switch_wait_s_,
            (traj.getPos(0.0)-traj_.local_traj.traj.getPos(old_t_clamped)).norm(),
            (traj.getVel(0.0)-traj_.local_traj.traj.getVel(old_t_clamped)).norm(),
            (traj.getAcc(0.0)-traj_.local_traj.traj.getAcc(old_t_clamped)).norm());
    }
    // Start the candidate after verification, at the actual local commit time.
    // The freshness budget above is local to verification/commit; it still
    // does not cover inference/optimization, publisher delivery, server ack,
    // or measured vehicle acceleration continuity.
    traj_.setLocalTraj(traj, pts_to_check, mapless_mode_ ? activation_time : validation_start_time);
    diag::log("commit",traj_.local_traj.traj_id);
    if(mapless_mode_ && !actual129.empty()){
      std::ostringstream buf;
      buf<<std::fixed<<std::setprecision(6);
      for(const auto& x:actual129)buf<<" "<<x.t<<","<<x.p.x()<<","<<x.p.y()<<","<<x.p.z()
        <<","<<x.q.x()<<","<<x.q.y()<<","<<x.q.z()<<","<<x.q.w();
      ROS_INFO("DF_P129_POSE id=%d start=%.9f poses=%s",traj_.local_traj.traj_id,activation_time,buf.str().c_str());
    }
    if (!startup_trajectory_published_)
    {
      startup_trajectory_published_ = true;
      ROS_INFO("DF_STARTUP_FIRST_COMMIT id=%d", traj_.local_traj.traj_id);
    }
    mapless_active_look_yaw_ = look_yaw;
    if (!require_full_observation || std::isfinite(look_yaw))
      mapless_pending_look_stamp_ = 0.0;
    if (activation_trace)
      activation_trace->committed = true;
    mapless_emergency_hold_latched_ = false;
    mapless_ring_approach_active_ = false;
    mapless_braking_active_ = false;
    mapless_viewpoint_active_ = false;
    mapless_route_prefix_active_ = false;
    return true;
  }

  bool DiffPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    auto ZERO = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << stop_pos, ZERO, ZERO;
    tailState = headState;
    poly_traj::MinJerkOpt stopMJO;
    stopMJO.reset(headState, tailState, 2);
    stopMJO.generate(stop_pos, Eigen::Vector2d(1.0, 1.0));

    // A stop trajectory is only usable after the same independent sensor
    // gate and checkpoint generation used for every other activation.
    return setLocalTrajFromOpt(stopMJO, false);
  }

  bool DiffPlannerManager::checkCollision(int drone_id)
  {
    if (traj_.local_traj.start_time < 1e9) // It means my first planning has not started
      return false;
    if (traj_.swarm_traj[drone_id].drone_id != drone_id) // The trajectory is invalid
      return false;

    double my_traj_start_time = traj_.local_traj.start_time;
    double other_traj_start_time = traj_.swarm_traj[drone_id].start_time;

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + traj_.local_traj.duration * 2 / 3,
                       other_traj_start_time + traj_.swarm_traj[drone_id].duration);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((traj_.local_traj.traj.getPos(t - my_traj_start_time) -
           traj_.swarm_traj[drone_id].traj.getPos(t - other_traj_start_time))
              .norm() < (getSwarmClearance() + traj_.swarm_traj[drone_id].des_clearance) )
      {
        return true;
      }
    }

    return false;
  }

  bool DiffPlannerManager::planGlobalTrajWaypoints(
      const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
      const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    poly_traj::MinJerkOpt globalMJO;
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << start_pos, start_vel, start_acc;
    tailState << waypoints.back(), end_vel, end_acc;
    Eigen::MatrixXd innerPts;

    if (waypoints.size() > 1)
    {

      innerPts.resize(3, waypoints.size() - 1);
      for (int i = 0; i < (int)waypoints.size() - 1; ++i)
      {
        innerPts.col(i) = waypoints[i];
      }
    }
    else
    {
      if (innerPts.size() != 0)
      {
        ROS_ERROR("innerPts.size() != 0");
      }
    }

    globalMJO.reset(headState, tailState, waypoints.size());

    double des_vel = pp_.max_vel_ / 1.5;
    Eigen::VectorXd time_vec(waypoints.size());

    for (int j = 0; j < 2; ++j)
    {
      for (size_t i = 0; i < waypoints.size(); ++i)
      {
        time_vec(i) = (i == 0) ? (waypoints[0] - start_pos).norm() / des_vel
                               : (waypoints[i] - waypoints[i - 1]).norm() / des_vel;
      }

      globalMJO.generate(innerPts, time_vec);

      if (globalMJO.getTraj().getMaxVelRate() < pp_.max_vel_ ||
          start_vel.norm() > pp_.max_vel_ ||
          end_vel.norm() > pp_.max_vel_)
      {
        break;
      }

      if (j == 2)
      {
        ROS_WARN("Global traj MaxVel = %f > set_max_vel", globalMJO.getTraj().getMaxVelRate());
        cout << "headState=" << endl
             << headState << endl;
        cout << "tailState=" << endl
             << tailState << endl;
      }

      des_vel /= 1.5;
    }

    auto time_now = ros::Time::now();
    traj_.setGlobalTraj(globalMJO.getTraj(), time_now.toSec());
    mapless_adaptive_speed_limit_ = std::numeric_limits<double>::infinity();
    mapless_adaptive_scan_stamp_ = 0.0;
    mapless_adaptive_clear_scans_ = 0;
    mapless_ring_approach_active_ = false;
    mapless_ring_approach_attempted_ = false;
    mapless_viewpoint_active_ = false;
    mapless_route_prefix_active_ = false;
    mapless_route_intent_active_ = false;
    mapless_route_intent_has_exit_ = false;
    mapless_cleared_corridor_ = false;
    mapless_deferred_route_stamp_ = 0.0;

    if (mapless_mode_ && mapless_geometry_detours_)
    {
      // Keep a lateral altitude preference for the optional geometric
      // detours, which try an elevated candidate separately if needed.
      constexpr double altitude_margin_m = 0.10;
      double requested_max_z = start_pos.z();
      for (const Eigen::Vector3d &waypoint : waypoints)
        requested_max_z = std::max(requested_max_z, waypoint.z());
      mapless_route_ceiling_m_ = requested_max_z + altitude_margin_m;
      ROS_INFO("Mapless lateral candidates prefer center altitude at or below %.3fm", mapless_route_ceiling_m_);
    }

    return true;
  }

} // namespace diff_planner

// e09bdb445f75da23ec1e2385df78ab82293e4f09b2119fe9eece290819ebc498

// c8f704c4516e4cd00fb5ca122711fb489ea51346cda7fb0ee93848886cb91039