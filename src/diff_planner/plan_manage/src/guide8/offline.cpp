// Simulation snapshots only. No FSM, trajectory server, or command publisher.
#include <plan_manage/planner_manager.h>
#include <plan_manage/panoramic_ray_grid.hpp>
#include <fstream>
#include <iomanip>
#include <cstring>

constexpr double diff_planner::PanoramicRayGrid::nominal_horizontal_deg;
constexpr double diff_planner::PanoramicRayGrid::nominal_vertical_deg;

namespace diff_planner {
struct MaplessReplanReplay {
  using V = Eigen::Vector3d;
  static void require(bool ok, const char *msg) {
    if (!ok) throw std::runtime_error(msg);
  }

  static int run(ros::NodeHandle &nh, const char *path) {
    require(nh.param<bool>("manager/mapless_pointcloud", false) &&
            nh.param<std::string>("manager/trajectory_optimizer", "") == "mocha" &&
            !nh.param<bool>("teacher_record_enabled", false) &&
            !nh.param<bool>("mapless/no_return_is_free_to_max_range", true), "invalid offline configuration");
    DiffPlannerManager::OfflineAudit audit;
    DiffPlannerManager m;
    m.offline_ = &audit;
    m.initPlanModules(nh, PlanningVisualization::Ptr(new PlanningVisualization(nh)));
    std::ifstream in(path, std::ios::binary);
    in.exceptions(std::ios::badbit | std::ios::failbit);
    V pos, vel;
    double last = 0;
    for (int i=0; i<5; ++i) {
      double x[11];
      in.read(reinterpret_cast<char*>(x), sizeof x);
      for (double a : x) require(std::isfinite(a), "invalid state");
      require(x[0]>last && x[0]<4294967294., "bad time");
      last=x[0];
      pos=Eigen::Map<V>(x+1);
      vel=Eigen::Map<V>(x+8);
      require(std::abs(Eigen::Map<Eigen::Vector4d>(x+4).norm()-1)<1e-4, "bad attitude");
      nav_msgs::OdometryPtr o(new nav_msgs::Odometry);
      o->header.frame_id="world";
      o->header.stamp.fromSec(last);
      ros::Time::setNow(o->header.stamp);
      auto &p=o->pose.pose;
      p.position.x=x[1]; p.position.y=x[2]; p.position.z=x[3];
      p.orientation.x=x[4]; p.orientation.y=x[5]; p.orientation.z=x[6]; p.orientation.w=x[7];
      auto &v=o->twist.twist.linear;
      v.x=x[8]; v.y=x[9]; v.z=x[10];
      m.neuralOdomCallback(o);
      sensor_msgs::PointCloud2Ptr rays(new sensor_msgs::PointCloud2);
      rays->header=o->header;
      rays->width=728; rays->height=112; rays->point_step=16;
      rays->row_step=rays->width*16;
      for (const char *name : {"x","y","z","intensity"}) {
        sensor_msgs::PointField f;
        f.name=name; f.datatype=f.FLOAT32; f.count=1; f.offset=rays->fields.size()*4;
        rays->fields.push_back(f);
      }
      sensor_msgs::PointCloud2Ptr hits(new sensor_msgs::PointCloud2(*rays));
      rays->data.resize(rays->row_step*rays->height);
      in.read(reinterpret_cast<char*>(rays->data.data()), rays->data.size());
      for (size_t k=0;k<rays->data.size();k+=16) {
        float r[4];
        std::memcpy(r,rays->data.data()+k,16);
        for(float a:r) require(std::isfinite(a),"invalid endpoint");
        require(r[3]==0 || r[3]==1 || r[3]==2,"invalid ray state");
        if(r[3]==1) hits->data.insert(hits->data.end(),rays->data.begin()+k,rays->data.begin()+k+16);
      }
      hits->height=1; hits->row_step=hits->data.size(); hits->width=hits->row_step/16;
      m.maplessRayCallback(rays);
      m.neuralCloudCallback(hits);
    }
    require(in.peek()==EOF && m.mapless_ray_history_.size()==5 && m.neural_cloud_history_.size()==5,
            "invalid snapshot length or history");
    const double now=last+.001;
    ros::Time::setNow(ros::Time(now));
    // Same fixed local task for both checks. Never use a future executed waypoint.
    m.reboundReplan(pos,vel,V::Zero(),pos+V(4,0,0),V::Zero(),true,false,true);
    require(audit.guided,"no eight-point guided solve attempted");
    require(audit.solved,"MOCHA did not solve");
    auto &traj=audit.candidate;
    const double duration=traj.getTotalDuration();
    require(std::isfinite(duration) && duration>0 && duration<120,"invalid MOCHA duration");
    std::ofstream csv("trajectory.csv");
    csv.exceptions(std::ios::failbit|std::ios::badbit);
    csv<<"time_s,x,y,z,speed_mps\n"<<std::setprecision(12);
    for(int i=0;i<=std::ceil(duration/.02);++i) {
      double t=std::min(duration,i*.02);
      V p=traj.getPos(t);
      require(p.allFinite() && traj.getVel(t).allFinite(),"invalid MOCHA output");
      csv<<t<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','<<traj.getVel(t).norm()<<'\n';
    }
    csv.close();
    std::ofstream out("checks.tsv");
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"case\tpassed\tprobes\tmax_reach_m\treject_time_s\treason\n";
    auto check=[&](const char *name, bool full=true) {
      audit.probes=0; audit.max_reach=0;
      MaplessVerificationFailure failure;
      MaplessCollisionWitness hit;
      bool pass=m.verifyMaplessTrajectory(traj,now,0,-1,true,nullptr,&hit,full,&failure,nullptr,full,true);
      require(!pass || audit.probes>0,"no braking evidence");
      out<<name<<'\t'<<pass<<'\t'<<audit.probes<<'\t'<<audit.max_reach<<'\t'<<(pass ? -1. : failure.time_sec)<<'\t'
         <<(failure.reason?failure.reason:(pass?"ok":"rejected"))<<'\n';
      return pass;
    };
    check("returns_only");
    // Counterfactual for simulator state 0 only. State 2 remains invalid.
    m.mapless_no_return_is_free_=true;
    check("sim_rolling",false);
    check("sim_explicit_misses");
    m.mapless_no_return_is_free_=false;
    ros::Time::setNow(ros::Time(now+1));
    require(!check("stale"),"stale data accepted");
    ros::Time::setNow(ros::Time(now));
    auto frame=std::make_shared<DiffPlannerManager::ObservedRayFrame>(*m.mapless_ray_history_.back());
    frame->hits_by_x={{pos,0}};
    frame->rays[0].state=1;
    for(int j=0;j<3;++j) frame->rays[0].endpoint[j]=pos[j];
    m.mapless_ray_history_.back()=frame;
    require(!check("injected_body_hit"),"body hit accepted");
    out.close();
    return 0;
  }
};
}
int main(int argc,char **argv) {
  if(argc!=2) return 2;
  try {
    ros::init(argc,argv,"guide8_offline");
    ros::NodeHandle nh("~");
    return diff_planner::MaplessReplanReplay::run(nh,argv[1]);
  } catch(const std::exception &e) { ROS_ERROR("%s",e.what()); return 1; }
}
