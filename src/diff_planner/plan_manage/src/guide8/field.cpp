// Read-only, one static five-frame request per process. No FSM or command publisher.
#include "mid360.hpp"
#include <plan_manage/planner_manager.h>
#include <plan_manage/panoramic_ray_grid.hpp>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <chrono>
#include <iomanip>
#include <map>

constexpr double diff_planner::PanoramicRayGrid::nominal_horizontal_deg;
constexpr double diff_planner::PanoramicRayGrid::nominal_vertical_deg;

namespace diff_planner {
using mid360::need;
struct FieldReplay {
  using M=DiffPlannerManager;
  using O=nav_msgs::Odometry;
  using Cloud=sensor_msgs::PointCloud2;
  using V=Eigen::Vector3d;
  using Clock=std::chrono::steady_clock;
  static double ms(Clock::time_point start){
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
  }
  static void run(ros::NodeHandle& nh,char** argv){
    const std::string arm=argv[3],cloud=argv[5],odom=argv[6],raw=argv[7];
    const int index=std::stoi(argv[4]); // zero based odometry index
    need(index>=5 && (arm=="A"||arm=="B"||arm=="C"),"bad case");
    need(nh.param<bool>("manager/mapless_pointcloud",false) &&
         nh.param<std::string>("manager/trajectory_optimizer","")=="mocha" &&
         !nh.param<bool>("teacher_record_enabled",false) &&
         !nh.param<bool>("mapless/no_return_is_free_to_max_range",true),"unsafe config");
    mid360::Adapter adapter;
    adapter.configure(argv[2],argv[8],argv[9]);
    need(adapter.enabled,"calibration required");
    rosbag::Bag bag(argv[1],rosbag::bagmode::Read);
    std::vector<O::ConstPtr> poses;
    ros::Time begin,end;
    for(auto &msg:rosbag::View(bag,rosbag::TopicQuery({odom}))){
      auto o=msg.instantiate<O>();
      need(o && o->header.frame_id==argv[8] && o->child_frame_id==argv[9],"bad odom frame");
      if(int(poses.size())==index-5)begin=msg.getTime();
      poses.push_back(o);
      if(int(poses.size())==index+1){end=msg.getTime();break;}
    }
    need(int(poses.size())==index+1,"missing odometry");
    std::map<uint64_t,Cloud::ConstPtr> registered;
    std::vector<std::vector<mid360::Hit>> scans;
    double decode=0;
    // Retrospective event time. Bag receipt order may lag firing time.
    for(auto &msg:rosbag::View(bag,rosbag::TopicQuery({cloud,raw}),begin-ros::Duration(.3),end+ros::Duration(.3))){
      if(msg.getTopic()==cloud){
        auto c=msg.instantiate<Cloud>();
        need(c && c->header.frame_id==argv[8],"invalid registered cloud");
        need(registered.emplace(c->header.stamp.toNSec(),c).second,"duplicate cloud");
      } else {
        auto r=msg.instantiate<mid360::Wire>();
        need(bool(r),"missing CustomMsg");
        auto start=Clock::now();
        adapter.ingest(*r);
        need(adapter.error.empty(),adapter.error.c_str());
        scans.emplace_back(std::move(adapter.scans.back()));
        adapter.scans.clear();
        decode+=ms(start);
      }
    }
    M::OfflineAudit audit;
    M m;
    m.offline_=&audit;
    m.initPlanModules(nh,PlanningVisualization::Ptr(new PlanningVisualization(nh)));
    V pos=V::Zero(),origin=V::Zero();
    std::vector<mid360::Ray> recent;
    std::vector<V> latest,rawLatest;
    Eigen::Matrix3d R;
    double prep=0;
    for(int i=index-5;i<=index;++i){
      auto start=Clock::now();
      auto o=poses[i];
      auto stamp=o->header.stamp;
      ros::Time::setNow(stamp);
      m.neuralOdomCallback(o);
      adapter.update(*o);
      need(!adapter.poses.empty(),"invalid pose");
      auto& b=adapter.poses.back();
      pos=b.p; R=b.q.toRotationMatrix();
      if(i==index-5){origin=pos; continue;}
      need(adapter.poses.size()>=2 && (pos-origin).norm()<.05,"static bracket required");
      const auto& a=adapter.poses[adapter.poses.size()-2];
      need(b.ns>a.ns && b.ns-a.ns<=mid360::ageNS,"pose gap");
      auto c=registered.at(b.ns);
      M::ObservedCloudFrame frame;
      frame.stamp=stamp.toSec();frame.frame_id=o->header.frame_id;
      size_t n=0;
      for(const auto& scan:scans)for(const auto& h:scan){
        if(h.ns<=a.ns||h.ns>b.ns)continue;
        auto ray=mid360::transform(a,b,h,adapter.cal);
        const V v=ray.end();
        if(b.ns-h.ns>mid360::ageNS)continue;
        if(poses.back()->header.stamp.toNSec()-h.ns<=mid360::ageNS-1000000)recent.push_back(ray);
        if((v-pos).norm()<=5. && (v-pos).norm()>=.1){
          if(i==index)rawLatest.push_back(v);
          frame.points.push_back({float(v.x()),float(v.y()),float(v.z())});
          ++n;
        }
      }
      need(n>0,"no bracketed hits");
      m.neuralCloudCallback(c);
      need(int(m.neural_cloud_history_.size())==i-index+5,"invalid registered history");
      auto& reg=m.neural_cloud_history_.back();
      reg.points.erase(std::remove_if(reg.points.begin(),reg.points.end(),[&](const auto& h){
        double d=(V(h[0],h[1],h[2])-pos).norm();return d<.1||d>5.;
      }),reg.points.end());
      need(!reg.points.empty(),"empty registered frame");
      if(i==index)for(const auto& h:reg.points)latest.emplace_back(h[0],h[1],h[2]);
      if(arm!="A")reg=std::move(frame);
      prep+=ms(start);
    }
    need(!recent.empty(),"no fresh returns");
    auto t=Clock::now();
    mid360::RayIndex lookup(recent);
    audit.field_support=[&](const V& p){return lookup.supported(p);};
    auto hits=std::make_shared<M::ObservedRayFrame>();
    hits->stamp=poses.back()->header.stamp.toSec();
    hits->frame_id=argv[8];
    for(const auto& r:recent){
      hits->hits_by_x.push_back({r.end(),hits->hits_by_x.size()});
      if(arm=="C")audit.dense.push_back(r.end());
    }
    std::sort(hits->hits_by_x.begin(),hits->hits_by_x.end(),[](const auto& a,const auto& b){
      return a.position.x()<b.position.x();
    });
    m.mapless_ray_history_.push_back(hits);
    const double build=ms(t),now=hits->stamp+.001;
    ros::Time::setNow(ros::Time(now));
    V forward=R.col(0);forward.z()=0;need(forward.norm()>.5,"bad heading");forward.normalize();
    t=Clock::now();
    m.reboundReplan(pos,V::Zero(),V::Zero(),pos+4*forward,V::Zero(),true,false,true);
    const double plan=ms(t);
    std::ofstream points("points.csv");
    points.exceptions(std::ios::failbit|std::ios::badbit);
    points<<"index,x,y,z,registered_blocked,raw_blocked,raw_latest_blocked\n"<<std::setprecision(12);
    std::ofstream body("body.csv");
    body.exceptions(std::ios::failbit|std::ios::badbit);
    body<<"dx,dy,dz,range,center_distance\n";
    for(const auto& ray:recent)if(mid360::obstructed(pos,R,ray.end())){
      V v=R.transpose()*(ray.end()-pos);
      body<<v.x()<<','<<v.y()<<','<<v.z()<<','<<ray.range<<','<<(pos-ray.end()).norm()<<'\n';
    }
    body.close();
    int regCount=0,rawCount=0,k=0;
    double fast=0,slow=0;
    for(const auto& v:audit.guides){
      bool reg=std::any_of(latest.begin(),latest.end(),[&](const V& x){return mid360::obstructed(v,R,x);});
      bool single=std::any_of(rawLatest.begin(),rawLatest.end(),[&](const V& x){return mid360::obstructed(v,R,x);});
      auto timer=Clock::now();
      bool block=lookup.blocked(v,R);
      bool support=lookup.supported(v);
      fast+=ms(timer);
      timer=Clock::now();
      bool exact=std::any_of(recent.begin(),recent.end(),[&](const mid360::Ray& x){return mid360::obstructed(v,R,x.end());});
      need(block==exact && support==mid360::evidence(v,recent),"index mismatch");
      slow+=ms(timer);
      regCount+=reg;rawCount+=block;
      points<<++k<<','<<v.x()<<','<<v.y()<<','<<v.z()<<','<<reg<<','<<block<<','<<single<<'\n';
    }
    points.close();
    bool pass=false;
    double check=0;
    MaplessVerificationFailure fail;
    MaplessCollisionWitness hit;
    if(audit.guided && audit.solved){
      auto& traj=audit.candidate;
      const double duration=traj.getTotalDuration();
      need(std::isfinite(duration)&&duration>0&&duration<120,"bad trajectory");
      audit.probes=0;audit.max_reach=0;
      t=Clock::now();
      pass=m.verifyMaplessTrajectory(traj,now,0,-1,true,nullptr,&hit,true,&fail,nullptr,true,true);
      check=ms(t);
      need(!pass||audit.probes>0,"no braking checks");
      std::ofstream path("trajectory.csv");
      path.exceptions(std::ios::failbit|std::ios::badbit);
      path<<"t,x,y,z,speed\n"<<std::setprecision(12);
      for(int j=0;j<=std::ceil(duration/.02);++j){
        double s=std::min(duration,j*.02);V v=traj.getPos(s);
        need(v.allFinite()&&traj.getVel(s).allFinite(),"invalid candidate");
        path<<s<<','<<v.x()<<','<<v.y()<<','<<v.z()<<','<<traj.getVel(s).norm()<<'\n';
      }
      path.close();
    }
    std::ofstream out("result.tsv");
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"arm\tframe\tstamp_ns\trays\tsampled\tguides\treg_B\traw_B\tguided\tsolved\tpassed\tprobes\tdecode_ms\tprep_ms\tindex_ms\tplan_ms\tinput_infer_ms\tgeometry_ms\tmocha_ms\tcheck_ms\tindexed_ms\tlinear_ms\treason\n"
       <<arm<<'\t'<<index<<'\t'<<poses.back()->header.stamp.toNSec()<<'\t'<<recent.size()<<'\t'
       <<audit.sampled.size()<<'\t'<<k<<'\t'<<regCount<<'\t'<<rawCount<<'\t'<<audit.guided<<'\t'
       <<audit.solved<<'\t'<<pass<<'\t'<<audit.probes<<'\t'<<decode<<'\t'<<prep<<'\t'<<build<<'\t'
       <<plan<<'\t'<<audit.inference_ms<<'\t'<<audit.geometry_ms<<'\t'<<audit.solve_ms<<'\t'<<check<<'\t'<<fast<<'\t'<<slow<<'\t'
       <<(!audit.guided?"no guided candidate":!audit.solved?"MOCHA rejected":pass?"ok":fail.reason?fail.reason:"rejected")<<'\n';
    out.close();
  }
};
}
int main(int argc,char**argv){
  if(argc!=10)return 2;
  try{
    ros::init(argc,argv,"guide8_field_offline");
    ros::NodeHandle nh("~");
    diff_planner::FieldReplay::run(nh,argv);
    return 0;
  }catch(const std::exception& e){fprintf(stderr,"%s\n",e.what());return 1;}
}
