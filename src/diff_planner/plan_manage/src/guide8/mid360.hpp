#pragma once
#include <optimizer/guide8_body.hpp>
#include "sensor.hpp"
#include <topic_tools/shape_shifter.h>
#include <nav_msgs/Odometry.h>
#include <deque>
#include <fstream>

// Ground diagnostic. Never produce a simulated "miss" from missing XYZ.
namespace mid360 {
using V=Eigen::Vector3d;
using Q=Eigen::Quaterniond;
using Wire=topic_tools::ShapeShifter;
constexpr uint64_t ageNS=200000000;
constexpr double margin=.02;
inline V halfExtents(){ return .5*V(guide8_body::x,guide8_body::y,guide8_body::z); }
inline V bodyCorner(int k){ return halfExtents().cwiseProduct(V(k&1?1:-1,k&2?1:-1,k&4?1:-1)); }
struct Pose {uint64_t ns; V p; Q q;};
struct Hit {uint64_t ns; V p;};
struct Ray {V origin,dir; double range; V end()const{return origin+range*dir;}};
struct Audit {
  int blocked=0,unknown=0,supported=0;
  size_t rays=0;
  std::string states;  // one B (blocked), U (unknown) or S (supported) per guide
  std::string reason="no_bracketed_returns";
};
inline void need(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}

struct Calibration {
  std::string world,body,lidar;
  int id=-1;
  V t;
  Eigen::Matrix3d R;
  void load(const std::string& path,const std::string& w,const std::string& b){
    std::ifstream f(path);
    f>>world>>body>>lidar>>id>>t.x()>>t.y()>>t.z();
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)f>>R(i,j);
    std::string extra;
    need(f && !(f>>extra) && world==w && body==b && world!=body && lidar!=world &&
         !lidar.empty() && id>=0 && id<=255 && t.allFinite() && R.allFinite() &&
         (R.transpose()*R-Eigen::Matrix3d::Identity()).norm()<1e-5 &&
         std::abs(R.determinant()-1)<1e-5,"Missing/invalid body_from_lidar calibration");
  }
};

inline Ray transform(const Pose& a,const Pose& b,const Hit& h,const Calibration& cal){
  need(a.ns<b.ns && b.ns-a.ns<=ageNS && a.ns<=h.ns && h.ns<=b.ns,"unbracketed time");
  const double u=double(h.ns-a.ns)/(b.ns-a.ns);
  const Q rot=a.q.slerp(u,b.q).normalized();
  const V origin=a.p+u*(b.p-a.p)+rot*cal.t;
  const V delta=rot*(cal.R*h.p);
  return {origin,delta.normalized(),delta.norm()};
}

// A single point may have supporting evidence. This is NOT a trajectory clearance verdict.
inline bool evidence(const V& p,const std::vector<Ray>& rays){
  static const p142::Grid grid(p142::config());
  bool found=false;
  for(const auto& r:rays){
    const V x=p-r.origin;
    const double along=x.dot(r.dir);
    if(along<=0)continue;
    const double d=x.norm();
    if(d<=.05 || d+margin>5.)continue;
    const double lateral=(x-along*r.dir).norm();
    if(lateral>grid.cellRadius(d))continue;
    if(r.range<along+margin+lateral)return false; // nearer hit occludes this direction
    found=true;
  }
  return found;
}
inline bool obstructed(const V& center,const Eigen::Matrix3d& R,const V& hit){
  const V local=R.transpose()*(hit-center);
  return (local.cwiseAbs()-halfExtents()).cwiseMax(0.).norm()<=margin;
}

// Short-lived index. Buckets only prune impossible candidates; exact tests
// still use each ray's actual origin, direction and range.
struct RayIndex {
  static constexpr int bins=128;
  std::array<std::vector<size_t>,bins> byZ,byX;
  const std::vector<Ray>& rays;
  V origin=V::Zero();
  double drift=0;
  static int bin(double x,double span){
    return std::max(0,std::min(bins-1,int(std::floor((1+x/span)*(.5*bins)))));
  }
  explicit RayIndex(const std::vector<Ray>& input):rays(input){
    if(input.empty())return;
    origin=input.front().origin;
    for(size_t i=0;i<input.size();++i){
      const auto& r=input[i];
      drift=std::max(drift,(r.origin-origin).norm());
      byZ[bin(r.dir.z(),1)].push_back(i);
      byX[bin(r.end().x()-origin.x(),5)].push_back(i);
    }
  }
  bool blocked(const V& p,const Eigen::Matrix3d& R)const{
    double x=p.x()-origin.x(),radius=guide8_body::radius()+margin+1e-8;
    for(int k=bin(x-radius,5);k<=bin(x+radius,5);++k)
      for(auto i:byX[k])if(obstructed(p,R,rays[i].end()))return true;
    return false;
  }
  bool supported(const V& p)const{
    if(rays.empty())return false;
    static const p142::Grid grid(p142::config());
    const V delta=p-origin;
    const double d=delta.norm();
    if(d<=drift+.05)return evidence(p,rays);
    // If p is within a ray tube then |delta - along*dir| <= drift + tube.
    // Normalizing to a unit direction increases this error by at most 2/d.
    const double dz=2*(drift+grid.cellRadius(d+drift))/d+1e-8;
    const double z=delta.z()/d;
    bool seen=false;
    for(int k=bin(z-dz,1);k<=bin(z+dz,1);++k)
      for(auto i:byZ[k]){
        const auto& r=rays[i];
        const V x=p-r.origin;
        double along=x.dot(r.dir),range=x.norm();
        if(along<=0||range<=.05||range+margin>5.)continue;
        double side=(x-along*r.dir).norm();
        if(side>grid.cellRadius(range))continue;
        if(r.range<along+margin+side)return false;
        seen=true;
      }
    return seen;
  }
};

struct Adapter {
  bool enabled=false;
  Calibration cal;
  std::deque<std::vector<Hit>> scans;
  std::deque<Pose> poses;
  std::vector<Ray> rays;
  uint64_t last=0,lastBase=0,oldest=0;
  unsigned bad=0,received=0;
  std::string error;
  void clear(){poses.clear();scans.clear();rays.clear();last=lastBase=0;}
  void configure(const std::string& path,const std::string& world,const std::string& body){
    if(path.empty())return;
    cal.load(path,world,body);
    enabled=true;
  }
  // ROS1 CustomMsg, validated schema. Avoid a build dependency on the vendor SDK.
  void ingest(const Wire& msg){
    ++received;
    try{
      need((msg.getDataType()=="livox_ros_driver2/CustomMsg" ||
            msg.getDataType()=="livox_ros_driver/CustomMsg") &&
           msg.getMD5Sum()=="e4d6829bdfe657cb6c21a746c86b21a6","unsupported_livox_schema");
      need(msg.size()<=8000000 && msg.size()>=36,"invalid_size");
      std::vector<uint8_t> bytes(msg.size());
      ros::serialization::OStream out(bytes.data(),bytes.size());
      msg.write(out);
      ros::serialization::IStream in(bytes.data(),bytes.size());
      std_msgs::Header header;
      uint64_t base;
      uint32_t count,n;
      uint8_t id,reserved;
      in>>header>>base>>count>>id>>reserved>>reserved>>reserved>>n;
      need(header.frame_id==cal.lidar && id==cal.id,"wrong_lidar");
      need(base && base>lastBase && base<UINT64_C(4294967295000000000) &&
           std::abs(double(header.stamp.toNSec())-double(base))<=1000.,"invalid_timebase");
      need(n>0 && count==n && uint64_t(n)*19==in.getLength(),"invalid_point_count");
      std::vector<Hit> hits;
      hits.reserve(n);
      uint32_t previous=0;
      for(uint32_t j=0;j<n;j++){
        uint32_t offset;
        float x,y,z;
        uint8_t reflectivity,tag,line;
        in>>offset>>x>>y>>z>>reflectivity>>tag>>line;
        need(offset+uint64_t(500000)>=previous && offset<=ageNS && (j || !offset),"invalid_offset");
        previous=std::max(previous,offset);
        if(j+1==n)need(offset==previous,"invalid_tail");
        V v(x,y,z);
        if(line>=4 || (tag!=0 && tag!=16) || !v.allFinite() || v.norm()<.10 || v.norm()>5.)continue;
        hits.push_back({base+offset,v});
      }
      need(previous>0,"missing_per_point_time");
      need(!hits.empty(),"no_usable_hits");
      // A new line may start before the previous packet's final firing.
      // Both packet boundaries must advance. Never extrapolate a firing pose.
      need(base+previous>last && base+500000>=last,"nonadvancing_end");
      lastBase=base;
      last=base+previous;
      std::stable_sort(hits.begin(),hits.end(),[](const Hit& a,const Hit& b){return a.ns<b.ns;});
      scans.push_back(std::move(hits));
      while(scans.size()>4)scans.pop_front();
      error.clear();
    }catch(const std::exception& e){
      clear();++bad;error=e.what();
    }
  }
  void update(const nav_msgs::Odometry& o,uint64_t receivedNS=0){
    rays.clear();oldest=0;
    if(!enabled)return;
    const auto& p=o.pose.pose;
    const auto& q=p.orientation;
    Pose now{o.header.stamp.toNSec(),{p.position.x,p.position.y,p.position.z},Q(q.w,q.x,q.y,q.z)};
    if(o.header.frame_id!=cal.world || o.child_frame_id!=cal.body || !now.ns ||
       !now.p.allFinite() || !now.q.coeffs().allFinite() || std::abs(now.q.norm()-1)>.01){
      clear();return;
    }
    now.q.normalize();
    if(!poses.empty() && (now.ns<=poses.back().ns || now.ns-poses.back().ns>ageNS)){clear();return;}
    poses.push_back(now);
    while(poses.size()>2 && now.ns-poses[1].ns>ageNS)poses.pop_front();
    while(!scans.empty() && scans.front().back().ns+ageNS<now.ns)scans.pop_front();
    if(poses.size()<2)return;
    for(const auto& scan:scans){
      size_t i=1;
      for(const auto& h:scan){
        if(h.ns<poses.front().ns || h.ns+ageNS<std::max(now.ns,receivedNS) || h.ns>now.ns)continue;
        if(!oldest || h.ns<oldest)oldest=h.ns;
        while(i+1<poses.size() && poses[i].ns<h.ns)++i;
        rays.push_back(transform(poses[i-1],poses[i],h,cal));
      }
    }
  }
  Audit inspect(const std::vector<V>& registered,const std::vector<V>& guides,
                const Eigen::Matrix3d& rotation)const{
    Audit a;
    a.rays=rays.size();
    RayIndex index(rays);
    for(const V& g:guides){
      bool block=false;
      for(const auto& h:registered)if(obstructed(g,rotation,h)){block=true;break;}
      if(!block)block=index.blocked(g,rotation);
      if(block){++a.blocked;a.states+='B';continue;}
      // Probe center plus corners at current attitude. No extrapolated visibility.
      bool covered=index.supported(g);
      for(int k=0;k<8 && covered;k++)
        covered=index.supported(g+rotation*bodyCorner(k));
      a.states+=covered?'S':'U';
      if(covered)++a.supported;else ++a.unknown;
    }
    if(!error.empty())a.reason=error;
    else if(!enabled)a.reason="registered_only";
    else if(!rays.empty())a.reason="hit_evidence_only";
    return a;
  }
};
}
