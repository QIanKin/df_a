// Input-only diagnostic. Visualization only, no command publisher, trajectory server, service or flight controller.
#include "sensor.hpp"
#include "fast.hpp"
#include "inference.hpp"
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <fstream>
#include <iomanip>
#include <deque>
#include <iostream>
using namespace diff_planner;
#include "display.hpp"
using Cloud=sensor_msgs::PointCloud2;
using Odom=nav_msgs::Odometry;
using V3=Eigen::Vector3d;

namespace {
struct Scan { double stamp; std::vector<V3> hits; };
struct Shadow {
  GuideModel model;
  std::string world,body,policy;
  ros::Publisher markers;
  std::deque<Scan> history;
  int completed=0;
  double session=0;
  V3 probe_end;
  Shadow(const std::string &path,std::string w,std::string b,bool accepted=false)
      :model(path,accepted),world(w),body(b),
       policy(accepted?"accepted":p164_memory(model.net)?"memory":"direct"){}
  bool reset(){
    history.clear();
    model.cache.clear();
    return false;
  }
  bool consume(const Cloud& cloud,const Odom& odom,LearnedConstraintResponse& response){
    const double t=cloud.header.stamp.toSec();
    const auto& pose=odom.pose.pose;
    V3 origin(pose.position.x,pose.position.y,pose.position.z);
    const auto& q=pose.orientation;
    Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
    if(world.empty() || body.empty() || cloud.header.frame_id!=world || odom.header.frame_id!=world ||
       odom.child_frame_id!=body || t<=0 || cloud.header.stamp!=odom.header.stamp ||
       !origin.allFinite() || !rot.coeffs().allFinite() || std::abs(rot.norm()-1)>.01 ||
       (!history.empty() && (t<=history.front().stamp || t-history.front().stamp>.2)))return reset();
    const auto R=rot.normalized().toRotationMatrix();
    double yaw=std::atan2(R(1,0),R(0,0));
    auto local=Eigen::AngleAxisd(-yaw,V3::UnitZ()).toRotationMatrix();
    unsigned offsets[3]={},seen=0;
    if(cloud.is_bigendian || cloud.point_step<12 || uint64_t(cloud.width)*cloud.point_step>cloud.row_step ||
       uint64_t(cloud.height)*cloud.row_step>cloud.data.size() || !cloud.width || !cloud.height)return reset();
    for(auto &f:cloud.fields){
      if(f.name!="x" && f.name!="y" && f.name!="z")continue;
      unsigned j=f.name[0]-'x';
      if(f.datatype!=sensor_msgs::PointField::FLOAT32 || f.count!=1 ||
         (seen&(1u<<j)) || f.offset>cloud.point_step-4)return reset();
      for(unsigned k=0;k<3;++k)
        if((seen&(1u<<k)) && std::abs(long(f.offset)-long(offsets[k]))<4)return reset();
      offsets[j]=f.offset;seen|=1u<<j;
    }
    if(seen!=7)return reset();
    Scan scan{t,{}};
    for(size_t y=0;y<cloud.height;y++)for(size_t x=0;x<cloud.width;x++){
      auto p=cloud.data.data()+y*cloud.row_step+x*cloud.point_step;
      float v[3];
      for(int j=0;j<3;j++)std::memcpy(&v[j],p+offsets[j],4);
      V3 hit(v[0],v[1],v[2]);
      double r2=(hit-origin).squaredNorm();
      if(r2>=.01 && r2<=25.)scan.hits.push_back(hit);
    }
    if(scan.hits.empty())return reset();
    if(history.empty()){
      session=t;
      probe_end=origin+local.transpose()*V3(4,0,0);
    }
    history.push_front(std::move(scan));
    if(history.size()>5)history.pop_back();
    if(history.size()<5)return false;
    // A fixed synthetic world target tests the inference chain, never a flight reference.
    V3 end=local*(probe_end-origin);
    if(end.norm()<.5 || end.norm()>6.)return reset();
    LearnedConstraintRequest req;
    for(int j=0;j<=32;j++){
      double u=j/32.;
      for(int a=0;a<3;a++){
        req.trajectory[10*j+a]=u*end[a];
        req.trajectory[10*j+3+a]=end[a]/4.;
      }
      req.trajectory[10*j+9]=u;
      req.trajectory_mask[j]=1;
    }
    for(int j=0;j<5;j++){
      std::vector<p142::Point> pts;
      for(const auto& h:history[j].hits){
        V3 p=local*(h-origin);
        pts.push_back({float(p.x()),float(p.y()),float(p.z())});
      }
      fast156::cap(pts,end.x(),end.y(),true);
      req.history_mask[j]=1;
      req.history_age[j]=t-history[j].stamp;
      for(size_t i=0;i<pts.size();i++){
        int k=512*j+i;
        req.point_mask[k]=1;
        std::copy_n(pts[i].data(),3,req.points.data()+3*k);
      }
    }
    p164::Frame frame{t,session,origin.x(),origin.y(),origin.z(),yaw,world};
    if(!inferDirect(model,req,response,2.,frame) || response.route_probability<=0)return reset();
    ++completed;
    return true;
  }
  void receive(const Cloud::ConstPtr& cloud,const Odom::ConstPtr& odom){
    LearnedConstraintResponse result;
    if(consume(*cloud,*odom,result)){
      markers.publish(display(*odom,result,probe_end,policy));
      ROS_INFO_THROTTLE(1.0,"Guide8 diagnostic only: calls=%d first=(%.3f %.3f %.3f)",completed,
          result.guide[0],result.guide[1],result.guide[2]);
    }else if(history.empty())ROS_WARN_THROTTLE(1.0,"Guide8 rejected input; reset history");
  }
};
void require(bool v){if(!v)throw std::runtime_error("Guide8 self-test failed");}
void test(const std::string& path,bool memory){
  Shadow s(path,"world","body");
  require(p164_memory(s.model.net)==memory);
  Cloud c;Odom o;
  c.header.frame_id=o.header.frame_id="world";o.child_frame_id="body";o.pose.pose.orientation.w=1;
  c.width=640;c.height=1;c.point_step=16;c.row_step=c.width*16+4;c.data.resize(c.row_step);
  for(int j=0;j<3;j++){
    sensor_msgs::PointField f;f.name=std::string(1,'x'+j);f.offset=4*j;f.count=1;f.datatype=7;c.fields.push_back(f);
  }
  for(int i=0;i<640;i++){
    float v[]={2.f,float(i%32-16)/16.f,float(i/32-10)/16.f};
    std::memcpy(c.data.data()+i*16,v,12);
  }
  LearnedConstraintResponse res;
  for(int i=0;i<6;i++){
    c.header.stamp=o.header.stamp=ros::Time(1+i*.1);
    require(s.consume(c,o,res)==(i>=4));
    if(i>=4){
      require(s.model.cache.active==memory);
      std::cout<<(memory?"Memory":"Direct")<<" frame="<<i+1;
      for(float v:res.guide){require(std::isfinite(v));std::cout<<" "<<v;}
      std::cout<<std::endl;
    }
  }
  if(memory){
    Shadow a(path,"world","body",true);
    for(int i=0;i<27;i++){
      GuideDecision pending;
      c.header.stamp=o.header.stamp=ros::Time(1+i*.1);
      require(a.consume(c,o,res)==(i>=4));
      if(i<4)continue;
      require(pending.finish(i>=5 && i<=9,i==5,i==6,i==7?"fallback":"learned_side",i==8?7:8)==(i==9));
      require(!pending.finish(true,false,false,"learned_side",8));
      if(i<9)require(!a.model.cache.active);
      if(i>=9 && i<24)require(a.model.cache.active && a.model.cache.last.stamp==ros::Time(1.9).toSec());
      if(i>24)require(!a.model.cache.active);
    }
  }
  require(!s.consume(c,o,res) && !s.model.cache.active);
  c.header.frame_id="wrong";require(!s.consume(c,o,res) && s.history.empty());
  c.header.frame_id="world";c.data.clear();require(!s.consume(c,o,res) && s.history.empty());
}
int replay(char** args){
  ros::Time::init();
  std::string policy=args[3],cloud=args[5],odom=args[6];
  Shadow s(args[2],args[7],args[8],policy=="accepted");
  require(s.policy==policy && cloud!=odom);
  rosbag::Bag input,out;
  input.open(args[4],rosbag::bagmode::Read);
  rosbag::View view(input,rosbag::TopicQuery({cloud,odom}));
  out.open("view.bag",rosbag::bagmode::Write);
  std::ofstream csv("points.csv");
  csv.exceptions(std::ios::badbit|std::ios::failbit);
  csv<<"stamp_ns,index,x,y,z\n"<<std::setprecision(12);
  std::map<uint64_t,Cloud::ConstPtr> clouds;
  std::map<uint64_t,Odom::ConstPtr> poses;
  int total=0,pairs=0,resets=0;
  for(const auto& msg:view){
    uint64_t key;
    if(msg.getTopic()==cloud){
      auto c=msg.instantiate<Cloud>();
      if(!c)throw std::runtime_error("Expected registered PointCloud2");
      key=c->header.stamp.toNSec();clouds[key]=c;
    }else{
      auto o=msg.instantiate<Odom>();
      if(!o)throw std::runtime_error("Expected Odometry");
      key=o->header.stamp.toNSec();poses[key]=o;
    }
    ++total;
    if(clouds.count(key)&&poses.count(key)){
      ++pairs;
      auto& c=*clouds.at(key);
      auto& o=*poses.at(key);
      LearnedConstraintResponse result;
      if(s.consume(c,o,result)){
        auto markers=display(o,result,s.probe_end,s.policy);
        out.write("/guide8_replay/cloud",msg.getTime(),c);
        out.write("/guide8_shadow/markers",msg.getTime(),markers);
        int i=0;
        for(auto& pt:markers.markers[1].points)
          csv<<key<<","<<++i<<","<<pt.x<<","<<pt.y<<","<<pt.z<<"\n";
      }else if(s.history.empty())++resets;
      clouds.erase(key);poses.erase(key);
    }
    if(clouds.size()>20)clouds.erase(clouds.begin());
    if(poses.size()>20)poses.erase(poses.begin());
  }
  out.close();csv.close();
  std::ofstream report("summary.json");
  report<<"{\"policy\":\""<<policy<<"\",\"pairs\":"<<pairs<<",\"unmatched\":"<<total-2*pairs
        <<",\"resets\":"<<resets<<",\"predictions\":"<<s.completed<<",\"planner_commits\":0}\n";
  report.close();
  if(!report || !s.completed)throw std::runtime_error("Check output, topics, stamps, frames and five consecutive scans");
  return 0;
}
}
int main(int argc,char** argv){
  try{
    if(argc==4 && std::string(argv[1])=="--test"){
      std::cout.precision(9);
      test(argv[2],false);test(argv[3],true);return 0;
    }
    if(argc==9 && std::string(argv[1])=="--replay")return replay(argv);
    ros::init(argc,argv,"guide8_shadow");
    ros::NodeHandle nh("~");
    std::string path;
    if(!nh.getParam("model",path))throw std::runtime_error("Missing ~model");
    auto policy=nh.param<std::string>("policy","direct");
    Shadow node(path,nh.param<std::string>("world","camera_init"),nh.param<std::string>("body","body"),policy=="accepted");
    require(node.policy==policy);
    node.markers=nh.advertise<Markers>("markers",2);
    message_filters::Subscriber<Cloud> cloud(nh,"cloud",5);
    message_filters::Subscriber<Odom> odom(nh,"odom",20);
    message_filters::TimeSynchronizer<Cloud,Odom> sync(cloud,odom,20);
    sync.registerCallback(boost::bind(&Shadow::receive,&node,_1,_2));
    ROS_INFO("Guide8 read-only diagnostic, waiting for synchronized registered cloud and odometry");
    ros::spin();
  }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
