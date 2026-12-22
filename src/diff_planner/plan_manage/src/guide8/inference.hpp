#pragma once
#include <optimizer/guide8_trace.hpp>
#include <mutex>
#include "wire.hpp"

#include "cache.hpp"
struct Net;
extern "C" Net* p150_open(const char*);
extern "C" void p150_close(Net*);
extern "C" int p150_run(Net*,void**,float*,bool*,float*,float*);
extern "C" bool p164_memory(Net*);
extern "C" const char* p150_error();

namespace diff_planner {
struct GuideModel {
  Net* net;
  p164::Cache cache;
  std::mutex mutex;
  bool accepted;
  unsigned long long version=0;
  explicit GuideModel(const std::string& path,bool onlyAccepted=false)
      :net(p150_open(path.c_str())),accepted(onlyAccepted){
    if(!net) throw std::runtime_error(p150_error());
    if(accepted && !p164_memory(net)){
      p150_close(net);
      throw std::runtime_error("Accepted requires the Memory graph");
    }

  }
  ~GuideModel(){p150_close(net);}
};


// Only the planner that produced this proposal can commit it. Rejection and
// early returns discard pending data without refreshing the old timestamp.
struct GuideDecision {
  static GuideDecision*& current(){static thread_local GuideDecision* active=nullptr;return active;}
  GuideDecision* parent=current();
  GuideModel* model=nullptr;
  unsigned long long token=0;
  p164::Frame frame{};
  p164::Guide raw{};
  GuideDecision(){current()=this;}
  GuideDecision(const GuideDecision&)=delete;
  ~GuideDecision(){current()=parent;}
  bool finish(bool committed,bool reused,bool prefix,const char* source,size_t points){
    auto* owner=model;
    model=nullptr;
    if(!owner || !committed || reused || prefix || points!=8 || !source ||
        std::string(source)!="learned_side")return false;
    std::lock_guard<std::mutex> guard(owner->mutex);
    if(owner->version!=token)return false;
    owner->cache.save(frame,raw);
    return owner->cache.active;
  }
};

inline bool inferDirect(GuideModel& engine, LearnedConstraintRequest& r,LearnedConstraintResponse& response,double budget,const p164::Frame& frame){
  const auto start=InferenceClock::now();
  diag::log("T9");

  std::lock_guard<std::mutex> guard(engine.mutex);
  p164::Guide raw{},past{};
  std::array<float,6> tf{};
  std::array<float,8> gate{};
  bool use=p164_memory(engine.net);
  ++engine.version;
  auto previousCache=engine.cache;
  bool linked=use && previousCache.consume(frame,past,tf);
  if(!engine.accepted || !linked)engine.cache.clear();
  bool save=false;
  if(!frame.valid() || !std::isfinite(budget) || budget<=0)return false;
  auto valid=[](const auto& values){
    for(auto v:values)if(!std::isfinite(v))return false;
    return true;
  };
  if(!valid(r.trajectory)||!valid(r.points)||!valid(r.history_age)||!r.history_mask[0])return false;
  bool tm[64],pm[2560],hm[5],any=false;
  int count=0;
  for(int i=0;i<64;i++){
    if(r.trajectory_mask[i]>1 || (r.trajectory_mask[i] && i!=count))return false;
    tm[i]=r.trajectory_mask[i];count+=tm[i];
  }
  if(count<2)return false;
  float previous=r.history_age[0];
  for(int i=0;i<5;i++){
    if(r.history_mask[i]>1)return false;
    hm[i]=r.history_mask[i];
    if(hm[i]){
      if(r.history_age[i]-previous < -1e-6f)return false;
      previous=r.history_age[i];
    }
  }
  for(int i=0;i<2560;i++){
    if(r.point_mask[i]>1 || (r.point_mask[i]&&!hm[i/512]))return false;
    pm[i]=r.point_mask[i];any|=pm[i];
  }
  response=LearnedConstraintResponse{};
  response.route_guidance=true;
  response.slot_logits.fill(-50.f);
  for(int i=0;i<64;i++)response.state_probability[i*3]=1.f;
  if(any){

    void* x[]={r.trajectory.data(),tm,r.points.data(),pm,r.history_age.data(),hm,past.data(),tf.data()};
    bool usable=false;
    diag::log("T11");
    auto t=diag::ns();
    int status=p150_run(engine.net,x,response.guide.data(),&usable,raw.data(),gate.data());
    diag::log("T12",status,usable,(diag::ns()-t)*1e-6);
    if(status || !valid(response.guide)){
      ROS_ERROR("P151 failed: %s",p150_error());
      return false;
    }
    if(use){
      if(!valid(gate)||!valid(raw))return false;
      double sum=0;
      for(float g:gate){if(g<0||g>.50001||(!linked&&g!=0))return false;sum+=g;}
      diag::log("memory164",linked,usable,sum/8.);
      save=usable;
    }
    if(usable)response.route_probability=1.f;
    else response.guide.fill(0.f);
  }
  if(std::chrono::duration<double>(InferenceClock::now()-start).count()>budget){
    diag::log("P151_timeout");
    return false;
  }
  if(save && !engine.accepted)engine.cache.save(frame,raw);
  if(save && engine.accepted && GuideDecision::current()){
    auto& decision=*GuideDecision::current();
    decision.model=&engine;
    decision.token=engine.version;
    decision.frame=frame;
    decision.raw=raw;
  }
  return true;
}
}
