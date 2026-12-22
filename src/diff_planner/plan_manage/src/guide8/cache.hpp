#pragma once
#include <array>
#include <cmath>
#include <string>

namespace p164 {
using Guide=std::array<float,24>;
struct Frame {
  double stamp,goal,x,y,z,yaw;
  std::string reference;
  bool valid() const {
    return std::isfinite(stamp)&&std::isfinite(goal)&&std::isfinite(x)&&std::isfinite(y)&&
           std::isfinite(z)&&std::isfinite(yaw)&&!reference.empty();
  }
};
struct Cache {
  Frame last{};
  Guide raw{};
  bool active=false;
  void clear(){active=false;}
  void save(const Frame& frame,const Guide& proposal){
    active=false;
    if(!frame.valid())return;
    for(float x:proposal)if(!std::isfinite(x))return;
    last=frame; raw=proposal;active=true;
  }
  bool consume(const Frame& f,Guide& past,std::array<float,6>& tf){
    tf.fill(0); past.fill(0);
    bool ok=active; clear();
    double dt=f.stamp-last.stamp;
    if(!ok||!f.valid()||dt<=0||dt>1.5||last.goal!=f.goal||last.reference!=f.reference)return false;
    double dx=last.x-f.x,dy=last.y-f.y,c=std::cos(f.yaw),s=std::sin(f.yaw);
    tf={{float(dt),float(c*dx+s*dy),float(-s*dx+c*dy),float(last.z-f.z),
         float(std::cos(last.yaw-f.yaw)),float(std::sin(last.yaw-f.yaw))}};
    past=raw;
    return true;
  }
};
}
