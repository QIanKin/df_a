#pragma once
#include <vector>
#include <plan_manage/panoramic_ray_grid.hpp>
namespace diff_planner {
// Memoize only the sensor's fixed angular geometry. Never store observations.
struct Directions131 {
  int w=0,h=0;
  double dx=0,dy=0;
  std::vector<Eigen::Vector3d> values;
  std::vector<unsigned char> ready;
  void configure(const p142::Grid& g) {
    if(w==g.width && h==g.height && dx==g.horizontal_step && dy==g.vertical_step)return;
    w=g.width; h=g.height; dx=g.horizontal_step; dy=g.vertical_step;
    values.resize(size_t(w)*h);
    ready.assign(values.size(),0);
  }
  const Eigen::Vector3d& lookup(const p142::Grid& g,int x,int y) {
    const auto i=size_t(y)*w+x;
    if(!ready[i]){values[i]=g.direction(x,y);ready[i]=1;}
    return values[i];
  }
};
}
