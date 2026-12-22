#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <vector>

namespace p142 {
constexpr double rad=M_PI/180.;
struct Profile {
    int mode;
    unsigned seed;
    double sigma,drop,sector;
    bool mid() const { return mode>=3; }
    bool adaptive() const { return mode==2 || mode==3 || mode==4 || mode>=7; }
    bool noisy() const { return mode==4 || mode==6; }
    double hfov() const { return mode==0 ? 180.:360.; }
    double vfov() const { return mid()?59.:63.58; }
    bool valid() const {
        return mode>=0 && mode<=9 && sigma>=0 && sigma<=.2 && drop>=0 && drop<=1 && sector>=0 && sector<=360;
    }
};
inline Profile config(){return Profile{3,0,0,0,0};}

// Optical frame: +x right, +y down, +z forward. Elevation is positive DOWN.
struct Grid {
    int width,height;
    double horizontal_step,vertical_step,center;
    bool circular;
    Grid(double h,int cols,int rows,double v,int mode=config().mode):
        width(int(std::ceil(cols*h/79.14-1e-9))),height(int(std::ceil(rows*v/63.58-1e-9))),
        horizontal_step(h*rad/width),vertical_step(v*rad/height),
        center(v==59. && mode!=7 && mode!=8 ? -22.5*rad : 0.),circular(h==360.) {}
    explicit Grid(Profile c):Grid(c.hfov(),160,120,c.vfov(),c.mode) {}
    Eigen::Vector2d project(const Eigen::Vector3d& p) const {
        double u=std::atan2(p.x(),p.z())/horizontal_step+(width-1)*.5;
        if(circular && u>=width-.5) u-=width;
        if(circular && u<-.5) u+=width;
        return {u,(std::atan2(p.y(),std::hypot(p.x(),p.z()))-center)/vertical_step+(height-1)*.5};
    }
    Eigen::Vector3d direction(int x,int y) const {
        double a=(x-(width-1)*.5)*horizontal_step, e=(y-(height-1)*.5)*vertical_step+center;
        return {cos(e)*sin(a),sin(e),cos(e)*cos(a)};
    }
    double cellRadius(double r)const {
        return r*std::sqrt(.5*(horizontal_step*horizontal_step+vertical_step*vertical_step))+.01;
    }
};
using Point=std::array<float,3>;
inline bool less(const Point& a,const Point& b) {return a<b;}
// Input is already in local yaw coordinates. Keep a deterministic 512-point cap.
// Interleave 8 sectors, each with near and far buckets. Spare capacity is recycled.
inline void cap(std::vector<Point>& pts,double vx,double vy,bool adaptive) {
    std::sort(pts.begin(),pts.end(),less);
    if(pts.size()<=512)return;
    std::vector<Point> out;
    out.reserve(512);
    if(!adaptive) {
        for(size_t i=0;i<512;++i) out.push_back(pts[i*(pts.size()-1)/511]);
    } else {
        double heading=atan2(vy,vx);
        std::array<std::vector<int>,16> bins;
        for(size_t i=0;i<pts.size();++i) {
            const auto& p=pts[i];
            int sector=(int(floor((atan2(p[1],p[0])-heading)*4/M_PI+.5))+16)%8;
            bool near=p[0]*p[0]+p[1]*p[1]+p[2]*p[2]<4;
            bins[2*sector+int(near)].push_back(i);
        }
        int quota[16]={};
        for(int n=0;n<512;++n){
            int best=-1;double score=-1;
            for(int k=0;k<16;++k)if(quota[k]<int(bins[k].size())){
                int sec=k/2;
                double v=(sec==0?4.:sec==1||sec==7?2.:1.)*(1+k%2)/(1+quota[k]);
                if(v>score){score=v;best=k;}
            }
            ++quota[best];
        }
        for(int k=0;k<16;++k)for(int i=0;i<quota[k];++i)
            out.push_back(pts[bins[k][(2*i+1)*bins[k].size()/(2*quota[k])]]);
        std::sort(out.begin(),out.end(),less);
    }
    pts.swap(out);
}
} // namespace p142
