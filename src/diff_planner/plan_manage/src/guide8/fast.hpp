#pragma once
#include <cstring>
#include <queue>
#include <cstdint>
#include <algorithm>
#include <cmath>
namespace fast156 {
// Read only the lossless little-endian, float32 XYZ[I] layout used by P151.
// Never infer observation state from zero coordinates or a missing beam.
template<class M,class F> bool decode(const M& m,F& f){
    const uint16_t one=1;
    if(m.is_bigendian || *reinterpret_cast<const uint8_t*>(&one)!=1 ||
       m.width<2 || m.height<2 || m.point_step<16 ||
       uint64_t(m.width)*m.point_step>m.row_step ||
       uint64_t(m.row_step)*m.height>m.data.size())return false;
    const char* fields[]={"x","y","z","intensity"};
    uint32_t off[4]={};unsigned seen=0;
    for(const auto& field:m.fields)for(int i=0;i<4;++i)if(field.name==fields[i]){
        if(field.count!=1 || field.datatype!=7 || field.offset>m.point_step-4 || (seen&(1u<<i)))return false;
        for(int j=0;j<4;++j)if((seen&(1u<<j)) && std::abs(double(field.offset)-off[j])<4)return false;
        seen|=1u<<i;off[i]=field.offset;
    }
    if(seen!=15)return false;
    const size_t n=size_t(m.width)*m.height;
    f.width=m.width;f.height=m.height;
    f.rays.reserve(n);f.hits_by_x.reserve(n/8);
    const bool xyz=off[0]==0&&off[1]==4&&off[2]==8;
    for(size_t row=0;row<m.height;++row){
        const auto* p=m.data.data()+row*m.row_step;
        for(size_t x=0;x<m.width;++x,p+=m.point_step){
            float value;
            std::memcpy(&value,p+off[3],4);
            if(!std::isfinite(value))return false;
            int state=value==2.f?2:value==1.f?1:value==0.f?0:-1;
            if(state<0){
                if(value < -1 || value>3)return false;
                state=std::lround(value);
                if(state<0||state>2||std::abs(value-state)>.05f)return false;
            }
            f.rays.emplace_back();
            auto& ray=f.rays.back();
            ray.state=uint8_t(state);
            if(state==2)continue;
            auto& a=ray.endpoint;
            if(xyz)std::memcpy(a.data(),p,12);
            else for(int j=0;j<3;++j)std::memcpy(&a[j],p+off[j],4);
            if(!std::isfinite(a[0])||!std::isfinite(a[1])||!std::isfinite(a[2]))return false;
            if(state)f.hits_by_x.push_back({Eigen::Vector3d(a[0],a[1],a[2]),f.rays.size()-1});
            else f.has_no_return=true;
        }
    }
    return true;
}
using namespace std;
using Point=p142::Point;
struct Bin {
    int k,weight,den;
    bool operator<(const Bin& b) const {
        int cmp=weight*b.den-b.weight*den;
        return cmp?cmp<0:k>b.k;
    }
};
struct Scratch {
    array<vector<Point>,16> bins;
    vector<Point> result;
    void select(const vector<Point>& p,double vx,double vy){
        if(p.size()<=512){result=p;sort(result.begin(),result.end(),less_xyz);return;}
        for(auto& b:bins)b.clear();
        const double heading=atan2(vy,vx);
        for(const Point& a:p){
            int sector=(int(floor((::atan2(double(a[1]),double(a[0]))-heading)*4/M_PI+.5))+16)%8;
            int near=a[0]*a[0]+a[1]*a[1]+a[2]*a[2]<4;
            bins[2*sector+near].push_back(a);
        }
        priority_queue<Bin> heap;
        int q[16]={};
        for(int k=0;k<16;k++)if(!bins[k].empty()){
            int s=k/2;
            heap.push({k,(s==0?4:s==1||s==7?2:1)*(1+k%2),1});
        }
        for(int i=0;i<512;i++){
            auto b=heap.top();heap.pop();
            if(++q[b.k]<int(bins[b.k].size())){++b.den;heap.push(b);}
        }
        result.clear();
        for(int k=0;k<16;k++)if(q[k]){
            auto& b=bins[k];
            sort(b.begin(),b.end(),less_xyz);
            for(int i=0;i<q[k];i++)result.push_back(b[(2*i+1)*b.size()/(2*q[k])]);
        }
        sort(result.begin(),result.end(),less_xyz);
    }
    static bool less_xyz(const Point&a,const Point&b){return a<b;}
};

inline void cap(vector<Point>& points,double vx,double vy,bool adaptive){
    if(!adaptive){p142::cap(points,vx,vy,false);return;}
    static thread_local Scratch s;
    s.select(points,vx,vy);
    points.swap(s.result);
}
// This object belongs to ONE verification call. It cannot outlive its frozen
// observations. No approximate pose keys, no caching of trajectory acceptance.
struct LastHit {
    Eigen::Vector3d c;
    Eigen::Matrix3d r;
    bool valid=false, boundary=false;
    double gap=0;
    const Eigen::Vector3d* hit=nullptr;
    template<class Fn>
    const Eigen::Vector3d* query(const Eigen::Vector3d& center,const Eigen::Matrix3d& rotation,
                               double& distance,bool inclusive,const Fn& exact){
        if(!valid || inclusive!=boundary || !(center.array()==c.array()).all() ||
           !(rotation.array()==r.array()).all()){
            hit=exact(center,rotation,distance,inclusive);
            if(hit)gap=distance;
            valid=true;boundary=inclusive;c=center;r=rotation;
        }else if(hit)distance=gap;
        return hit;
    }
};
}
