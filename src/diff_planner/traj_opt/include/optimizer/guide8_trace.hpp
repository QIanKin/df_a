#pragma once
#include <ros/ros.h>
#include <atomic>
#include <ctime>
#include <cstdio>
#include <unistd.h>
#include <fcntl.h>
#include <sstream>
#include <iomanip>
namespace diag {
inline unsigned long long ns(int c=CLOCK_MONOTONIC){timespec x;clock_gettime(c,&x);return x.tv_sec*1000000000ull+x.tv_nsec;}
inline long id(){static std::atomic<long> seq{0};return ++seq;}
struct Ctx{long plan=0,net=0,cand=0;};
inline Ctx& ctx(){static thread_local Ctx c;return c;}
inline bool deep(){return false;}
inline void log(const char* k,long long a=0,long long b=0,double v=0,const std::string& more=""){
}
struct Plan{Ctx old; Plan(int obs,double speed):old(ctx()){ctx()=Ctx();ctx().plan=id();log("plan",obs,0,speed);} ~Plan(){log("end");ctx()=old;}};
struct Span{long i=id();const char* end; Span(const char*a,const char*b):end(b){log(a,i);} ~Span(){log(end,i);} };
struct Commit{long old;Commit():old(ctx().cand){ctx().cand=id();log("candidate");}~Commit(){log("finish");ctx().cand=old;}};
}
