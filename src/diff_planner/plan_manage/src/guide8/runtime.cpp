// Single-worker API. One persistent CPU session per model. Never release a trajectory here.
#include <onnxruntime_cxx_api.h>
#include <cmath>
#include <stdexcept>
#include <chrono>
#include <cstring>
#include <string>
#include <queue>
using namespace std;
using Clock=chrono::steady_clock;
static thread_local string error;
extern "C" const char* p150_error(){ return error.c_str(); }

struct Net {
    size_t n;
    Ort::Env env{ORT_LOGGING_LEVEL_ERROR,"p150"};
    Ort::SessionOptions opts;
    Ort::Session session{nullptr};
    Ort::MemoryInfo mem=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);
    const char* inputs[8]={"trajectory","trajectory_mask","points","point_mask","history_age","history_mask","prior","transform"};
    const char* outputs[4]={"guide","usable","raw","gates"};
    explicit Net(const char* path){
        opts.SetIntraOpNumThreads(1);
        opts.SetInterOpNumThreads(1);
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        session=Ort::Session(env,path,opts);
        n=session.GetInputCount(); if(!((n==8 && session.GetOutputCount()==4)||(n==6 && session.GetOutputCount()==2))) throw runtime_error("invalid P164 graph");
    }
    template<class T>
    Ort::Value tensor(void* p,initializer_list<int64_t> shape){
        size_t n=1;
        for(auto d:shape)n*=d;
        return Ort::Value::CreateTensor<T>(mem,static_cast<T*>(p),n,shape.begin(),shape.size());
    }
    void run(void** x,float* out,bool* valid,float* raw,float* gate){
        Ort::Value in[]={tensor<float>(x[0],{1,64,10}),tensor<bool>(x[1],{1,64}),
          tensor<float>(x[2],{1,5,512,3}),tensor<bool>(x[3],{1,5,512}),
          tensor<float>(x[4],{1,5}),tensor<bool>(x[5],{1,5}),tensor<float>(x[6],{1,8,3}),tensor<float>(x[7],{1,6})};
        Ort::Value y[]={tensor<float>(out,{1,8,3}),tensor<bool>(valid,{1}),tensor<float>(raw,{1,8,3}),tensor<float>(gate,{1,8})};
        session.Run(Ort::RunOptions{nullptr},inputs,in,n,outputs,y,n==8?4:2);
        for(int j=0;j<24;j++)if(!isfinite(out[j])||(n==8 && !isfinite(raw[j])))throw runtime_error("nonfinite guide");
    }
};
extern "C" Net* p150_open(const char* path){
    try{return new Net(path);}catch(const exception& e){error=e.what();return nullptr;}
}
extern "C" void p150_close(Net* net){delete net;}
extern "C" int p150_run(Net* net,void** x,float* out,bool* valid,float* raw,float* gate){
    *valid=false;
    try{net->run(x,out,valid,raw,gate);return 0;}
    catch(const exception& e){*valid=false;error=e.what();return -1;}
}
extern "C" bool p164_memory(Net* net){return net->n==8;}
