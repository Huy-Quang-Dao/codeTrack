#pragma once
#include "Rules.h"
#include "Types.h"
#include <thread>

namespace rules {
using Params=std::array<double,64>;
inline Params load(){
    std::ifstream f(param::proj_dir/"config/codetrack/clear.params");
    Params k{};
    for(double& x:k)if(!(f>>x)||!std::isfinite(x))throw std::runtime_error("Invalid rule gain");
    if(k[42]!=1||k[16]<=0||k[17]<=0||k[18]<=0)throw std::runtime_error("Expected projected reference");
    return k;
}
inline void readState(LowState_t& state,Obs&s,V& acc){
    std::lock_guard<std::mutex> lock(state.mutex_);
    auto& m=state.msg_;
    for(int j=0;j<29;j++){
        s[j]=m.motor_state()[j].q();s[29+j]=m.motor_state()[j].dq();
    }
    for(int i=0;i<4;i++)s[58+i]=m.imu_state().quaternion()[i];
    for(int i=0;i<3;i++){
        s[62+i]=m.imu_state().gyroscope()[i];acc[i]=m.imu_state().accelerometer()[i];
    }
}
struct Fresh {
    Obs last{};Clock::time_point imu{},joint{};
    // Milliseconds since the IMU or the joint readings last changed.
    double age(const Obs&s,Clock::time_point now){
        update(s,now);
        return std::chrono::duration<double,std::milli>(now-std::min(imu,joint)).count();
    }
    bool update(const Obs&s,Clock::time_point now){
        if(!std::equal(s.begin(),s.begin()+58,last.begin()))joint=now;
        if(!std::equal(s.begin()+58,s.end(),last.begin()+58))imu=now;
        last=s;
        return now-std::min(imu,joint)<std::chrono::milliseconds(8);
    }
};
// No command channel is constructed on this path.
inline int listen(){
    auto rows=ct::read((param::proj_dir/"config/codetrack/turn_d1.txt").string());
    auto k=load();
    LowState_t state;
    state.wait_for_connection();
    Law law;
    auto next=Clock::now();
    std::vector<double> times;
    int faults=0;
    for(int i=0;i<1000;i++){
        next+=std::chrono::milliseconds(5);
        Obs s;V acc;readState(state,s,acc);
        if(state.isTimeout())return 3;
        if(!law.n){
            std::copy_n(s.begin(),29,law.start.begin());
            law.cmd=law.start;
        }
        auto t=Clock::now();
        auto code=law.step(s,acc,rows.data(),rows.size(),k.data());
        double us=std::chrono::duration<double,std::micro>(Clock::now()-t).count();
        if(code!=active){faults++;law=Law{};}
        else times.push_back(us);
        std::this_thread::sleep_until(next);
    }
    std::sort(times.begin(),times.end());
    if(times.empty())return 4;
    spdlog::info("LISTEN_ONLY active={} faults={} p99_us={:.3f} max_us={:.3f}",times.size(),faults,times[(times.size()-1)*99/100],times.back());
    return 0;
}
}
