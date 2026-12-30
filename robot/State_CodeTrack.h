#pragma once
#include "FSM/FSMState.h"
#include "CodeTrack.h"
#include <fstream>
#include <thread>
#include <ctime>
#include "Loopback.h"

class State_CodeTrack final : public FSMState {
    std::vector<ct::Row> rows;
    ct::Loop loop;
    bool useRules=false;
    rules::Law law;
    rules::Params gains{};
    rules::Fresh freshness;
    ct::Result result=ct::active;
    ct::Clock::time_point last;
    int tick=0;
    double worstAge=0;
    double gap_ms=0,sum_us=0,max_us=0;
    bool plain=false;
    std::vector<std::array<float,160>> trace;
    ct::Clock::time_point began;
public:
    State_CodeTrack(int id,std::string name):FSMState(id,name){
        auto cfg=param::config["FSM"][name];
        auto file=cfg["file"].as<std::string>();
        rows=ct::read((param::proj_dir/"config/codetrack"/file).string());
        useRules=cfg["rules"].as<bool>(false);
        if(useRules)gains=rules::load();
        plain=cfg["plain"].as<bool>(false);
        if(cfg["on_finish"].as<std::string>()!="BFM") throw std::runtime_error("Expected BFM handback");
        // Only BFM may register an edge into this state.
        for(auto item:param::config["FSM"]["_"]){
            auto src=item.first.as<std::string>();
            const YAML::Node source=param::config["FSM"][src];
            if(src=="BFM") continue;
            for(auto kind:{"transitions","keyboard_transitions"})
                if(source[kind] && source[kind][name]) throw std::runtime_error("Unsafe CodeTrack edge");
        }
        registered_checks.insert(registered_checks.begin(),{[this]{return result>=ct::fall || lowstate->isTimeout();},
                                                           FSMStringMap.right.at("Passive")});
        std::stable_partition(registered_checks.begin(),registered_checks.end(),
                              [](const auto& x){return x.second==FSMStringMap.right.at("Passive");});
        registered_checks.emplace_back([this]{return result!=ct::active;},FSMStringMap.right.at("BFM"));
    }
    void enter() override {
        ct::Cmd c;
        for(int j=0;j<29;j++){
            auto& m=lowcmd->msg_.motor_cmd()[j];
            c[j]=m.q(); c[29+j]=m.kp(); c[58+j]=m.kd(); c[87+j]=m.tau();
        }
        loop.begin(c,plain);
        if(useRules){
            law=rules::Law{};law.start=law.cmd=c;
            freshness=rules::Fresh{};
            freshness.imu=freshness.joint=ct::Clock::now();
        }
        tick=0;
        gap_ms=sum_us=max_us=worstAge=0;
        trace.clear();trace.reserve(rows.size()+8);began=ct::Clock::now();
        result=ct::active;
        last=ct::Clock::now();
    }
    void run() override {
        auto now=ct::Clock::now();
        ct::Obs s;
        ct::V acc;
        rules::readState(*lowstate,s,acc);
        if(useRules){
            // The real robot repeats readings for about 10 ms now and then. Keep dancing up to 20 ms (the delay
            // covered in simulation), then give the robot to BFM, and go limp only when the data are really gone.
            const double age=freshness.age(s,now);
            worstAge=std::max(worstAge,age);
            if(!acc.allFinite()||age>100)result=ct::invalid;
            else if(age>20&&result==ct::active){
                spdlog::warn("Sensor data unchanged for {:.1f} ms, back to BFM",age);
                result=ct::error;return;
            }
        }
        // Do not publish another active command on a hard fault.
        for(double x:s) if(!std::isfinite(x)) result=ct::invalid;
        Eigen::Quaterniond q(s[58],s[59],s[60],s[61]);
        if(std::abs(q.norm()-1)>.1) result=ct::invalid;
        if(result==ct::active){
            auto& r=rows[loop.n];
            double up=q.normalized().toRotationMatrix()(2,2);
            if(up<std::cos(1.3) || std::abs(up-1+2*(r[4]*r[4]+r[5]*r[5]))>.8) result=ct::fall;
        }
        if(lowstate->isTimeout()) result=ct::invalid;
        if(result>=ct::fall){
            for(int i=0;i<29;i++){
                auto& m=lowcmd->msg_.motor_cmd()[i];
                m.q()=m.dq()=m.kp()=m.tau()=0; m.kd()=3;
            }
            return;
        }
        gap_ms=std::max(gap_ms,std::chrono::duration<double,std::milli>(now-last).count());
        if(now-last>std::chrono::milliseconds(10)){result=ct::deadline;return;}
        if(tick++%5) return;
        last=now;
        if(useRules){
            result=law.step(s,acc,rows.data(),rows.size(),gains.data());
            loop.n=law.n;loop.cmd=law.cmd;loop.lean=law.lean;loop.err=law.err;
        }else result=loop.tick(s,rows[loop.n]);
        record(s,acc,double(result));
        double us=std::chrono::duration<double,std::micro>(ct::Clock::now()-now).count();
        sum_us+=us;
        max_us=std::max(max_us,us);
        if(result!=ct::active) return;
        if(us>1000){result=ct::deadline;return;}
        for(int i=0;i<29;i++){
            auto& m=lowcmd->msg_.motor_cmd()[i];
            m.q()=loop.cmd[i]; m.kp()=loop.cmd[29+i]; m.kd()=loop.cmd[58+i];
            m.dq()=0; m.tau()=loop.cmd[87+i];
        }
        if(size_t(loop.n)==rows.size()) result=ct::complete;
    }
    void record(const ct::Obs& s,const ct::V& acc,double code){
        if(trace.size()>=trace.capacity())return;
        std::array<float,160> r{};int i=0;
        r[i++]=std::chrono::duration<double>(ct::Clock::now()-began).count();
        for(int j=0;j<65;j++)r[i++]=s[j];
        for(int j=0;j<3;j++)r[i++]=acc[j];
        for(int j=0;j<29;j++)r[i++]=loop.cmd[j];
        for(int j=0;j<29;j++)r[i++]=loop.cmd[87+j];
        for(int j=0;j<3;j++)r[i++]=law.velocity[j];
        r[i++]=loop.lean;r[i++]=loop.err;r[i++]=code;
        r[i++]=max_us;r[i++]=gap_ms;
        trace.push_back(r);
    }
    void exit() override {
        spdlog::info("CT exit result={} frames={}/{} tilt={:.4f} err={:.4f} mean_us={:.3f} max_us={:.3f}",
                     int(result),loop.n,rows.size(),loop.lean,loop.err,sum_us/std::max(1,(tick+4)/5),max_us);
        spdlog::info("CT timing: longest loop gap {:.2f} ms, longest unchanged sensor data {:.2f} ms",gap_ms,worstAge);
        // Written by another thread, so the 1 kHz loop never waits for the disk.
        auto name=(param::proj_dir/"log"/("CT_"+std::to_string(std::time(nullptr))+".csv")).string();
        std::thread([rowsOut=std::move(trace),name]{
            std::filesystem::create_directories(std::filesystem::path(name).parent_path());
            std::ofstream f(name);
            f<<"# t, 29 q, 29 dq, quat wxyz, gyro 3, acc 3, 29 q target, 29 tau ff, vx, vy, vz est, lean, err, result, us, gap_ms, zeros\n";
            for(auto& r:rowsOut){for(size_t i=0;i<r.size();i++)f<<(i?",":"")<<r[i];f<<"\n";}
        }).detach();
        trace={};
    }
};
REGISTER_FSM(State_CodeTrack)
