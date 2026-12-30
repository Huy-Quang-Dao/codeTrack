#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace ct {
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
using Clock=std::chrono::steady_clock;
using Row=std::array<double,127>;
using Cmd=std::array<double,116>; // q,kp,kd,tau. Desired motor velocity always zero.
using Obs=std::array<double,65>; // q,dq,imu wxyz,gyro
constexpr double dt=.005;
constexpr double lo[]={-2.5307,-.5236,-2.7576,-.087267,-.87267,-.2618,-2.5307,-2.9671,-2.7576,-.087267,-.87267,-.2618,-2.618,-.52,-.52,-3.0892,-1.5882,-2.618,-1.0472,-1.97222,-1.61443,-1.61443,-3.0892,-2.2515,-2.618,-1.0472,-1.97222,-1.61443,-1.61443};
constexpr double hi[]={2.8798,2.9671,2.7576,2.8798,.5236,.2618,2.8798,.5236,2.7576,2.8798,.5236,.2618,2.618,.52,.52,2.6704,2.2515,2.618,2.0944,1.97222,1.61443,1.61443,2.6704,1.5882,2.618,2.0944,1.97222,1.61443,1.61443};
constexpr double effort[]={88,88,88,139,50,50,88,88,88,139,50,50,88,50,50,25,25,25,25,25,5,5,25,25,25,25,25,5,5};
constexpr double speed[]={20,20,32,20,37,37,20,20,32,20,37,37,32,37,37,37,37,37,37,37,27,27,37,37,37,37,37,27,27};
constexpr double kp[]={200,180,100,210,125,85,200,180,100,210,125,85,160,200,200,36,36,26,30,12,9,9,36,36,26,30,12,9,9};
constexpr double kd[]={9,8,4,9,4,3,9,8,4,9,4,3,6,6,6,1.6,1.6,1.2,1.3,.7,.55,.55,1.6,1.6,1.2,1.3,.7,.55,.55};
enum Result {active,complete,tilt,error,deadline,limit,fall,invalid};
inline M rot(int i,double a){return Eigen::AngleAxisd(a,V::Unit(i)).toRotationMatrix();}
inline double yaw(const M& r){return std::atan2(r(1,0),r(0,0));}
inline double sat(double x,double b){return std::clamp(x,-b,b);}
inline auto read(const std::string& file){
    std::ifstream f(file);
    std::vector<Row> rows;
    while(f>>std::ws && !f.eof()){
        Row row;
        for(double& x:row) if(!(f>>x)||!std::isfinite(x)) throw std::runtime_error("bad reference "+file);
        rows.push_back(row);
    }
    if(rows.size()<2) throw std::runtime_error("missing reference "+file);
    return rows;
}
// Pelvis-to-sole displacement in world axes. Difference across two samples
// estimates minus pelvis velocity if the foot is planted and does not slip.
inline V foot(M r,const double* q,int side){
    V p=r*V(0,side*.06445,-.1027);
    r*=rot(1,q[0]); p+=r*V(0,side*.052,-.030465);
    r=r*rot(1,-.1749)*rot(0,q[1]); p+=r*V(.025,0,-.12412);
    r*=rot(2,q[2]); p+=r*V(-.078273,side*.00215,-.17734);
    r*=rot(1,.1749+q[3]); p+=r*V(0,0,-.30001);
    r*=rot(1,q[4]); p+=r*V(0,0,-.01756);
    return p+r*rot(0,q[5])*V(.025,0,-.035);
}
struct Loop {
    Cmd start{},cmd{};
    M align=M::Identity();
    V v=V::Zero(),prev[2]={V::Zero(),V::Zero()};
    double last=0,err=0,lean=0,contact=.5;
    int n=0;
    bool plain=false;
    double balance=.6,placement=.6,feed=1;
    void begin(const Cmd& c,bool baseline=false){
        *this=Loop{};
        start=cmd=c; plain=baseline;
    }
    Result tick(const Obs& s,const Row& ref){
        for(double x:s) if(!std::isfinite(x)) return invalid;
        for(double x:cmd) if(!std::isfinite(x)) return invalid;
        Eigen::Quaterniond imu(s[58],s[59],s[60],s[61]);
        if(std::abs(imu.norm()-1)>.1) return invalid;
        M r=imu.normalized().toRotationMatrix();
        M rr=Eigen::Quaterniond(ref[3],ref[4],ref[5],ref[6]).normalized().toRotationMatrix();
        if(!n) align=rot(2,yaw(r)-yaw(rr));
        rr=align*rr;
        lean=std::acos(sat(r(2,2),1));
        if(lean>1.3 || std::abs(r(2,2)-rr(2,2))>.8) return fall;
        V gyro(s[62],s[63],s[64]);
        M rel=rr.transpose()*r;
        V e(rel(2,1),-rel(2,0),rel(1,0));
        double sum=0;
        for(int j=0;j<29;j++){
            if(std::abs(s[29+j])>speed[j] || s[j]<lo[j]-.05 || s[j]>hi[j]+.05) return limit;
            if(cmd[j]<lo[j] || cmd[j]>hi[j]) return limit;
            sum+=std::pow(s[j]-ref[7+j],2);
        }
        err=std::sqrt(sum/29);
        if(lean>.48 || (lean>.20 && lean+.085*(lean-last)/dt>.40 && n>0)) return tilt;
        if(n>75 && (err>.40 || e.head<2>().norm()>.36)) return error;
        last=lean;
        double a=std::min(1.,n*dt/.26);
        a=a*a*(3-2*a);
        V corr=(plain?.25:.62)*e+(plain?.035:.060)*gyro;
        V step=V::Zero();
        if(!plain){
            V left=foot(r,s.data(),1),right=foot(r,s.data()+6,-1);
            contact=std::clamp(.5+12*(right.z()-left.z()),0.,1.);
            contact=.6*contact+.4*ref[123];
            if(n){
                V raw=(contact*(prev[0]-left)+(1-contact)*(prev[1]-right))/dt;
                v+=.13*(raw-v);
            }
            prev[0]=left; prev[1]=right;
            V dv=rot(2,-yaw(r))*(v-align*V(ref[124],ref[125],ref[126]));
            // Approximate capture point correction. Move swing foot into
            // excess velocity, shift pressure under the stance foot.
            corr+=V(-.12*dv.y(),.15*dv.x(),0);
            corr*=balance;
            step=placement*V(-.23*dv.x(),.23*dv.y(),0);
        }
        Cmd out;
        for(int j=0;j<29;j++){
            double x=plain?ref[7+j]:ref[36+j],ff=0;
            if(!plain) ff=feed*ref[94+j]+kd[j]*ref[65+j];
            if(j<12){
                double support=j<6?contact:1-contact;
                // Flex the uphill leg and extend the downhill leg. Compensate at hip and ankle.
                if(!plain){
                    double bend=(j<6?1:-1)*sat(.8*e.x()+.065*gyro.x(),.34);
                    if(j%6==3) x+=bend;
                    if(j%6==0 || j%6==4) x-=.5*bend;
                }
                if(j%6==4) x+=sat(corr.y()*(plain?1:2*support),.22);
                if(j%6==5) x+=sat(corr.x()*(plain?1:2*support),.14);
                if(!plain && j%6==0) x+=sat((1-support)*step.x()+support*(.85*e.y()+.06*gyro.y()),.25);
                if(!plain && j%6==1) x+=sat((1-support)*step.y()+support*(.85*e.x()+.06*gyro.x()),.18);
                if(!plain && j%6==2) x+=sat(.25*e.z(),.12);
            }
            auto mix=[&](int i,double z){return (1-a)*start[i]+a*z;};
            x=std::clamp(mix(j,x),lo[j],hi[j]);
            out[j]=cmd[j]+sat(x-cmd[j],dt*std::min(10.,.5*speed[j]));
            double p=mix(29+j,kp[j]),d=mix(58+j,kd[j]);
            double t=sat(mix(87+j,ff),effort[j]*.75);
            // Scale all terms together to bound the predicted driver torque.
            double torque=p*(out[j]-s[j])-d*s[29+j]+t;
            double scale=std::min(1.,.9*effort[j]/(std::abs(torque)+1e-9));
            out[29+j]=scale*p; out[58+j]=scale*d; out[87+j]=scale*t;
        }
        for(double x:out) if(!std::isfinite(x)) return invalid;
        cmd=out;
        ++n;
        return active;
    }
};
} // namespace ct
