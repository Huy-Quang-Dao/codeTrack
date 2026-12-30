#pragma once
#include "CodeTrack.h"
#include "estimate.h"
#include <Eigen/Cholesky>
namespace rules {
using namespace ct;
using Vec=Eigen::Matrix<double,6,1>;
using J=Eigen::Matrix<double,3,6>;
struct Leg {
 V p; M R; J jac,axis;
 Leg(M r,const double*q,double side){
   p=r*V(0,side*.06445,-.1027); R=r;
   auto joint=[&](int i,int a,V dr){
     axis.col(i)=R.col(a);jac.col(i)=p;
     R*=rot(a,q[i]);p+=R*dr;
   };
   joint(0,1,V(0,side*.052,-.030465));R*=rot(1,-.1749);
   joint(1,0,V(.025,0,-.12412));
   joint(2,2,V(-.078273,side*.00215,-.17734));R*=rot(1,.1749);
   joint(3,1,V(0,0,-.30001)); joint(4,1,V(0,0,-.01756));joint(5,0,V(.025,0,-.035));
   for(int i=0;i<6;i++)jac.col(i)=axis.col(i).cross(p-jac.col(i));
 }
 Vec ik(V x) const {
   J a=jac;a.rightCols<2>().setZero();
   return a.transpose()*(a*a.transpose()+.007*M::Identity()).ldlt().solve(x);
 }
};
inline M quat(const double*q){return Eigen::Quaterniond(q[0],q[1],q[2],q[3]).normalized().toRotationMatrix();}
inline double unit(double x){return std::clamp(x,0.,1.);}
struct Law {
 Cmd start{},cmd{};
 std::array<double,29> filteredTarget{},stage{};
 Vec memory[2]={Vec::Zero(),Vec::Zero()};
 int n=0,phase=0;double lean=0,err=0,last=0,shift=0,travel=0;
 M align=M::Identity(),filtered=M::Identity();
 predict::Odom od;
 V velocity=V::Zero(),old=V::Zero();
 V e=V::Zero(),dv=V::Zero(),dx=V::Zero();
 double left=.5,saturation=0;
 Result step(const Obs&s,const V&acc,const Row*rows,int len,const double*k,const double*diagnostic=nullptr){
   for(double a:s)if(!std::isfinite(a))return invalid;
   if(!acc.allFinite()||std::abs(Eigen::Map<const Eigen::Vector4d>(&s[58]).norm()-1)>.1)return invalid;
   M raw=quat(&s[58]); V gyro(s[62],s[63],s[64]);
   if(!n){filtered=raw;align=rot(2,yaw(raw)-yaw(quat(&rows[0][3])));}
   M prior=filtered*rot(0,gyro[0]*dt)*rot(1,gyro[1]*dt)*rot(2,gyro[2]*dt);
   filtered=Eigen::Quaterniond(prior).slerp(k[42]?.022:.11,Eigen::Quaterniond(raw)).toRotationMatrix();
   M r=filtered;
   auto pose=[&](int i){return M(align*quat(&rows[std::clamp(i,0,len-1)][3]));};
   auto& origin=rows[n]; M rr=pose(n);
   lean=std::acos(sat(r(2,2),1));
   if(raw(2,2)<std::cos(1.3)||std::abs(raw(2,2)-rr(2,2))>.8)return fall;
   double sum=0;
   for(int j=0;j<29;j++){
      if(std::abs(s[29+j])>speed[j]||s[j]<lo[j]-.05||s[j]>hi[j]+.05||!std::isfinite(cmd[j])||cmd[j]<lo[j]||cmd[j]>hi[j])return limit;
      sum+=std::pow(s[j]-origin[7+j],2);
   }
   err=std::sqrt(sum/29);
   if(lean>.48||(n&&lean>.2&&lean+.085*(lean-last)/dt>.40))return tilt;
   M rel=rr.transpose()*r;
   e=V(rel(2,1),-rel(2,0),rel(1,0));
   if(n>75&&(err>.40||e.head<2>().norm()>.36))return error;
   last=lean;
   Obs obs=s;
   Eigen::Quaterniond fq(r);
   obs[58]=fq.w();obs[59]=fq.x();obs[60]=fq.y();obs[61]=fq.z();
   od.update(obs);
   velocity=od.velocity;
   if(diagnostic)velocity=Eigen::Map<const V>(diagnostic);
   // Contact clock. Correct a fraction of the support mismatch, then decay.
   if(k[25]!=0){
     double gradient=rows[std::min(len-1,n+10)][123]-rows[std::max(0,n-10)][123];
     double correction=k[25]*(od.left-origin[123])*gradient;
     double oldShift=shift;
     shift=sat(shift+sat(correction-.012*shift,.24),std::min(16.,(len-1-n)*.25));
     travel+=std::abs(shift-oldShift);
   }
   phase=std::clamp(n+int(std::round(shift)),0,len-1);
   const Row& ref=rows[phase];
   M local=rot(2,-yaw(r));
   V vref=align*Eigen::Map<const V>(&ref[124]);
   dv=local*(velocity-vref);
   left=od.left*k[0]+ref[123]*(1-k[0]);
   Leg a(local*r,s.data(),1),b(local*r,s.data()+6,-1);
   Leg A(local*rr,&ref[36],1),B(local*rr,&ref[42],-1);
   dx=left*(A.p-a.p)+(1-left)*(B.p-b.p);
   V cp=dx*k[1]+dv*k[2];
   V tiltvec=e*k[3]+gyro*k[4];
   Cmd goal{};
   for(int j=0;j<29;j++){
      goal[j]=ref[36+j];
      goal[87+j]=k[5]*ref[94+j]+k[6]*kd[j]*ref[65+j];
   }
   if(k[42]){
      // Keep the upper arms clear of the trunk.
      if(k[62]>0){
         goal[16]=std::max(k[62],goal[16]);
         goal[23]=std::min(-k[62],goal[23]);
      }
      V expected(ref[125],-ref[124],0);
      V residual(r(2,1)-expected.x(),-r(2,0)-expected.y(),0);
      auto& next=rows[std::min(len-1,n+6)];
      V rate=gyro-V(next[125]-ref[125],ref[124]-next[124],0)/.03;
      V dr=.5*(A.p+B.p-a.p-b.p);
      // Use the projected attitude when computing displacement.
      M flat=rot(1,std::asin(-ref[124]))*rot(0,std::atan2(ref[125],ref[126]));
      dr=.5*(foot(flat,&ref[36],1)+foot(flat,&ref[42],-1)-a.p-b.p);
      V speed=local*velocity;
      for(int l=0;l<2;l++){
        int j=6*l;
        // Spin the pelvis about its centre, keeping both sole frames fixed.
        if(k[60]){
           Leg want(flat,&ref[36+j],1-2*l);
           Eigen::Matrix<double,6,6> Jac;
           Jac<<want.jac,want.axis;
           Vec twist;
           twist<<V::UnitZ().cross(want.p),V::UnitZ();
           Vec delta=(Jac.transpose()*Jac+.001*Eigen::Matrix<double,6,6>::Identity()).ldlt().solve(Jac.transpose()*twist);
           delta*=sat(k[60]*e.z()+k[61]*gyro.z(),.35);
           for(int h=0;h<6;h++)goal[j+h]+=delta[h];
        }
        goal[j+2]+=sat(k[58]*e.z()+k[59]*gyro.z(),.38);
        double pitch=k[43]*residual.y()+k[44]*rate.y()+k[45]*dr.x()+k[46]*speed.x();
        double roll=k[47]*residual.x()+k[48]*rate.x()-k[49]*dr.y()-k[50]*speed.y();
        goal[j]+=k[51]*residual.y()+k[52]*rate.y();
        goal[j+1]+=k[53]*residual.x()+k[54]*rate.x();
        goal[j+4]+=sat(pitch,.24)+k[55];
        goal[j+5]+=sat(roll,.15);
        double bend=(1-2*l)*sat(k[56]*residual.x()+k[57]*rate.x(),.18);
        goal[j+3]+=bend;goal[j]-=.5*bend;goal[j+4]-=.5*bend;
      }
   }else{
   M delta=pose(phase).transpose()*pose(phase+3);
   V wr(delta(2,1),-delta(2,0),delta(1,0));
   wr/=(3*dt);
   V spin=gyro-wr;
   // Counter-rotate the waist and swing the arms against yaw velocity error.
   goal[12]+=sat(k[26]*spin.z(),.31);
   goal[15]-=sat(k[27]*spin.z(),.5);
   goal[22]+=sat(k[27]*spin.z(),.5);
   goal[13]+=sat(k[26]*spin.x(),.20);
   goal[14]+=sat(k[26]*spin.y(),.20);
   V span=a.p-b.p;span.z()=0;
   double yawerr=std::atan2(rel(1,0),rel(0,0));
   // Opposed horizontal shears develop a pure couple between loaded feet.
   double yawTorque=-k[28]*sat(yawerr,.8)-k[29]*spin.z();
   V shear=V::UnitZ().cross(span)*yawTorque/(.008+span.squaredNorm());
   double cap=.46*340*std::min(left,1-left);
   shear*=std::min(1.,cap/(shear.norm()+1e-6));
   for(int l=0;l<2;l++){
      double w=l?1-left:left, side=1-2*l;
      auto& leg=l?b:a;auto& desired=l?B:A;
      Vec u=Vec::Zero(),tau=Vec::Zero();
      u[0]=w*tiltvec.y();u[1]=w*tiltvec.x();u[2]=k[7]*e.z();
      u[4]=w*sat(e.y()*k[8]+gyro.y()*k[9]+k[10]*cp.x(),.22);
      u[5]=w*sat(e.x()*k[8]+gyro.x()*k[9]-k[10]*cp.y(),.15);
      double bend=side*sat(k[11]*e.x()+k[12]*gyro.x(),.32);
      u[3]+=bend;u[0]-=.5*bend;u[4]-=.5*bend;
      u[0]-=(1-w)*cp.x()*k[13];u[1]+=(1-w)*cp.y()*k[13];
      if(k[14]!=0||k[15]!=0){
         V f=-k[14]*dx-k[15]*dv;
         f.z()=sat(f.z(),110);
         double load=w*std::max(0.,340+f.z());
         f*=w; f.head<2>()*=std::min(1.,.45*load/(f.head<2>().norm()+1.e-6));
         V moment(-load*sat(cp.y(),.023),load*sat(cp.x(),.073),0);
         tau=-leg.jac.transpose()*f+leg.axis.transpose()*moment;
      }
      // Swing foot placement with separate fore-aft and lateral gains.
      if(k[19]!=0||k[20]!=0){
        V step=dx+k[21]*dv;
        V delta(sat(step.x()*k[19],.20),sat(step.y()*k[20],.15),0);
        double width=side*(desired.p.y()-(l?A.p.y():B.p.y()));
        delta.y()=side*std::max(side*delta.y(),std::min(0.,.105-width));
        u+=(1-w)*desired.ik(delta);
      }
      u[2]+=w*sat(k[22]*e.z()+k[23]*spin.z(),.35);
      // Differential leg length instead of an ankle roll alone.
      if(k[24]!=0)u+=desired.ik(V(0,0,side*sat(k[24]*(e.x()+.09*spin.x()),.066)));
      tau-=side*leg.jac.transpose()*shear;
      // Set swing-foot yaw while it is unloaded. Increase reach on the outside.
      V tangent=V::UnitZ().cross(desired.p);
      if(k[30]!=0)u+=(1-w)*desired.ik(-tangent*sat(k[30]*yawerr,.55));
      u[2]-=(1-w)*sat(k[31]*(yawerr+.15*spin.z()),.48);
      // Bring the sole parallel to the floor without stiffening a swing ankle.
      u[4]+=w*k[32]*leg.R(2,0);
      u[5]-=w*k[33]*leg.R(2,1);
      // Retain the displacement that produced touchdown instead of snapping back.
      if(k[34]!=0){
         memory[l]=(1.-w)*u+w*(1.-k[35])*memory[l];
         u+=k[34]*w*memory[l];
      }
      // Swing clearance tracks speed and low load.
      double lift=k[36]*(1-w)*unit(vref.norm())*unit(12*(.07+leg.p.z()+od.z));
      u[3]+=lift;u[0]-=.5*lift;u[4]-=.5*lift;
      // Keep stance close to the segment from today's COM to its current support.
      if(k[37]!=0||k[38]!=0){
        V adjust=desired.p-leg.p;
        adjust.x()*=k[37];adjust.y()*=k[37];adjust.z()*=k[38];
        u+=w*desired.ik(adjust.cwiseMin(.075).cwiseMax(-.075));
      }
      // Project downhill velocity into hip and ankle in the sole frame.
      V localSpeed=leg.R.transpose()*dv;
      u[0]+=w*sat(k[39]*localSpeed.x(),.23);
      u[1]-=w*sat(k[40]*localSpeed.y(),.23);
      // Unload a leg early when the reference is leaving the stance.
      double future=rows[std::min(len-1,phase+16)][123];
      double unload=side*(ref[123]-future)*k[41];
      u[3]+=unload;u[0]-=.5*unload;u[4]-=.5*unload;
      for(int j=0;j<6;j++){
         goal[l*6+j]+=sat(u[j],.36);
         goal[l*6+j+87]+=tau[j];
      }
   }
   }
   double t=unit(n*dt/k[16]); t=t*t*(3-2*t);
   saturation=0;
   for(int j=0;j<29;j++){
     auto mix=[&](int i,double x){return (1-t)*start[i]+t*x;};
     double x=std::clamp(mix(j,goal[j]),lo[j],hi[j]);
     if(k[63]>0){
        if(!n)stage[j]=filteredTarget[j]=start[j];
        stage[j]+=k[63]*(x-stage[j]);
        filteredTarget[j]+=k[63]*(stage[j]-filteredTarget[j]);
        x=filteredTarget[j];
     }
     cmd[j]=std::clamp(cmd[j]+sat(x-cmd[j],.05),lo[j],hi[j]);
     double p=mix(j+29,kp[j]*k[17]),d=mix(j+58,kd[j]*k[18]),f=sat(mix(j+87,goal[j+87]),.75*effort[j]);
     double scale=std::min(1.,.9*effort[j]/(std::abs(p*(cmd[j]-s[j])-d*s[j+29]+f)+1e-9));
     saturation+=scale<1;
     cmd[j+29]=p*scale;cmd[j+58]=d*scale;cmd[j+87]=f*scale;
   }
   for(double a:cmd)if(!std::isfinite(a))return invalid;
   n++;return active;
 }
};
}
