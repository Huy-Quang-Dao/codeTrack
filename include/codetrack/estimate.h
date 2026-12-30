#pragma once
#include "CodeTrack.h"
namespace predict {
using namespace ct;
// Forward velocity at the lowest sole patch by differential FK.
// Each proposal assumes a single stationary contact in the local world.
struct Odom {
    V velocity=V::Zero();
    double z=.76,left=.5;
    bool started=false;
    static V corner(const M&r,const double*q,int side,const V& offset) {
        M ankle=r*rot(1,q[0]-.1749)*rot(0,q[1])*rot(2,q[2])*rot(1,.1749+q[3]+q[4])*rot(0,q[5]);
        return foot(r,q,side)+ankle*offset;
    }
    void update(const Obs&s) {
        M R=Eigen::Quaterniond(s[58],s[59],s[60],s[61]).normalized().toRotationMatrix();
        V gyro(s[62],s[63],s[64]);
        M next=R*rot(0,gyro.x()*1e-5)*rot(1,gyro.y()*1e-5)*rot(2,gyro.z()*1e-5);
        V v[2]; double h[2],score[2];
        for(int i=0;i<2;i++){
            const double* q=s.data()+6*i;
            int side=1-2*i;
            double qp[6];
            for(int j=0;j<6;j++) qp[j]=q[j]+1e-5*q[j+29];
            V offset=V::Zero();
            h[i]=0;
            for(double x:{-.075,.095})for(double y:{-.026,.026}){
                V a(x,y,0);
                double height=-corner(R,q,side,a).z();
                if(height>h[i]){h[i]=height;offset=a;}
            }
            v[i]=(corner(R,q,side,offset)-corner(next,qp,side,offset))*1e5;
            score[i]=145*h[i]-2*std::min(1.5,(v[i]-velocity).norm());
        }
        left=1/(1+std::exp(std::clamp(score[1]-score[0],-30.,30.)));
        V candidate=left*v[0]+(1-left)*v[1];
        double height=std::max(h[0],h[1])-.003;
        velocity+=.4*(candidate-velocity).cwiseMin(.8).cwiseMax(-.8);
        z=started?.45*height+.55*(z+.005*velocity.z()):height;
        started=true;
    }
};
}
