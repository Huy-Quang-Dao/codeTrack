#include "Rules.h"
#include <iostream>
using namespace rules;
// The law must answer bad or dangerous sensor data with a stop code, never with a new command.
int main(int argc,char**argv){
    if(argc!=3)return 1;
    auto rows=read(argv[1]);std::array<double,64> k;
    std::ifstream f(argv[2]);for(auto& a:k)if(!(f>>a))return 2;
    Obs o{};o[58]=1;
    auto check=[&](int i,double x,Result result){
        Law law;auto s=o;s[i]=x;
        auto r=law.step(s,V::Zero(),rows.data(),rows.size(),k.data());
        if(r!=result||law.cmd!=law.start)throw std::logic_error("safety test failed");
    };
    check(0,0,active);check(0,8,limit);check(30,33,limit);check(0,NAN,invalid);
    check(58,0,invalid);check(63,INFINITY,invalid);
    for(double tilt:{.51,1.5}){
        Law law;o[58]=std::cos(tilt/2);o[59]=std::sin(tilt/2);
        if(law.step(o,V::Zero(),rows.data(),rows.size(),k.data())!=(tilt>1?fall:ct::tilt))return 3;
    }
    std::cout<<"Safety and first command OK\n";
}
