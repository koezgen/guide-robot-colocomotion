#include "imu/core.hpp"
#include <iostream>
#include <random>
#include <vector>
void check(bool ok,const char*msg){if(!ok)throw std::runtime_error(msg);}
void near(double a,double b,double tol,const char*msg){check(std::abs(a-b)<tol,msg);}
int main(){try{
    auto raw=imu::parse_csv("6671,67041644,7774268,-762,1296,17176,-173,71,-112,-4061,0\r");
    check(bool(raw),"real CSV");check(raw->gyro[0]==-173&&raw->temperature==-4061,"field order");
    for(const char*s:{"1,2,3,4,5,6,7,8,9,10","1,2,3,4,5,6,7,8,9,10,11,12",
        "1,2,3,4,5,6,7,8,9,32768,0","-1,2,3,4,5,6,7,8,9,10,0",
        "1,2,3,4,5,6,7,8,9,nan,0","1,2,3,4,5,6,7,8,9,10x,0"})check(!imu::parse_csv(s),"bad CSV rejected");
    imu::SensorClock clock;imu::RawSample r;r.seq=UINT32_MAX-1;r.sample_us=UINT32_MAX-4999;
    clock.update(r);++r.seq;r.sample_us+=10000;near(clock.update(r).dt,.01,1e-12,"timestamp wrap");
    check(clock.update(r).duplicate,"duplicate");++r.seq;r.sample_us+=10000;
    auto t=clock.update(r);check(!t.reset,"seq wrap");near(t.dt,.01,1e-12,"seq wrap dt");
    r.seq=0;r.sample_us=20;check(clock.update(r).duplicate,"same seq is duplicate");
    r.seq=1;r.sample_us=30;check(clock.update(r).reset,"reboot discontinuity");
    imu::SlidingOLS<> ols(.2);std::vector<std::pair<double,double>> hist;double x=0;
    // Independent direct regression reference checks ring eviction, irregular
    // times and multiple moment rebases, not only a linear implementation mirror.
    for(int i=0;i<10000;++i){x+=.008+.0007*(i%7);double y=std::sin(3*x)+.04*std::cos(23*x);hist.emplace_back(x,y);
        while(hist.front().first<x-.2)hist.erase(hist.begin());
        auto tr=ols.update(x,y);
        if(tr.valid){double mx=0,my=0,num=0,den=0;for(auto p:hist){mx+=p.first;my+=p.second;}mx/=hist.size();my/=hist.size();
            for(auto p:hist){num+=(p.first-mx)*(p.second-my);den+=(p.first-mx)*(p.first-mx);}near(tr.slope,num/den,1e-7,"OLS independent regression");}}
    imu::DifferenceRate difference(0);imu::Attitude a;difference.update(a,1,.01);
    near(difference.update(a,1.02,.01),2,1e-10,"finite difference");
    imu::GyroPitchRate gyro(0);a.roll=imu::pi/2;a.omega_rad_s={0,2,3};near(gyro.update(a,0,.01),-3,1e-10,"Euler rate mapping");
    imu::QuaternionComplementary fusion;r={};r.accel={0,0,16384};r.gyro={131,-262,0};
    for(int i=0;i<510;++i)a=fusion.update(r,.01);
    check(a.valid,"stationary calibration");near(a.bias_dps[0],1,1e-10,"gyro bias");near(a.pitch,0,1e-10,"stationary tilt");
    // 30 deg static tilt after a reset, and quaternion norm under a dynamic run.
    fusion.reset();r.accel={-8192,0,14189};r.gyro={0,0,0};
    for(int i=0;i<510;++i)a=fusion.update(r,.01);
    near(a.pitch,imu::pi/6,1e-4,"tilt geometry");
    r.gyro={0,1310,0};for(int i=0;i<200;++i)a=fusion.update(r,.01);
    double qn=0;for(auto v:a.q)qn+=v*v;near(qn,1,1e-12,"quaternion norm");
    imu::BandPolicy p;imu::Features f;check(!p.update(f,.02).active,"invalid control inactive");
    f.valid=true;f.filtered_pitch=1;for(int i=0;i<100;++i){auto intent=p.update(f,.02);check(std::abs(intent.pitch_rate_rad_s)<=.15,"command clamp");}
    f.filtered_pitch=std::numeric_limits<double>::quiet_NaN();check(!p.update(f,.02).active,"NaN control inactive");
    std::cout<<"PASS: parser, wrap/reset, irregular OLS, derivatives, fusion, policy limits\n";
}catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
