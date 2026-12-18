#pragma once
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace imu {
constexpr double pi=3.14159265358979323846;
using V3=std::array<double,3>;
inline V3 add(V3 a,V3 b){for(int i=0;i<3;++i)a[i]+=b[i];return a;}
inline V3 scale(V3 a,double s){for(auto& v:a)v*=s;return a;}
inline double dot(V3 a,V3 b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline double norm(V3 a){return std::sqrt(dot(a,a));}
inline V3 cross(V3 a,V3 b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
struct RawSample {
    uint32_t seq{},sample_us{},rx_us{},rx_queue_drops{};
    std::array<int16_t,3> accel{},gyro{};
    int16_t temperature{};
};
// Receiver CSV v1: seq,sample_us,rx_us,ax,ay,az,gx,gy,gz,temp,rx_queue_drops.
// This is NOT the older 22-byte nRF packet layout.
inline std::optional<RawSample> parse_csv(std::string_view s){
    while(!s.empty() && (s.back()=='\r'||s.back()=='\n'))s.remove_suffix(1);
    std::array<int64_t,11> v{};
    for(size_t i=0;i<v.size();++i){
        auto p=s.find(',');
        if((i<10 && p==s.npos)||(i==10 && p!=s.npos))return {};
        auto token=s.substr(0,p);
        if(token.empty())return {};
        auto r=std::from_chars(token.data(),token.data()+token.size(),v[i]);
        if(r.ec!=std::errc{}||r.ptr!=token.data()+token.size())return {};
        if(i<3||i==10){if(v[i]<0||v[i]>UINT32_MAX)return {};}
        else if(v[i]<INT16_MIN||v[i]>INT16_MAX)return {};
        if(p!=s.npos)s.remove_prefix(p+1);
    }
    RawSample r;r.seq=uint32_t(v[0]);r.sample_us=uint32_t(v[1]);r.rx_us=uint32_t(v[2]);
    for(int i=0;i<3;++i){r.accel[i]=int16_t(v[3+i]);r.gyro[i]=int16_t(v[6+i]);}
    r.temperature=int16_t(v[9]);r.rx_queue_drops=uint32_t(v[10]);return r;
}
struct Timing { double t{},dt{}; uint32_t missing{}; bool reset{},duplicate{}; };
class SensorClock {
    bool initialized_=false;uint32_t seq_=0,us_=0;double t_=0;
public:
    void reset(){initialized_=false;t_=0;}
    Timing update(const RawSample& r){
        if(!initialized_){initialized_=true;seq_=r.seq;us_=r.sample_us;return {0,0,0,true,false};}
        uint32_t ds=r.seq-seq_,du=r.sample_us-us_;
        if(ds==0)return {t_,0,0,false,true}; // duplicates must not move the reference
        bool bad=ds>=0x80000000u||du==0||du>100000u;
        seq_=r.seq;us_=r.sample_us;
        if(bad){t_=0;return {0,0,0,true,false};}
        double dt=du*1e-6;t_+=dt;return {t_,dt,ds-1,false,false};
    }
};
struct Attitude {
    std::array<double,4> q{1,0,0,0}; // wxyz; sensor body -> gravity-aligned world
    V3 bias_dps{},omega_rad_s{};
    double roll{},pitch{},accel_weight{};
    bool valid=false;
};
struct IAttitudeEstimator {
    virtual ~IAttitudeEstimator()=default;
    virtual void reset()=0;
    virtual Attitude update(const RawSample&,double dt)=0;
};
// Ports the geometry of live_imu.m, but uses a resettable contiguous 5s
// calibration accumulator, not MATLAB's moving calibration window.
// Sensor MUST be physically still; constant slow rotation is not observable as bias.
class QuaternionComplementary final:public IAttitudeEstimator {
    Attitude state_;double cal_time_=0,gref_=1;size_t n_=0;
    V3 am_{},gm_{},am2_{},gm2_{},prev_{};
    static std::array<double,4> multiply(std::array<double,4>a,std::array<double,4>b){
        V3 av{a[1],a[2],a[3]},bv{b[1],b[2],b[3]};
        auto c=add(add(scale(bv,a[0]),scale(av,b[0])),cross(av,bv));
        return {a[0]*b[0]-dot(av,bv),c[0],c[1],c[2]};
    }
    void angles(){auto q=state_.q;double w=q[0],x=q[1],y=q[2],z=q[3];
        state_.roll=std::atan2(2*(y*z+w*x),1-2*(x*x+y*y));
        state_.pitch=std::asin(std::clamp(-2*(x*z-w*y),-1.,1.));}
public:
    void reset()override{state_=Attitude{};cal_time_=0;n_=0;am_={};gm_={};am2_={};gm2_={};prev_={};gref_=1;}
    Attitude update(const RawSample& r,double dt)override{
        V3 a{},g{};for(int i=0;i<3;++i){a[i]=r.accel[i]/16384.;g[i]=r.gyro[i]/131.;}
        if(!state_.valid){
            double m=norm(a);
            if(m<.8||m>1.2||norm(g)>5){reset();return state_;}
            ++n_;cal_time_+=dt;
            for(int i=0;i<3;++i){double da=a[i]-am_[i],dg=g[i]-gm_[i];
                am_[i]+=da/double(n_);gm_[i]+=dg/double(n_);
                am2_[i]+=da*(a[i]-am_[i]);gm2_[i]+=dg*(g[i]-gm_[i]);}
            if(cal_time_<5||n_<200)return state_;
            for(int i=0;i<3;++i)if(am2_[i]/double(n_-1)>.025*.025||gm2_[i]/double(n_-1)>.5*.5){reset();return state_;}
            state_.bias_dps=gm_;gref_=norm(am_);
            double roll=std::atan2(am_[1],am_[2]),pitch=std::atan2(-am_[0],std::hypot(am_[1],am_[2]));
            state_.q={std::cos(roll/2)*std::cos(pitch/2),std::sin(roll/2)*std::cos(pitch/2),
                std::cos(roll/2)*std::sin(pitch/2),-std::sin(roll/2)*std::sin(pitch/2)};
            state_.valid=true;
            for(int i=0;i<3;++i)prev_[i]=(g[i]-gm_[i])*pi/180.;
            state_.omega_rad_s=prev_;angles();return state_;
        }
        V3 omega{};for(int i=0;i<3;++i)omega[i]=(g[i]-state_.bias_dps[i])*pi/180.;
        auto q=state_.q;double w=q[0],x=q[1],y=q[2],z=q[3];
        V3 predicted_gravity{2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)};
        double mag=norm(a);state_.accel_weight=std::max(0.,1-std::abs(mag/gref_-1)/.15);
        V3 error=mag>0?cross(scale(a,1/mag),predicted_gravity):V3{};
        // kP = 1 / s. Norm gating is a heuristic, not proof of no linear acceleration.
        V3 corrected=add(scale(add(prev_,omega),.5),scale(error,state_.accel_weight));
        double rate=norm(corrected),angle=rate*dt;
        double factor=rate>1e-12?std::sin(angle/2)/rate:dt/2;
        state_.q=multiply(q,{std::cos(angle/2),corrected[0]*factor,corrected[1]*factor,corrected[2]*factor});
        double qn=0;for(double v:state_.q)qn+=v*v;
        for(auto& v:state_.q)v/=std::sqrt(qn);
        prev_=omega;state_.omega_rad_s=omega;angles();return state_;
    }
};
struct IScalarFilter { virtual ~IScalarFilter()=default;virtual void reset()=0;virtual double update(double,double)=0; };
class OnePole final:public IScalarFilter {
    double tau_,y_=0;bool ready_=false;
public:
    explicit OnePole(double tau):tau_(tau){if(tau<0)throw std::invalid_argument("negative tau");}
    void reset()override{ready_=false;}
    double update(double x,double dt)override{
        if(!ready_){ready_=true;return y_=x;}
        double alpha=tau_==0?1:-std::expm1(-dt/tau_);
        return y_+=alpha*(x-y_);
    }
};
struct Trend {double slope=0;bool valid=false;};
struct ITrendEstimator {virtual ~ITrendEstimator()=default;virtual void reset()=0;virtual Trend update(double t,double y)=0;};
// Time-based trailing OLS, irregular dt accepted. Shifted moments avoid squaring
// large epoch timestamps. O(1) amortized with periodic O(capacity) rebasing.
template<size_t Capacity=512> class SlidingOLS final:public ITrendEstimator {
    struct Point{double t{},y{};};std::array<Point,Capacity> ring_{};
    size_t head_=0,n_=0,updates_=0;double window_,last_=0,sx_=0,sy_=0,sxx_=0,sxy_=0;
    void remove(double now){auto p=ring_[head_];double x=p.t-now;
        sx_-=x;sy_-=p.y;sxx_-=x*x;sxy_-=x*p.y;head_=(head_+1)%Capacity;--n_;}
public:
    explicit SlidingOLS(double window=.2):window_(window){static_assert(Capacity>=3);if(window<=0)throw std::invalid_argument("window");}
    void reset()override{head_=n_=updates_=0;last_=sx_=sy_=sxx_=sxy_=0;}
    Trend update(double t,double y)override{
        if(n_&&t<=last_)reset();
        double d=n_?t-last_:0,old_sx=sx_;
        sx_-=double(n_)*d;sxx_+=-2*d*old_sx+double(n_)*d*d;sxy_-=d*sy_;last_=t;
        while(n_&&(ring_[head_].t<t-window_||n_==Capacity))remove(t);
        ring_[(head_+n_)%Capacity]={t,y};++n_;sy_+=y;
        if(++updates_%1024==0){sx_=sy_=sxx_=sxy_=0;for(size_t i=0;i<n_;++i){auto p=ring_[(head_+i)%Capacity];double x=p.t-t;sx_+=x;sy_+=p.y;sxx_+=x*x;sxy_+=x*p.y;}}
        double den=double(n_)*sxx_-sx_*sx_;
        bool ready=n_>=3&&t-ring_[head_].t>=window_*.8&&den>1e-14;
        return {ready?(double(n_)*sxy_-sx_*sy_)/den:0,ready};
    }
};
struct IRateEstimator {virtual ~IRateEstimator()=default;virtual void reset()=0;virtual double update(const Attitude&,double pitch,double dt)=0;};
class GyroPitchRate final:public IRateEstimator {
    OnePole lowpass_;
public:
    explicit GyroPitchRate(double tau=.02):lowpass_(tau){}
    void reset()override{lowpass_.reset();}
    double update(const Attitude&a,double,double dt)override{
        return lowpass_.update(a.omega_rad_s[1]*std::cos(a.roll)-a.omega_rad_s[2]*std::sin(a.roll),dt);
    }
};
class DifferenceRate final:public IRateEstimator {
    OnePole lowpass_;bool ready_=false;double prev_=0;
public:
    explicit DifferenceRate(double tau=.03):lowpass_(tau){}
    void reset()override{ready_=false;lowpass_.reset();}
    double update(const Attitude&,double pitch,double dt)override{
        if(!ready_||dt<=0){ready_=true;prev_=pitch;return 0;}
        double rate=(pitch-prev_)/dt;prev_=pitch;return lowpass_.update(rate,dt);
    }
};
struct Features {
    uint32_t seq{};double sensor_s{},pitch{},filtered_pitch{},fast_rate{},trend{};
    Attitude attitude{};bool valid=false;
};
class Pipeline {
    SensorClock clock_;std::unique_ptr<IAttitudeEstimator> attitude_;
    std::unique_ptr<IScalarFilter> filter_;std::unique_ptr<ITrendEstimator> trend_;
    std::unique_ptr<IRateEstimator> rate_;
    void reset_algorithms(){attitude_->reset();filter_->reset();trend_->reset();rate_->reset();}
public:
    Pipeline(std::unique_ptr<IAttitudeEstimator>a,std::unique_ptr<IScalarFilter>f,
        std::unique_ptr<ITrendEstimator>t,std::unique_ptr<IRateEstimator>r):
        attitude_(std::move(a)),filter_(std::move(f)),trend_(std::move(t)),rate_(std::move(r)){
        if(!attitude_||!filter_||!trend_||!rate_)throw std::invalid_argument("null strategy");}
    void reset(){clock_.reset();reset_algorithms();}
    std::optional<Features> update(const RawSample&r){
        auto tm=clock_.update(r);if(tm.duplicate)return {};
        if(tm.reset)reset_algorithms();
        Features f;f.seq=r.seq;f.sensor_s=tm.t;f.attitude=attitude_->update(r,tm.dt);
        if(!f.attitude.valid)return f;
        f.pitch=f.attitude.pitch;f.filtered_pitch=filter_->update(f.pitch,tm.dt);
        f.fast_rate=rate_->update(f.attitude,f.pitch,tm.dt);
        auto tr=trend_->update(tm.t,f.filtered_pitch);f.trend=tr.slope;
        // Scalar Euler pitch becomes a poor control coordinate near +/-90 degrees.
        f.valid=tr.valid&&std::abs(f.pitch)<80*pi/180.;return f;
    }
};
struct Intent {double pitch_rate_rad_s=0;bool active=false;};
struct IControlPolicy {virtual ~IControlPolicy()=default;virtual Intent update(const Features&,double dt)=0;virtual void reset()=0;};
// Demonstration in abstract sensor-pitch coordinates, NOT a robot arm command.
class BandPolicy final:public IControlPolicy {
    double reference_,half_band_,last_=0;
public:
    explicit BandPolicy(double reference=0,double half_band=5*pi/180.):reference_(reference),half_band_(half_band){}
    void reset()override{last_=0;}
    Intent update(const Features&f,double dt)override{
        if(!f.valid||!std::isfinite(f.filtered_pitch)||!std::isfinite(f.fast_rate)||dt<=0){reset();return {};}
        double nearest=std::clamp(f.filtered_pitch,reference_-half_band_,reference_+half_band_);
        double error=f.filtered_pitch-nearest;
        double desired=std::clamp(-1.*error-.1*f.fast_rate,-.15,.15);
        last_+=std::clamp(desired-last_,-.3*dt,.3*dt);return {last_,true};
    }
};
struct IRobotSink {
    virtual ~IRobotSink()=default;
    // Implementation must have its own bounded network worker and command expiry.
    // Returning false or unhealthy() must latch the supervisory system inactive.
    virtual bool submit(const Intent&)=0;
    virtual bool healthy()const=0;
    virtual void stop()noexcept=0;
};
class NullRobotSink final:public IRobotSink {
public:bool submit(const Intent&)override{return true;}bool healthy()const override{return true;}void stop()noexcept override{}
};
} // namespace imu
