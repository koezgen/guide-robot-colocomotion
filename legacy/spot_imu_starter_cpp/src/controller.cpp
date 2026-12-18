#include "imu/core.hpp"
#include "imu/io.hpp"
#include <csignal>
#include <iomanip>
#include <iostream>
#include <sstream>
namespace{volatile std::sig_atomic_t running=1;void stop(int){running=0;}}
int main(int argc,char**argv){try{
    std::string host="127.0.0.1",log="features.csv",method="gyro";
    for(int i=1;i<argc;++i){std::string a=argv[i];
        if(a=="--host"&&i+1<argc)host=argv[++i];
        else if(a=="--log"&&i+1<argc)log=argv[++i];
        else if(a=="--rate"&&i+1<argc)method=argv[++i];
        else throw std::invalid_argument("usage: imu_controller --host 127.0.0.1 --rate gyro|difference --log features.csv");}
    std::unique_ptr<imu::IRateEstimator>rate;
    if(method=="gyro")rate=std::make_unique<imu::GyroPitchRate>();
    else if(method=="difference")rate=std::make_unique<imu::DifferenceRate>();
    else throw std::invalid_argument("unknown rate strategy");
    imu::Pipeline pipeline(std::make_unique<imu::QuaternionComplementary>(),std::make_unique<imu::OnePole>(.02),
        std::make_unique<imu::SlidingOLS<>>(.2),std::move(rate));
    imu::BandPolicy policy;imu::NullRobotSink sink; // NO real robot connection in starter
    [[maybe_unused]] imu::io::Network network;imu::io::Handle socket(imu::io::connect_to(host,7102));
    imu::io::AsyncLog logger(log);
    logger.write("kind,local_s,seq,sensor_s,valid,pitch_rad,filtered_pitch_rad,fast_rad_s,trend_rad_s,intent_rad_s,transport_excess_s\n");
    std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
    double last_sample=-1e20,last_control=imu::io::seconds(),last_print=0,min_offset=1e30,excess=0;
    double min_sensor_offset=1e30,sensor_lag=0,last_sensor_time=-1;uint64_t last_broker=0;
    imu::Features latest;std::string pending;char buf[4096];bool stream_fault=false;uint32_t prev_drops=0;bool have_drops=false;
    std::cerr<<"DRY RUN only. No SDK, lease, power, or motion RPC. Hold IMU still for 5 s.\n";
    auto reset=[&](){pipeline.reset();policy.reset();sink.stop();latest={};last_sample=-1e20;
        min_offset=1e30;min_sensor_offset=1e30;last_sensor_time=-1;have_drops=false;};
    auto process=[&](const std::string&line,double now){
        if(line.rfind("#",0)==0){if(line.find("imu_csv_v1")!=std::string::npos)reset();return;}
        if(line.rfind("IMU1,",0)!=0){stream_fault=true;return;}
        auto comma=line.find(',',5);if(comma==std::string::npos){stream_fault=true;return;}
        uint64_t broker=0;auto v=std::string_view(line).substr(5,comma-5);
        auto result=std::from_chars(v.data(),v.data()+v.size(),broker);
        if(result.ec!=std::errc{}||result.ptr!=v.data()+v.size()){stream_fault=true;return;}
        auto raw=imu::parse_csv(std::string_view(line).substr(comma+1));
        if(!raw){stream_fault=true;return;}
        if(last_broker&&broker<last_broker)reset();
        last_broker=broker;
        if(have_drops&&raw->rx_queue_drops!=prev_drops){stream_fault=true;}
        prev_drops=raw->rx_queue_drops;have_drops=true;
        auto f=pipeline.update(*raw);if(!f)return; // duplicates do not refresh watchdog
        if(f->sensor_s<last_sensor_time){min_sensor_offset=1e30;}
        last_sensor_time=f->sensor_s;
        double offset=now-double(broker)*1e-6;min_offset=std::min(min_offset,offset);excess=offset-min_offset;
        double sensor_offset=now-f->sensor_s;min_sensor_offset=std::min(min_sensor_offset,sensor_offset);
        sensor_lag=sensor_offset-min_sensor_offset; // excess lag, NOT absolute sample age
        latest=*f;last_sample=now;
        std::ostringstream o;o<<std::setprecision(12)<<"sample,"<<now<<','<<latest.seq<<','<<latest.sensor_s<<','<<latest.valid<<','
            <<latest.pitch<<','<<latest.filtered_pitch<<','<<latest.fast_rate<<','<<latest.trend<<",0,"<<std::max(excess,sensor_lag)<<'\n';logger.write(o.str());
    };
    while(running){
        if(imu::io::wait(socket.s,false,2)){
            int n=int(recv(socket.s,buf,sizeof buf,0));
            if(n==0){stream_fault=true;break;}
            if(n<0&&!imu::io::would_block())throw std::runtime_error("socket read failed");
            if(n>0){pending.append(buf,size_t(n));size_t p;
                while((p=pending.find('\n'))!=std::string::npos){auto line=pending.substr(0,p);pending.erase(0,p+1);process(line,imu::io::seconds());}
                if(pending.size()>4096){stream_fault=true;break;}}
        }
        double now=imu::io::seconds();
        if(now-last_control>=.02){
            bool ok=!stream_fault&&latest.valid&&now-last_sample<=.1&&excess<=.05&&sensor_lag<=.05&&sink.healthy();
            imu::Intent intent;
            if(ok)intent=policy.update(latest,now-last_control);
            else{policy.reset();sink.stop();}
            if(intent.active&&!sink.submit(intent)){stream_fault=true;sink.stop();}
            std::ostringstream o;o<<std::setprecision(12)<<"control,"<<now<<','<<latest.seq<<','<<latest.sensor_s<<','<<ok
                <<','<<latest.pitch<<','<<latest.filtered_pitch<<','<<latest.fast_rate<<','<<latest.trend<<','<<intent.pitch_rate_rad_s<<','<<std::max(excess,sensor_lag)<<'\n';logger.write(o.str());
            if(now-last_print>=.5){std::cerr<<(ok?"DRY_ACTIVE":"INACTIVE")<<" seq="<<latest.seq<<" pitch_deg="<<latest.pitch*180/imu::pi
                <<" fast_dps="<<latest.fast_rate*180/imu::pi<<" trend_dps="<<latest.trend*180/imu::pi<<"\n";last_print=now;}
            last_control=now; // Skip missed ticks; do not replay old commands.
        }
    }
    sink.stop();if(stream_fault){std::cerr<<"Stream fault/disconnect; restart to recalibrate.\n";return 2;}return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
