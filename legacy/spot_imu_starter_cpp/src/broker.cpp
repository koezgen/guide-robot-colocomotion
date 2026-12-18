#include "imu/core.hpp"
#include "imu/io.hpp"
#include <csignal>
#include <iostream>
#include <sstream>
namespace {volatile std::sig_atomic_t running=1;void stop(int){running=0;}}
int main(int argc,char**argv){try{
    // stdin consumes 11-column receiver CSV, not a saved CSV with pc_read_s.
    std::string port="stdin",log="broker.csv";unsigned baud=230400;
    for(int i=1;i<argc;++i){std::string a=argv[i];
        if(a=="--port"&&i+1<argc)port=argv[++i];
        else if(a=="--baud"&&i+1<argc)baud=unsigned(std::stoul(argv[++i]));
        else if(a=="--log"&&i+1<argc)log=argv[++i];
        else throw std::invalid_argument("usage: imu_broker --port COM5|stdin --baud 206400 --log broker.csv");}
    [[maybe_unused]] imu::io::Network network;imu::io::Channel matlab(7101),controller(7102);
    imu::io::AsyncLog logger(log);double start=imu::io::seconds();
    logger.write("broker_us,seq,sample_us,rx_us,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,temp_raw,rx_queue_drops\n");
    std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
    std::cerr<<"MATLAB 127.0.0.1:7101; controller 127.0.0.1:7102; baud="<<baud<<"\n";
    uint64_t valid=0,bad=0;
    auto publish=[&](std::string line){
        if(!line.empty()&&line.back()=='\r')line.pop_back();
        auto us=uint64_t((imu::io::seconds()-start)*1e6);
        if(line.rfind("#",0)==0){matlab.publish(line+"\n");controller.publish(line+"\n");logger.write(line+"\n");return;}
        if(!imu::parse_csv(line)){++bad;return;}++valid;
        matlab.publish(line+"\n");controller.publish("IMU1,"+std::to_string(us)+","+line+"\n");
        logger.write(std::to_string(us)+","+line+"\n");
    };
    if(port=="stdin"){
        std::string line;while(running&&std::getline(std::cin,line))publish(line);
        // Allow the small final replay batch to be delivered; no robot actuation.
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
    }else{
#ifdef _WIN32
        imu::io::Serial serial(port,baud);std::string pending;bool discard=false;char buf[4096];
        while(running){int n=serial.read(buf,sizeof buf);for(int j=0;j<n;++j){char c=buf[j];
            if(c=='\n'){if(!discard)publish(pending);pending.clear();discard=false;}
            else if(!discard){pending+=c;if(pending.size()>4096){pending.clear();discard=true;++bad;}}}}
#else
        throw std::runtime_error("COM backend is Windows-native; use --port stdin for Linux replay");
#endif
    }
    std::cerr<<"valid="<<valid<<" rejected="<<bad<<"\n";
    if(!logger.healthy())throw std::runtime_error("log failed");
    return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
