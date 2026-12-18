#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace imu::io {
using Clock=std::chrono::steady_clock;
inline double seconds(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
#ifdef _WIN32
using Socket=SOCKET;constexpr Socket invalid=INVALID_SOCKET;
inline void close_socket(Socket s){if(s!=invalid)closesocket(s);}
inline bool would_block(){int e=WSAGetLastError();return e==WSAEWOULDBLOCK;}
struct Network{Network(){WSADATA w{};if(WSAStartup(MAKEWORD(2,2),&w))throw std::runtime_error("WSAStartup");}~Network(){WSACleanup();}};
inline void nonblocking(Socket s){u_long one=1;if(ioctlsocket(s,FIONBIO,&one))throw std::runtime_error("ioctlsocket");}
#else
using Socket=int;constexpr Socket invalid=-1;
inline void close_socket(Socket s){if(s!=invalid)::close(s);}
inline bool would_block(){return errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR;}
struct Network{};
inline void nonblocking(Socket s){int flags=fcntl(s,F_GETFL,0);if(flags<0||fcntl(s,F_SETFL,flags|O_NONBLOCK)<0)throw std::runtime_error("fcntl");}
#endif
struct Handle{
    Socket s=invalid;explicit Handle(Socket v=invalid):s(v){}~Handle(){close_socket(s);}
    Handle(const Handle&)=delete;Handle&operator=(const Handle&)=delete;
    void reset(Socket v=invalid){close_socket(s);s=v;}
};
inline bool wait(Socket s,bool writing,int ms){
    fd_set set;FD_ZERO(&set);FD_SET(s,&set);timeval tv{ms/1000,(ms%1000)*1000};
    int r=select(int(s+1),writing?nullptr:&set,writing?&set:nullptr,nullptr,&tv);
    if(r<0)throw std::runtime_error("socket select failed");
    return r>0;
}
inline sockaddr_in address(const std::string& ip,uint16_t port){sockaddr_in a{};a.sin_family=AF_INET;a.sin_port=htons(port);
    if(inet_pton(AF_INET,ip.c_str(),&a.sin_addr)!=1)throw std::invalid_argument("numeric IPv4 required");
    return a;}
inline void nodelay(Socket s){int yes=1;setsockopt(s,IPPROTO_TCP,TCP_NODELAY,reinterpret_cast<const char*>(&yes),sizeof yes);}
inline Socket listen_local(uint16_t port){
    Socket s=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);if(s==invalid)throw std::runtime_error("socket");
    auto a=address("127.0.0.1",port);
    if(bind(s,reinterpret_cast<sockaddr*>(&a),sizeof a)||listen(s,2)){close_socket(s);throw std::runtime_error("bind/listen port "+std::to_string(port));}
    try{nonblocking(s);}catch(...){close_socket(s);throw;}return s;
}
inline Socket connect_to(const std::string&ip,uint16_t port){
    Socket s=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);if(s==invalid)throw std::runtime_error("socket");auto a=address(ip,port);
    if(connect(s,reinterpret_cast<sockaddr*>(&a),sizeof a)){close_socket(s);throw std::runtime_error("connect: start broker first");}
    nodelay(s);try{nonblocking(s);}catch(...){close_socket(s);throw;}return s;
}
inline bool send_until(Socket s,const std::string&line,double deadline){
    size_t off=0;while(off<line.size()){
        if(seconds()>deadline)return false;
#ifdef _WIN32
        int n=send(s,line.data()+off,int(line.size()-off),0);
#else
        int n=int(send(s,line.data()+off,line.size()-off,MSG_NOSIGNAL));
#endif
        if(n>0)off+=size_t(n);else if(n<0&&would_block()){if(!wait(s,true,5))continue;}else return false;
    }return true;
}
// One subscriber per channel; independent worker and bounded queue. Queue
// overflow disconnects that subscriber, never blocks the serial thread.
class Channel {
    Handle listener_;std::thread worker_;std::mutex mutex_;std::deque<std::string> queue_;
    bool quit_=false,overrun_=false;std::atomic<bool> failed_{false};
    void run()noexcept{try{
        Handle client;
        for(;;){
            std::deque<std::string> batch;bool overrun;
            {std::lock_guard<std::mutex> lock(mutex_);if(quit_)break;batch.swap(queue_);overrun=overrun_;overrun_=false;}
            if(overrun){client.reset();batch.clear();}
            if(client.s==invalid){Socket s=accept(listener_.s,nullptr,nullptr);if(s!=invalid){client.reset(s);nonblocking(s);nodelay(s);batch.clear();}}
            if(client.s!=invalid)for(const auto&line:batch)if(!send_until(client.s,line,seconds()+.05)){client.reset();break;}
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }catch(...){failed_=true;}}
public:
    explicit Channel(uint16_t port):listener_(listen_local(port)){worker_=std::thread([this]{run();});}
    ~Channel(){{std::lock_guard<std::mutex> l(mutex_);quit_=true;}worker_.join();}
    void publish(std::string line){if(failed_)throw std::runtime_error("channel worker failed");std::lock_guard<std::mutex>l(mutex_);
        if(queue_.size()>=64){queue_.clear();overrun_=true;}queue_.push_back(std::move(line));}
};
// Overflow/error aborts the run explicitly: never claim a lossless log after loss.
// File writes are off the acquisition/control path. Destruction drains the queue.
class AsyncLog {
    std::ofstream file_;std::thread worker_;std::mutex mutex_;std::condition_variable cv_;
    std::deque<std::string>queue_;bool quit_=false;std::atomic<bool>failed_{false};
    void run()noexcept{try{for(;;){std::deque<std::string>batch;
        {std::unique_lock<std::mutex>l(mutex_);cv_.wait(l,[this]{return quit_||!queue_.empty();});
            batch.swap(queue_);if(batch.empty()&&quit_)break;}
        for(const auto&s:batch)file_<<s;
        file_.flush();if(!file_) {failed_=true;return;}
    }}catch(...){failed_=true;}}
public:
    explicit AsyncLog(const std::string&path){
        // Intended for one session owner. No concurrent writers to one path.
        if(std::filesystem::exists(path))throw std::runtime_error("log already exists; choose a new --log path: "+path);
        file_.open(path,std::ios::binary|std::ios::trunc);
        if(!file_)throw std::runtime_error("cannot open log "+path);
        worker_=std::thread([this]{run();});}
    ~AsyncLog(){{std::lock_guard<std::mutex>l(mutex_);quit_=true;}cv_.notify_one();worker_.join();}
    void write(std::string s){if(failed_)throw std::runtime_error("log disk write failed");
        {std::lock_guard<std::mutex>l(mutex_);if(queue_.size()>=8192)throw std::runtime_error("log overflow; run aborted");queue_.push_back(std::move(s));}cv_.notify_one();}
    bool healthy()const{return !failed_;}
};

#ifdef _WIN32
class Serial {
    HANDLE h_=INVALID_HANDLE_VALUE;
public:
    Serial(const std::string&port,unsigned baud){
        std::string name="\\\\.\\"+port;
        h_=CreateFileA(name.c_str(),GENERIC_READ|GENERIC_WRITE,0,nullptr,OPEN_EXISTING,0,nullptr);
        if(h_==INVALID_HANDLE_VALUE)throw std::runtime_error("cannot open COM port (close Serial Monitor/MATLAB)");
        DCB d{};d.DCBlength=sizeof d;
        auto fail=[this](){CloseHandle(h_);h_=INVALID_HANDLE_VALUE;throw std::runtime_error("serial settings rejected");};
        if(!GetCommState(h_,&d))fail();
        d.BaudRate=baud;d.ByteSize=8;d.Parity=NOPARITY;d.StopBits=ONESTOPBIT;
        d.fBinary=TRUE;d.fParity=FALSE;d.fOutxCtsFlow=FALSE;d.fOutxDsrFlow=FALSE;
        d.fDtrControl=DTR_CONTROL_DISABLE;d.fDsrSensitivity=FALSE;d.fOutX=FALSE;d.fInX=FALSE;
        d.fRtsControl=RTS_CONTROL_DISABLE;d.fAbortOnError=FALSE;
        if(!SetCommState(h_,&d))fail();
        COMMTIMEOUTS t{};t.ReadIntervalTimeout=MAXDWORD;t.ReadTotalTimeoutConstant=2;
        if(!SetCommTimeouts(h_,&t))fail();
        PurgeComm(h_,PURGE_RXCLEAR); // startup only; never purge during acquisition
    }
    ~Serial(){if(h_!=INVALID_HANDLE_VALUE)CloseHandle(h_);}
    int read(char*buf,int cap){DWORD n=0;if(!ReadFile(h_,buf,DWORD(cap),&n,nullptr))throw std::runtime_error("serial read failed");return int(n);}
};
#endif
} // namespace imu::io
