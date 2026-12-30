/* Test adapter for CourierEmu's native pcm_call.cpp. The board and ROMs
 * are unchanged; replace only the 86Box v90modem bridge with the current
 * v90_engine_peer executable over its framed G.711 pipe and real DTE PTY.
 * Run in a fresh output directory (see run.sh). No SIP or synthetic carrier. */
#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <string>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/wait.h>
#include <sys/stat.h>
#include <signal.h>
#include <poll.h>
#include "line_burst.h"
extern "C" {
#include "spandsp.h"
}

#define V90M_LAW_ULAW 0
struct v90m_callbacks_t {
    void *priv;
    void (*on_rx_data)(void *, const uint8_t *, int);
    void (*on_connected)(void *, int, int, int, const char *);
    void (*on_disconnected)(void *, const char *);
};
static v90m_callbacks_t callbacks{};
static int send_fd=-1, recv_fd=-1, pty_fd=-1;
static pid_t child=-1;
static bool connected=false, peer_alaw=false;
static CourierLineBursts line_burst;
static int64_t data_samples=0;
static std::string line, pty_path;
static bool allio(int fd, void *buf, size_t n, bool write_it) {
    uint8_t *p=static_cast<uint8_t *>(buf);
    while(n) {
        pollfd ready{fd,static_cast<short>(write_it ? POLLOUT : POLLIN),0};
        int available=poll(&ready,1,30000);
        if(available<0 && errno==EINTR) continue;
        if(available<=0) return false;
        ssize_t k=write_it?write(fd,p,n):read(fd,p,n);
        if(k<0 && errno==EINTR) continue;
        if(k<=0) return false;
        p+=k;n-=size_t(k);
    }return true;
}
static void v90m_init(bool) {
    signal(SIGPIPE,SIG_IGN);
    const char *law=getenv("COURIER_PEER_LAW");
    if(!law || !strcmp(law,"ulaw")) peer_alaw=false;
    else if(!strcmp(law,"alaw")) peer_alaw=true;
    else { std::fprintf(stderr,"COURIER_PEER_LAW must be ulaw or alaw\n"); std::exit(2); }
    if(!line_burst.parse(getenv("COURIER_PEER_BURST"))) {
        std::fprintf(stderr,"invalid COURIER_PEER_BURST (comma-separated up|down|both:after_ms:duration_ms:noise_peak)\n");
        std::exit(2);
    }
    std::fprintf(stderr,"network codec: %s\n",peer_alaw?"A-law":"mu-law");
}
static void v90m_claim(v90m_callbacks_t *v) { callbacks=*v; }
static void v90m_set_v8bis(bool) {}
static void v90m_start_call(int, const char *mode, bool calling) {
    int tx[2], rx[2]; if(pipe(tx)||pipe(rx)) std::exit(2);
    const char *path=getenv("ENGINE_PEER"); if(!path) std::exit(2);
    pty_path="./engine-pty";
    child=fork();
    if(child==0){
        dup2(tx[0],0);dup2(rx[1],1);
        for(int i:tx)close(i); for(int i:rx)close(i);
        int log=open("engine.log",O_CREAT|O_WRONLY|O_TRUNC,0600);
        if(log>=0){dup2(log,2);close(log);}
        setenv("ME_MODE",mode,1);setenv("ME_MEDIA_CLOCK","1",1);
        if(peer_alaw && calling) execl(path,path,pty_path.c_str(),"--alaw","--call",(char*)nullptr);
        else if(peer_alaw) execl(path,path,pty_path.c_str(),"--alaw",(char*)nullptr);
        else if(calling) execl(path,path,pty_path.c_str(),"--call",(char*)nullptr);
        else execl(path,path,pty_path.c_str(),(char*)nullptr);
        _exit(127);
    }
    if(child<0)std::exit(2);
    close(tx[0]);close(rx[1]);send_fd=tx[1];recv_fd=rx[0];
    for(int i=0;i<1000 && pty_fd<0;++i){pty_fd=open(pty_path.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK);if(pty_fd<0)usleep(10000);}
    if(pty_fd<0)std::exit(2);
    struct termios t{};if(tcgetattr(pty_fd,&t)==0){cfmakeraw(&t);tcsetattr(pty_fd,TCSANOW,&t);}
}
static void poll_pty() {
    uint8_t b[4096]; ssize_t n;
    while((n=read(pty_fd,b,sizeof b))>0){
        for(ssize_t i=0;i<n;){
            if(connected){callbacks.on_rx_data(callbacks.priv,b+i,int(n-i));break;}
            char c=char(b[i++]);
            if(c=='\n'){
                if(line.rfind("CONNECT ",0)==0){
                    int rate=atoi(line.c_str()+8);
                    connected=true;callbacks.on_connected(callbacks.priv,0,rate,0,line.c_str());
                }else if(line=="NO CARRIER")callbacks.on_disconnected(callbacks.priv,"NO CARRIER");
                line.clear();
            }else if(c!='\r')line+=c;
        }
    }
}
static void v90m_process_block(const int16_t *in,int16_t *out,int n,int) {
    if(n<=0 || n>4096) std::exit(2);
    uint8_t frame[4096],h[2]={uint8_t(n),uint8_t(n>>8)};
    const bool in_data=connected;
    for(int i=0;i<n;++i) {
        int16_t sample=in_data?line_burst.apply(in[i],data_samples+i,CourierLineBurst::Up):in[i];
        frame[i]=peer_alaw?linear_to_alaw(sample):linear_to_ulaw(sample);
    }
    if(!allio(send_fd,h,2,true)||!allio(send_fd,frame,size_t(n),true)||!allio(recv_fd,frame,size_t(n),false)){std::fprintf(stderr,"peer pipe stopped\n");std::exit(2);}
    for(int i=0;i<n;++i) {
        int16_t sample=peer_alaw?alaw_to_linear(frame[i]):ulaw_to_linear(frame[i]);
        out[i]=in_data?line_burst.apply(sample,data_samples+i,CourierLineBurst::Down):sample;
    }
    if(in_data)data_samples+=n;
    poll_pty();
}
static int v90m_put_space(){return connected?64:0;}
static int v90m_put_data(const uint8_t *d,int n){auto k=write(pty_fd,d,size_t(n));return k>0?int(k):0;}
static void v90m_end_call(){
    bool burst_complete=true;
    for(size_t j=0;j<line_burst.events.size();++j) {
        const auto &burst=line_burst.events[j];
        std::fprintf(stderr,"analogue burst %zu at %lld ms: up=%llu/%llu down=%llu/%llu modified/applied samples\n",
            j+1,(long long)(burst.begin/8),(unsigned long long)burst.changed[0],
            (unsigned long long)burst.applied[0],(unsigned long long)burst.changed[1],
            (unsigned long long)burst.applied[1]);
        const uint64_t expected=uint64_t(burst.end-burst.begin);
        if(burst.applied[0]!=(burst.up?expected:0)
                ||burst.applied[1]!=(burst.down?expected:0)) {
            std::fprintf(stderr,"analogue burst did not run to completion\n");
            burst_complete=false;
        }
    }
    if(send_fd>=0)close(send_fd);
    if(recv_fd>=0)close(recv_fd);
    if(pty_fd>=0)close(pty_fd);
    if(child>0){
        int status=0;pid_t w;
        do {w=waitpid(child,&status,0);} while(w<0 && errno==EINTR);
        std::fprintf(stderr,"peer exit %d\n",status);
        if(w!=child || !WIFEXITED(status) || WEXITSTATUS(status)!=0) std::exit(2);
    }
    if(!burst_complete)std::exit(2);
}
static void v90m_destroy(){}
