// SPDX-License-Identifier: GPL-2.0-only
// Host-only. All pin, clock, UART and TTY operations end in this file.
#include "GaokunBtPower.h"
#include "GaokunBtProbe.h"
#include "GaokunBtLoop.h"
#include <cstdio>
#include <cstdlib>
using namespace gaokun::bt;

static unsigned failures,checks;
#define EXPECT(x) do { ++checks; if(!(x)){ ++failures; std::printf("FAIL line %d %s\n",__LINE__,#x); } } while(0)

struct Board {
    uint32_t clocks[6]={0,0x100000,0,0,0,0x8020};
    uint32_t pins[6]={1,1,1,1,1,0};
    unsigned cw=0,pw=0,waits=0,high=0,dirty=0,extra=0;
    unsigned fail=0;
    bool lock=true,cleaning=false,stuck=false,dropLock=false;
    static unsigned index(unsigned off) {
        // Relative to GPIO120. Any access to SW_CTRL, WLAN_EN, PCIe, etc. is fatal.
        switch(off) {
        case 0x1000:return 0;case 0x2000:return 1;case 0x3000:return 2;
        case 0x4000:return 3;case 0xd000:return 4;case 0xd004:return 5;
        default:std::abort();
        }
    }
    uint32_t pin(unsigned off) const {return pins[index(off)];}
    void pinWrite(unsigned off,uint32_t v) {
        const unsigned i=index(off);
        if(cleaning && !(dirty & (1u<<i)))++extra;
        if(!cleaning)dirty|=1u<<i;
        if(i==5 && v)++high;
        ++pw;
        if(pw==fail || (stuck && i==5 && !v))return;
        pins[i]=v;
    }
    uint32_t clock(unsigned off) const {
        if(off>20 || off%4)std::abort();
        return clocks[off/4];
    }
    void clockWrite(unsigned off,uint32_t v) {
        if(off>16 || off%4)std::abort();
        ++cw;
        clocks[off/4]=off?v:0;
    }
    bool pllLocked() const {return lock;}
    void delayUs(unsigned) {}
    void waitPower() {++waits;if(dropLock)lock=false;}
};
using Route=ProbeRoute<Board>;
static void invalid() {
    for(unsigned i=0;i<13;++i) {
        Board b;
        if(i<6)b.pins[i]=UINT32_MAX;
        else if(i<12)b.clocks[i-6]=UINT32_MAX;
        else b.lock=false;
        Route r{b};
        EXPECT(r.prepare()!=nullptr);
        EXPECT(r.disconnect() && r.restore() && !b.pw && !b.cw && !b.waits);
    }
    Board unprepared;
    Route u{unprepared};
    EXPECT(!u.connect() && !unprepared.pw);
    for(unsigned i=0;i<6;++i) {
        Board b;
        Route r{b};
        EXPECT(!r.prepare());
        const auto saved=b.clocks[i];
        b.clocks[i]=UINT32_MAX;
        EXPECT(!r.connect() && !b.pw && !b.waits);
        b.clocks[i]=saved;
        EXPECT(r.disconnect() && r.restore());
    }
}
static void partial() {
    // Drop BT_EN cfg, each mux, then BT_EN assertion, or lose lock at settlement.
    for(unsigned n=2;n<=8;++n) {
        Board b;
        b.fail=n==8?0:n;
        b.dropLock=n==8;
        Route r{b};
        EXPECT(!r.prepare());
        EXPECT(!r.connect());
        EXPECT(b.high==unsigned(n>=7) && b.waits==unsigned(n>=7));
        b.lock=true;
        const unsigned clocks=b.cw;
        EXPECT(!r.fastClock() && b.cw==clocks);
        b.cleaning=true;
        EXPECT(r.disconnect() && r.readyPins());
        EXPECT(!b.extra);
        const unsigned writes=b.pw;
        EXPECT(r.disconnect() && b.pw==writes);
        EXPECT(r.restore() && b.clock(4)==0x100000);
    }
    Board b;
    Route r{b};
    EXPECT(!r.prepare() && r.connect() && r.fastClock());
    b.stuck=true;
    b.cleaning=true;
    unsigned count=b.pw;
    EXPECT(!r.disconnect() && b.pw==count+2 && b.pins[5]==2);
    b.stuck=false;
    EXPECT(r.disconnect() && r.readyPins() && r.restore());
    count=b.cw;
    EXPECT(r.restore() && b.cw==count);
    count=b.pw;
    EXPECT(!r.connect() && b.pw==count);
}

static void shutdown() {
    // A lost first low write must not leave BT_EN high after clock release.
    // Only retry a known high output still configured by this route.
    for(unsigned fault=0;fault<3;++fault) {
        Board b;
        Route r{b};
        EXPECT(!r.prepare() && r.connect() && r.fastClock());
        b.cleaning=true;
        const unsigned before=b.pw;
        b.fail=before+1;
        if(fault==1)b.pins[5]=UINT32_MAX;
        if(fault==2)b.pins[4]=UINT32_MAX;
        const bool off=r.disconnect();
        std::printf("shutdown fault=%u off=%u BT_EN=%08x writes=%u\n",
                    fault,unsigned(off),b.pins[5],b.pw-before);
        if(!fault) {
            EXPECT(off && r.readyPins() && !b.pins[5] && b.pw==before+7);
            const unsigned after=b.pw;
            EXPECT(r.disconnect() && b.pw==after);
        } else {
            EXPECT(!off && b.pw==before+1 && r.touched);
        }
        EXPECT(!b.extra && b.high==1 && r.restore() && b.clock(4)==0x100000);
        if(!fault) {
            // Reuse the same simulated pins and root after the retry.
            // This exercises the route, not a second arm in one boot.
            b.cleaning=false;
            b.dirty=0;
            EXPECT(!r.prepare() && r.connect() && r.fastClock());
            b.cleaning=true;
            const unsigned second=b.pw;
            EXPECT(r.disconnect() && b.pw==second+6 && r.readyPins());
            EXPECT(r.restore() && b.clock(4)==0x100000 && !r.touched && !r.powered);
            EXPECT(b.high==2 && b.waits==2 && !b.extra);
        }
    }
}

static unsigned calls,gen;
static bool active;
static uint64_t ticks(){++calls;return 1;}
static TtyLink callbacks(){
    return {
        [](bool){++calls;},[](){++calls;return active;},[](){++calls;return gen;},
        [](){++calls;return 0u;},
        [](unsigned,uint8_t *,unsigned){++calls;return 0u;},
        [](unsigned,const uint8_t *,unsigned n){++calls;return n;},
        [](unsigned){++calls;return true;},
        [](bool *a,unsigned *d,bool *s){++calls;*a=active;*d=gen;*s=false;return gen;}
    };
}
struct Port {
    unsigned writes=0,rates=0;
    bool writeBytes(const uint8_t *,size_t){++writes;return true;}
    bool changeRate(const uint8_t *,size_t,void (*)(unsigned)){++rates;return true;}
};
static void power() {
    for(unsigned n=0;n<10;++n) {
        auto link=callbacks();
        PowerRequest p;
        p.tty=&link;p.streamClock=ticks;
        switch(n){
        case 0:p.tty=nullptr;break;
        case 1:p.streamClock=nullptr;break;
        case 2:link.online=nullptr;break;
        case 3:link.pending=nullptr;break;
        case 4:link.take=nullptr;break;
        case 5:link.receive=nullptr;break;
        case 6:link.drained=nullptr;break;
        case 7:link.snapshot=nullptr;break;
        case 8:link.opens=nullptr;break;
        case 9:link.active=nullptr;break;
        }
        calls=0;
        EXPECT(!p.arm() && !p.begin(false) && !calls);
    }
    for(unsigned n=0;n<5;++n) {
        auto link=callbacks();
        PowerRequest p;
        p.tty=&link;p.streamClock=ticks;
        gen=n==0?UINT32_MAX:42;active=n==1;
        EXPECT(p.claim() && !p.claim());
        if(n<2){EXPECT(!p.arm() && !p.begin(false));continue;}
        EXPECT(p.arm() && !p.begin(true));
        if(n==2)++gen;
        if(n==3)link.online=nullptr;
        if(n<4){EXPECT(!p.begin(false));continue;}
        EXPECT(p.begin(false));
        Port port;
        StartingPort<Port> linkPort{port,p};
        uint8_t byte=0;
        EXPECT(linkPort.writeBytes(&byte,1));
        p.close();
        EXPECT(!linkPort.writeBytes(&byte,1) && !linkPort.changeRate(&byte,1,nullptr));
        EXPECT(port.writes==1 && !port.rates && p.get()==PowerRequest::Stopping);
    }
}
// Exercise the actual external testFifo path, including GENI init/stop,
// cancellation and restore. Fail before RX or H4 can be started.
namespace replay {
using namespace gaokun::bt::geni_uart;
struct SessionBus {
    Route &route;
    bool drift;
    unsigned connects=0,disconnects=0;
    uint32_t regs[1024]{};
    uint32_t read(unsigned off) const {
        if(off%4 || off>=sizeof(regs))std::abort();
        return regs[off/4];
    }
    void write(unsigned off,uint32_t v){
        if(off%4 || off>=sizeof(regs) || off==kSCmd0 || off==kMCmd0 || off==kTxFifo0)
            std::abort();
        regs[off/4]=v;
    }
    void delayUs(unsigned){}
    bool setRootClock(uint32_t baud,uint32_t &hz){
        hz=7372800;
        return baud==115200;
    }
    bool connect(){
        ++connects;
        EXPECT(!read(kLoopback) && read(kSerMClkCfg)==0x41 && read(kSerSClkCfg)==0x41);
        return route.connect();
    }
    bool disconnect(){
        ++disconnects;
        auto &b=route.hw;
        EXPECT(b.pw==4 && !(b.dirty & (1u<<3)));
        b.cleaning=true;
        // Synthetic loss of the disconnected profile on a never-attempted mux.
        if(drift)b.pins[3]=UINT32_MAX;
        return route.disconnect();
    }
};
static void run(bool drift){
    Board b;
    b.fail=4; // BT_EN low + config, first mux, then drop the second mux write.
    Route route{b};
    SessionBus bus{route,drift};
    bus.regs[kFwRevRo/4]=0x204;
    bus.regs[kSeHwParam0/4]=0x20202864;
    bus.regs[kSeHwParam1/4]=0x20204800;
    bus.regs[kSerMClkCfg/4]=0x11;
    auto link=callbacks();
    gen=7;active=false;
    PowerRequest p;
    p.tty=&link;p.streamClock=ticks;
    EXPECT(p.claim() && p.arm() && p.begin(false));
    EXPECT(!route.prepare());
    FirmwareTrial trial{};
    trial.inspect=true;
    VersionReport report{};
    report.trial=&trial;
    const auto res=testFifo(bus,true,report,&p);
    EXPECT(bus.connects==1 && bus.disconnects==1);
    EXPECT(res.idle && res.restored && bus.read(kSerMClkCfg)==0x11 && !bus.read(kSerSClkCfg));
    EXPECT(!b.high && !b.waits && !report.sent && !res.hciVerified && !res.powerVerified);
    EXPECT(p.get()==PowerRequest::Stopping && !p.begin(false));
    EXPECT(res.idle && route.restore() && b.clock(4)==0x100000);
    EXPECT(!b.extra);
    EXPECT(!strcmp(res.stage,drift?"disable":"enable"));
    EXPECT(b.pins[3]==(drift?UINT32_MAX:1u));
    // A fresh route represents a subsequent preflight, never a worker restart.
    Route next{b};
    const unsigned before=b.cw+b.pw;
    const char *why=next.prepare();
    const unsigned writes=b.cw+b.pw-before;
    EXPECT(drift?(why && !strcmp(why,"pins") && !writes):(!why && writes==5));
    EXPECT(next.restore());
    std::printf("fifo drift=%u stage=%s extra=%u mux4=%08x retry=%s retry_writes=%u\n",
                unsigned(drift),res.stage,b.extra,b.pins[3],why?why:"prepared",writes);
}
}
int main(){
    invalid();partial();shutdown();power();
    replay::run(false);
    replay::run(true);
    std::printf("checks=%u failures=%u\n",checks,failures);
    return failures?1:0;
}
