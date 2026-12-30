// SPDX-License-Identifier: BSD-2-Clause-Patent
// Only synthetic services. No OS device, actual firmware, UART or MMIO.
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <sys/types.h>
#include "GaokunBtPower.h"
#include "GaokunPeriphBridge.h"
#include "qbt_transport.h"
#ifdef GK3_TEST_FIFO
#include "GaokunBtLoop.h"
#endif

using Power = gaokun::bt::PowerRequest;
extern Power btPower;
void closeDuringStartup();
enum Fault { Good, NoInput, InitFail, AddFail, NodeFail, ThreadFail, RecheckFail,
    StopInput, StopMaps, StopSurvey, StopBoard, BadRev, BadPins, BadRoute, BusyEngine,
    BadRestore, BadHci, BadPower, BadUartRestore, MapFail, Unreadable };
struct Trace {
    Fault fault=Good;
    unsigned prepares=0,init=0,adds=0,nodes=0,removes=0,starts=0,drops=0,ends=0;
    unsigned offline=0,online=0,errors=0,maps=0,reads=0,routes=0,restores=0,fifo=0;
    unsigned survey=0,flags[5]{},failMap=0;
    unsigned closes=0,clockWrites=0,uartReads=0,vote=0,voteWrites=0;
    bool launched=false,active=false;
    qbt_transport_ops ops{};
    void (*worker)(void *,int)=nullptr;
    void *arg=nullptr;
} t;

volatile uint32_t qbt_transport_activity[4]{};
int qbt_transport_init(const qbt_transport_ops *ops) {
    ++t.init;
    if(t.fault==InitFail)return EIO;
    t.ops=*ops;
    return 0;
}
void qbt_transport_power_result(bool on,int error,const char *name,uint32_t baud) {
    if(on){assert(!error && name && baud==gaokun::bt::kOperBaudRate);++t.online;}
    else {assert(!name && baud==115200);++t.offline;}
    if(error){assert(error==EIO && !on);++t.errors;}
}
bool qbt_transport_active(){return t.active;}
bool qbt_transport_quiesce(){return true;}
uint32_t qbt_transport_tx_pending(){return 0;}
uint32_t qbt_transport_tx_take_for(uint32_t,uint8_t *,uint32_t){return 0;}
uint32_t qbt_transport_receive_for(uint32_t,const uint8_t *,uint32_t){return 0;}
bool qbt_transport_drained(uint32_t){return true;}
uint32_t qbt_transport_snapshot(bool *,uint32_t *,bool *){return 0;}
using wait_result_t=int;
using thread_t=void *;
constexpr int KERN_SUCCESS=0;
int kernel_thread_start(void (*fn)(void *,int),void *p,thread_t *worker) {
    ++t.starts;
    if(t.fault==ThreadFail)return 1;
    t.worker=fn;t.arg=p;*worker=&t;return 0;
}
void thread_deallocate(thread_t p){assert(p==&t);++t.drops;}
void *current_thread(){return &t;}
void thread_set_thread_name(void *,const char *){}
void thread_terminate(void *){++t.ends;}
void IOLog(const char *,...){}
uint64_t mach_absolute_time(){return 42000000;}
void absolutetime_to_nanoseconds(uint64_t n,uint64_t *out){*out=n;}

struct proc;
using caddr_t=char *;
#undef _IO
#undef _IOR
#undef makedev
#define _IO(type,n) (n)
#define _IOR(type,n,T) (n)
constexpr int eno_rdwrt=0,eno_stop=0,eno_reset=0,eno_select=0,eno_mmap=0,
    eno_strat=0,eno_getc=0,eno_putc=0,DEVFS_CHAR=0;
using Open=int(*)(dev_t,int,int,proc *);
struct cdevsw {
    Open open,close;
    int rd,wr;
    int (*ctl)(dev_t,unsigned long,caddr_t,int,proc *);
    int stop,reset;
    void *tty;
    int sel,mmap,strat,getc,putc,type;
};
int cdevsw_add(int start,cdevsw *){assert(start==-24);++t.adds;return t.fault==AddFail?-1:42;}
int cdevsw_remove(int slot,cdevsw *){assert(slot==42);++t.removes;return 0;}
int makedev(int slot,int n){assert(slot==42 && !n);return slot;}
bool devfs_make_node(int,int,int uid,int gid,int mode,const char *name){
    assert(!uid && !gid && mode==0600 && !strcmp(name,"gkbtctl"));
    ++t.nodes;return t.fault!=NodeFail;
}

struct BtTrialInputs {
#ifdef GK3_TEST_FIFO
    gaokun::bt::FirmwareTrial trial{};
#else
    struct Trial {bool inspect=false;} trial;
#endif
    bool prepare() {
        ++t.prepares;
        if(t.prepares==2 && t.fault==StopInput)closeDuringStartup();
        return t.fault!=NoInput && !(t.prepares==2 && t.fault==RecheckFail);
    }
};
namespace PB=GkPeriphBridge;
namespace gaokun {
struct ReadBus {
    uint32_t addr=0;
    bool map(uint32_t a,uint32_t){
        addr=a;
        ++t.maps;
        if(t.maps==3 && t.fault==StopMaps)closeDuringStartup();
        return t.fault!=MapFail || t.maps!=t.failMap;
    }
    unsigned read(unsigned off){
        ++t.reads;
        if(addr==PB::kGccBase) {
#ifdef GK3_TEST_FIFO
            if(off==PB::kUart2ClockCbcr[0] && !t.vote)return PB::kCbcrClkOff;
#endif
            if(off==PB::kUart2RcgCfgOff)return 0x100000;
            if(off==PB::kUart2RcgCmdOff+20)return 0x8020;
            return 0;
        }
        if(addr==PB::kBtUart2Base) {
            if(t.fault==StopSurvey && !t.closes)closeDuringStartup();
            if(off==PB::kGeniFwRevRo)return t.fault==BadRev?0x205:0x204;
            if(off==PB::kSeHwParam0)return 0x20202864;
            if(off==PB::kSeHwParam1)return 0x20204800;
            return off==0x48?0x11:0;
        }
        if(addr==0xf178000)return off==0xd004 || t.fault==BadPins?0:1;
        assert(addr==0x9c0000 && off==4);
        return 0x20050000;
    }
};
}
struct GccVoteBus : gaokun::ReadBus {
#ifdef GK3_TEST_FIFO
    unsigned read(unsigned off){assert(off==PB::kGccAppsVoteOff);return t.vote;}
    void write(unsigned off,unsigned value){
        assert(off==PB::kGccAppsVoteOff && (value==0 || value==PB::kUart2VoteBits[0]));
        ++t.voteWrites;t.vote=value;
    }
#else
    void write(unsigned,unsigned){assert(false);}
#endif
    void delayUs(unsigned){assert(false);}
};
#ifdef GK3_TEST_FIFO
// Real ProbeRoute, testFifo and survey callback with an immediate clock ACK.
// Any UART write, pin write or qbt data-path entry is a test failure.
struct BtProbeBoard {
    unsigned words[6]={0,0x100000,0,0,0,0x8020};
    bool map(){if(t.fault==StopBoard)closeDuringStartup();return true;}
    bool pllLocked(){return true;}
    unsigned pin(unsigned off){return off==0xd004?0:1;}
    void pinWrite(unsigned,unsigned){assert(false);}
    void waitPower(){assert(false);}
    void delayUs(unsigned){assert(false);}
    unsigned clock(unsigned off){assert(off<=20 && !(off%4));return words[off/4];}
    void clockWrite(unsigned off,unsigned v){
        assert(off<=16 && !(off%4));
        assert(btPower.get()==(t.fault==Unreadable?Power::Starting:Power::Stopping));
        ++t.clockWrites;
        words[off/4]=off?v:0;
    }
    ~BtProbeBoard(){
        assert(words[1]==0x100000 && !words[2] && !words[3] && !words[4]);
    }
};
struct BtLoopBus {
    gaokun::bt::ProbeRoute<BtProbeBoard> *route=nullptr;
    bool map(){return true;}
    unsigned read(unsigned){assert(t.fault==Unreadable);++t.uartReads;return UINT32_MAX;}
    void write(unsigned,unsigned){assert(false);}
    bool connect(){__builtin_trap();}
    bool disconnect(){__builtin_trap();}
    bool setRootClock(uint32_t,uint32_t &){__builtin_trap();}
    void delayUs(unsigned){assert(false);}
};
qbt *gk_runtime_attach(const qbt_platform *){__builtin_trap();}
void gk_runtime_track(qbt *){__builtin_trap();}
void gk_runtime_detach(qbt *){__builtin_trap();}
bool gk_runtime_progress(qbt *,unsigned *,bool){__builtin_trap();}
bool gk_runtime_boundary(const qbt *){__builtin_trap();}
bool gk_runtime_idle(const qbt *){__builtin_trap();}
uint64_t gk_runtime_wake_deadline(const qbt *){__builtin_trap();}
bool gk_runtime_failed(const qbt *){__builtin_trap();}
void gk_runtime_counts(const qbt *,unsigned *,unsigned *,unsigned *){__builtin_trap();}
size_t qbt_receive(qbt *,const uint8_t *,size_t){__builtin_trap();}
int qbt_transmit(qbt *,const uint8_t *,size_t){__builtin_trap();}
size_t qbt_transmit_capacity(const qbt *){__builtin_trap();}
uint64_t qbt_deadline(const qbt *){__builtin_trap();}
void qbt_step(qbt *){__builtin_trap();}
#else
struct BtProbeBoard {
    bool map(){if(t.fault==StopBoard)closeDuringStartup();return true;}
};
namespace gaokun::bt {
template<class Board> struct ProbeRoute {
    Board &board;
    bool prepare(){++t.routes;return t.fault==BadRoute;}
    bool restore(){++t.restores;return t.fault!=BadRestore;}
    bool readyPins(){return true;}
};
struct VersionReport {BtTrialInputs::Trial *trial=nullptr;};
}
struct BtLoopBus {
    gaokun::bt::ProbeRoute<BtProbeBoard> *route=nullptr;
    bool map(){return true;}
};
namespace gaokun::bt {
struct Result {bool idle,powerVerified,hciVerified,restored;const char *stage;};
Result testFifo(BtLoopBus &bus,bool external,VersionReport &v,Power *p){
    assert(bus.route && external && v.trial->inspect);
    ++t.fifo;
    if(t.fault==Good){
        TtySession tty(p->tty,true,p->baseOpens);
        assert(p->move(Power::Starting,Power::Ready));
        p->stop();
    }
    return {t.fault!=BusyEngine,t.fault!=BadPower,t.fault!=BadHci,t.fault!=BadUartRestore,"fake"};
}
}
#endif
#include "lifecycle.inc"

void closeDuringStartup(){
    assert(btPower.get()==Power::Starting && btPower.opened==1 && !t.closes);
    assert(!powerClose(0,0,0,nullptr));
    ++t.closes;
    assert(btPower.get()==Power::Stopping && !btPower.opened);
}

bool PE_parse_boot_argn(const char *key,void *out,int size){
    assert(size==sizeof(unsigned));
    const char *names[]={"gaokun-bt-power","gaokun-bt-bootstrap","gaokun-bt-live",
        "gaokun-bt-core","bt-transport-override"};
    if(!strcmp(key,"gaokun-bt-survey")){*static_cast<unsigned *>(out)=t.survey;return true;}
    for(unsigned i=0;i<5;++i)if(!strcmp(key,names[i])){
        if(t.flags[i]==UINT32_MAX)return false;
        *static_cast<unsigned *>(out)=t.flags[i];return true;
    }
    assert(false);return false;
}
namespace AS {constexpr unsigned kConflictSurvey=1;}
unsigned tick(bool desktop) {
    unsigned audioConflicts=0;
    bool &launched=t.launched;
#include "gates.inc"
    return audioConflicts;
}
void reset(Fault f=Good){
    btPower={};t={};t.fault=f;qbt_transport_activity[2]=0;
    for(auto &v:t.flags)v=1;
}
int ctl(unsigned cmd){return powerControl(0,cmd,nullptr,0,nullptr);}
void arm(Fault f){
    reset(f);tick(true);
    assert(t.ops.power && t.offline==1 && !t.starts && !t.maps && scanMilliseconds()==42);
    assert(!powerOpen(0,0,0,nullptr) && powerOpen(0,0,0,nullptr)==EBUSY);
    assert(ctl(999)==ENOTTY && ctl(11)==EBUSY);
    assert(t.ops.power(nullptr,true,false)==EBUSY);
    assert(!ctl(8) && ctl(8)==EBUSY);
    assert(t.ops.power(nullptr,false,false)==EBUSY && t.ops.power(nullptr,true,true)==EBUSY);
}
void run(Fault f,unsigned failMap=0,bool cancel=false){
    arm(f);t.failMap=failMap;
    assert(t.ops.power(nullptr,true,false)==0);
    assert(t.starts==1 && t.drops==1 && !t.ends && !t.maps);
    assert(t.ops.power(nullptr,true,false)==EBUSY);
    if(cancel)powerClose(0,0,0,nullptr);
    t.worker(t.arg,0);
    bool ok=f==Good && !cancel;
    assert(t.ends==1 && t.errors==unsigned(!ok) && t.offline==2 && t.online==unsigned(ok));
    assert(btPower.get()==(ok?Power::Off:Power::Failed));
    assert(ctl(8)==EBUSY && t.ops.power(nullptr,true,false)==EBUSY);
}
int main(){
#ifdef GK3_TEST_FIFO
    reset(InitFail);tick(true);
    assert(!btPower.tty && !btPower.streamClock && !t.adds);
    for(auto f:{AddFail,NodeFail}){
        reset(f);tick(true);
        assert(btPower.get()==Power::Failed && !t.starts);
        assert(t.offline==1 && t.removes==unsigned(f==NodeFail));
    }
    const char *where[]={"inputs","mapping","survey","board","unreadable"};
    unsigned i=0;
    for(auto f:{StopInput,StopMaps,StopSurvey,StopBoard,Unreadable}){
        run(f);
        bool control=f==Unreadable;
        assert(t.closes==unsigned(!control) && !t.vote && t.uartReads==unsigned(control));
        assert(t.voteWrites==(i>=2?2u:0u));
        assert(t.clockWrites==(control?10u:0u));
        printf("%s %-10s vote_writes=%u route_writes=%u fifo_reads=%u errors=%u\n",
               "session",where[i++],t.voteWrites,t.clockWrites,t.uartReads,t.errors);
    }
#else
    for(unsigned mask=0;mask<1024;++mask){
        for(unsigned survey: {0u,1u,2u,3u,UINT32_MAX}){
            reset();t.survey=survey;
            unsigned choices[]={UINT32_MAX,0,1,2};
            for(unsigned i=0;i<5;++i)t.flags[i]=choices[(mask>>(i*2))&3u];
            bool admit=mask==0x2aa && !survey;
            assert(tick(false)==unsigned(admit || survey==1 || survey==2));
            assert(!t.prepares);tick(true);tick(true);
            assert(t.prepares==unsigned(admit) && t.nodes==unsigned(admit) && !t.starts && !t.maps);
        }
    }
    puts("PASS 5120 runtime gates, audio conflicts and one desktop publication");
    reset(NoInput);tick(true);assert(!t.init && !t.adds && !t.offline);
    reset(InitFail);tick(true);assert(t.init && !btPower.tty && !t.adds && !t.offline);
    for(auto f:{AddFail,NodeFail}){
        reset(f);tick(true);
        assert(t.adds==1 && t.nodes==unsigned(f==NodeFail) && t.removes==t.nodes);
        assert(t.offline==1 && btPower.get()==Power::Failed && ctl(8)==EBUSY && !t.starts);
    }
    arm(ThreadFail);assert(t.ops.power(nullptr,true,false)==EIO);
    assert(!t.drops && !t.worker && !t.errors && btPower.get()==Power::Failed);
    arm(Good);++qbt_transport_activity[2];assert(t.ops.power(nullptr,true,false)==EBUSY && !t.starts);
    run(Good,0,true);assert(t.prepares==1 && !t.maps);
    run(RecheckFail);assert(!t.maps);
    run(StopInput);assert(!t.maps);
    run(StopMaps);assert(t.maps==3 && !t.reads);
    run(StopSurvey);assert(t.maps==3 && !t.routes);
    run(StopBoard);assert(!t.routes);
    for(unsigned n=1;n<=5;++n){run(MapFail,n);assert(t.maps==n && !t.routes);}
    run(BadRev);assert(!t.routes);
    run(BadPins);assert(!t.routes);
    run(BadRoute);assert(!t.fifo && t.restores==1);
    run(BusyEngine);assert(t.fifo==1 && !t.restores);
    for(auto f:{BadRestore,BadHci,BadPower,BadUartRestore,Good}){
        run(f);assert(t.routes==1 && t.fifo==1 && t.restores==1);
    }
    puts("PASS publication, power, cancellation, worker, survey and cleanup lifecycle");
#endif
}
