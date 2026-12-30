// SPDX-License-Identifier: GPL-2.0-only
// No firmware, system calls, host devices, physical registers or real threads.
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <type_traits>
#include <vector>
#include "qbt_transport.h"
#include "GaokunGeniUart.h"
#include "GaokunBtPower.h"
using namespace gaokun::bt;
using namespace gaokun::bt::geni_uart;
extern "C" {
void bridge_setup();
void bridge_power(void (*)(const char *),bool);
void bridge_open();
void bridge_close();
void bridge_write(uint8_t *,unsigned);
unsigned bridge_read(uint8_t *,unsigned);
}

// A C linker alone would also accept a mismatched prototype.
static_assert(std::is_same_v<decltype(qbt_transport_init),int(const qbt_transport_ops *)>);
static_assert(std::is_same_v<decltype(&qbt_transport_tx_take_for),decltype(TtyLink::take)>);
static_assert(std::is_same_v<decltype(&qbt_transport_receive_for),decltype(TtyLink::receive)>);
static_assert(std::is_same_v<decltype(qbt_step),void(qbt *)>);
static_assert(std::is_same_v<decltype(qbt_transmit),int(qbt *,const uint8_t *,size_t)>);

using BtPower=PowerRequest;
static BtPower btPower;
static uint64_t ms;
static uint64_t scanMilliseconds(){return ms;}
static bool runBtResident();
struct BtTrialInputs {bool prepare(){return true;}};
static int publishBtPower(){return 0;}
static void IOLog(const char *,...){}
using wait_result_t=int;
using thread_t=void *;
constexpr int KERN_SUCCESS=0;
static void (*worker)(void *,int);
static int kernel_thread_start(decltype(worker) fn,void *arg,thread_t *thread) {
    assert(!worker && arg==&btPower);
    worker=fn;*thread=arg;
    return KERN_SUCCESS;
}
static void thread_deallocate(thread_t t){assert(t==&btPower);}
static thread_t current_thread(){return &btPower;}
static void thread_set_thread_name(thread_t,const char *){}
static void thread_terminate(thread_t t){assert(t==&btPower);}
#include "bridge.inc"

static Bus bus;
enum Scenario {Drained,Unread,RxHandoff,Wrap,ClockBack,Repeated,ShortPair,TwoIdles,Silent};
static Scenario scenario;
static std::vector<uint8_t> command{1,3,12,0},reply{4,14,4,1,3,12,0};

// Model preemption after sameClient samples the last generation, before
// deliver commits the event. Leave both real FIFO callbacks in place.
static unsigned switchReader() {
    const unsigned observed=ttyOpens();
    if(!bus.pops || !bus.rx.empty())return observed;
    ttyLink.opens=ttyOpens;
    assert(observed==1 && ms==2);
    bridge_close();
    assert(ttyLink.drained(observed));
    bridge_open();
    assert(ttyOpens()==2);
    return observed;
}
static void pollClient(unsigned delay) {
    ++ms;
    assert(delay==1 && btPower.get()==BtPower::Ready && ms<=(scenario==Drained?6u:3u));
    if(ms==1 || ms==4) {
        bridge_open();
        assert(ttyLink.opens()==(ms==1?1u:2u));
        bridge_write(command.data(),unsigned(command.size()));
        uint8_t byte=0;
        const unsigned stale=ttyLink.opens()-1;
        assert(!ttyLink.take(stale,&byte,1) && !ttyLink.receive(stale,&byte,1));
        assert(ttyLink.pending()==command.size());
    } else if(ms==2 || ms==5) {
        assert(bus.tx==command && !ttyLink.pending());
        bus.tx.clear();
        bus.rx=reply;
        if(scenario==RxHandoff)ttyLink.opens=switchReader;
    } else {
        assert(bus.rx.empty());
        std::vector<uint8_t> got(reply.size());
        if(scenario==RxHandoff) {
            assert(ttyLink.opens==ttyOpens && ttyOpens()==2 && ttyLink.active());
            const unsigned received=bridge_read(got.data(),unsigned(got.size()));
            if(received)std::fprintf(stderr,"generation 2 received %u bytes (previous reply match=%u)\n",
                received,unsigned(received==reply.size() && got==reply));
            assert(!received);
            assert(!btPower.metrics.events);
            bridge_close();
            assert(ttyLink.drained(2));
            return;
        }
        assert(bridge_read(got.data(),2)==2);
        if(scenario==Unread) {
            assert(got[0]==reply[0] && got[1]==reply[1]);
            bridge_close();
            assert(!ttyLink.drained(1));
            return;
        }
        assert(bridge_read(got.data()+2,unsigned(got.size()-2))==got.size()-2);
        assert(got==reply);
        bridge_close();
        assert(ttyLink.drained(ttyLink.opens()));
        if(ms==6)assert(qbt_transport_quiesce());
    }
}
// The original Bus collects a single transaction. Keep a separate trace
// across transfers, including multiple control writes within one poll.
struct WireBus : Bus {
    std::vector<uint8_t> wire;
    unsigned polls=0;
    uint32_t read(unsigned off) {
        if(off==kRxFifoStatus)++polls;
        return Bus::read(off);
    }
    void write(unsigned off,uint32_t value) {
        if(off==kMCmd0)tx.clear();
        const size_t before=tx.size();
        Bus::write(off,value);
        if(off==kTxFifo0)wire.insert(wire.end(),tx.begin()+before,tx.end());
    }
};

struct WakeReplay {
    using Bytes=std::vector<uint8_t>;
    static inline WakeReplay *current;
    static constexpr unsigned start=2050;
    WireBus uart;
    Bytes seed{3,1,0,1,0x50},first{3,1,0,1,0xa1},second{3,1,0,1,0xb2},want;
    unsigned elapsed=0,quietPolls=0,echoes=0;
    uint64_t origin=0;
    void submit(Bytes &frame) {
        bridge_write(frame.data(),unsigned(frame.size()));
        assert(ttyLink.pending()==frame.size());
    }
    void expect(const Bytes &frame) {
        want.insert(want.end(),frame.begin(),frame.end());
    }
    void echo(const Bytes &frame) {
        Bytes got(frame.size()+1);
        assert(bridge_read(got.data(),unsigned(got.size()))==frame.size());
        got.pop_back();
        assert(got==frame && !bridge_read(got.data(),1));
        ++echoes;
    }
    void poll(unsigned delay) {
        ++elapsed;
        assert(delay==1 && btPower.get()==BtPower::Ready && elapsed<=start+4100);
        ms=origin+elapsed;
        if(scenario==ClockBack)ms=uint32_t(ms); // invalid truncated clock must fail closed
        if(elapsed==1){bridge_open();submit(seed);expect(seed);}
        if(elapsed<start)return;
        const unsigned t=elapsed-start;
        if(!t)want.push_back(kIbsSleepInd);
        if(uart.wire!=want || !uart.rx.empty() || ttyLink.pending())
            std::fprintf(stderr,"t=%u wire=%zu want=%zu RX=%zu TTY=%u\n",
                         t,uart.wire.size(),want.size(),uart.rx.size(),ttyLink.pending());
        assert(uart.wire==want && uart.rx.empty() && !ttyLink.pending());
        if(!t){submit(first);want.push_back(kIbsWakeInd);}
        if(scenario==ClockBack)return;
        if(scenario==Silent) {
            if(t==1)quietPolls=uart.polls;
            if(t==100)assert(uart.polls-quietPolls==99);
            if(t && t%100==0 && t<1000)want.push_back(kIbsWakeInd);
            return;
        }
        if(scenario==Repeated && (t==1 || t==50 || t==100)) {
            const unsigned count=t==1?17:t==50?33:65;
            uart.rx.assign(count,kIbsWakeInd);
            want.insert(want.end(),count,kIbsWakeAck);
        }
        const unsigned at=scenario==Wrap?101:scenario==Repeated?100:2;
        if(scenario==Wrap && t==50)assert(ms==(1ULL<<32));
        if(t==100 && at>100)want.push_back(kIbsWakeInd);
        if(t==at) {
            uart.rx.insert(uart.rx.end(),{kIbsWakeAck,kIbsWakeAck});
            uart.rx.insert(uart.rx.end(),first.begin(),first.end());
            expect(first);
        }
        if(t==at+1)echo(first);
        if(scenario==TwoIdles && t==at+2000)want.push_back(kIbsSleepInd);
        if(scenario==TwoIdles && t==2050){submit(second);want.push_back(kIbsWakeInd);}
        const unsigned last=scenario==TwoIdles?2052:scenario==ShortPair?4:at;
        if(last!=at && t==last) {
            if(scenario==ShortPair)submit(second);
            else uart.rx.push_back(kIbsWakeAck);
            uart.rx.insert(uart.rx.end(),second.begin(),second.end());
            expect(second);
        }
        if(last!=at && t==last+1)echo(second);
        if(t==last+2000)want.push_back(kIbsSleepInd);
        if(t==last+2002) {
            bridge_close();
            assert(ttyLink.drained(1) && qbt_transport_quiesce());
        }
    }
    bool run() {
        current=this;
        if(scenario==Wrap || scenario==ClockBack)origin=(1ULL<<32)-start-50;
        ms=origin;
        uart.hz=kOperBaudRate*kUartOversample;
        GeniUart2Transport<WireBus> port(uart);
        assert(!port.initFifo(kOperBaudRate,false));
        const auto result=holdPower(btPower,port,LocalInfo{},[](unsigned n){current->poll(n);});
        const bool ok=scenario!=Silent && scenario!=ClockBack;
        assert(!strcmp(result,ok?"power-ok":scenario==Silent?"core-tx":"core-clock"));
        assert(uart.wire==want && uart.rx.empty() && btPower.metrics.events==5*echoes);
        if(ok) {
            const unsigned waves=scenario==TwoIdles?2:1;
            assert(echoes==(scenario==ShortPair?2:waves));
            assert(btPower.metrics.wake==waves && btPower.metrics.sleep==waves+1);
            assert(btPower.metrics.ack==(scenario==Repeated?115u:0u));
        } else {
            assert(!echoes && elapsed==start+(scenario==Silent?1000:50));
            bridge_close();
        }
        assert(port.stopFifo());
        std::printf("result=%s pauses=%u tx=%zu echoes=%u peer_acks=%u\n",
                    result,elapsed,uart.wire.size(),echoes,btPower.metrics.ack);
        return ok;
    }
};

static bool runBtResident() {
    if(scenario>=Wrap)return WakeReplay{}.run();
    // Start at the same handoff as testFifo after its linkReady check.
    bus.hz=kOperBaudRate*kUartOversample;
    GeniUart2Transport<Bus> port(bus);
    assert(!port.initFifo(kOperBaudRate,false));
    const char *result=holdPower(btPower,port,LocalInfo{},pollClient);
    assert(!strcmp(result,scenario==Drained?"power-ok":"core-undrained"));
    assert(port.stopFifo());
    return scenario==Drained;
}
int main(int argc,char **argv) {
    assert(argc==2);
    if(!strcmp(argv[1],"unread"))scenario=Unread;
    else if(!strcmp(argv[1],"rx-handoff"))scenario=RxHandoff;
    else if(!strcmp(argv[1],"wrap"))scenario=Wrap;
    else if(!strcmp(argv[1],"clock-back"))scenario=ClockBack;
    else if(!strcmp(argv[1],"repeated"))scenario=Repeated;
    else if(!strcmp(argv[1],"short-pair"))scenario=ShortPair;
    else if(!strcmp(argv[1],"two-idles"))scenario=TwoIdles;
    else if(!strcmp(argv[1],"silent"))scenario=Silent;
    else assert(!strcmp(argv[1],"drained"));
    const bool ok=scenario==Drained || (scenario>=Wrap && scenario!=Silent && scenario!=ClockBack);
    bridge_setup();
    publishBtResident();
    assert(btPower.claim() && btPower.arm());
    bridge_power([](const char *name){
        assert(!strcmp(name,"btpower") && worker);
        worker(&btPower,0);
    },ok);
    assert(btPower.get()==(ok?BtPower::Off:BtPower::Failed));
    assert(!ttyLink.active() && !ttyLink.pending());
    if(scenario>=Wrap)return 0;
    const unsigned sessions=scenario==Drained?2:1;
    assert(ms==3*sessions && btPower.metrics.sessions==sessions);
    assert(btPower.metrics.queries==sessions);
    assert(btPower.metrics.events==(scenario==RxHandoff?0:sessions*reply.size()));
}
