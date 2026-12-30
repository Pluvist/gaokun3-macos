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
enum Scenario {Drained,Unread,RxHandoff};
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
static bool runBtResident() {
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
    else assert(!strcmp(argv[1],"drained"));
    bridge_setup();
    publishBtResident();
    assert(btPower.claim() && btPower.arm());
    bridge_power([](const char *name){
        assert(!strcmp(name,"btpower") && worker);
        worker(&btPower,0);
    },scenario==Drained);
    assert(btPower.get()==(scenario==Drained?BtPower::Off:BtPower::Failed));
    const unsigned sessions=scenario==Drained?2:1;
    assert(ms==3*sessions && btPower.metrics.sessions==sessions);
    assert(btPower.metrics.queries==sessions);
    assert(btPower.metrics.events==(scenario==RxHandoff?0:sessions*reply.size()));
    assert(!ttyLink.active() && !ttyLink.pending());
}
