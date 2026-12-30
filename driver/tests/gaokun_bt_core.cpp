// SPDX-License-Identifier: GPL-2.0-only
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <deque>
#include <vector>
#include "GaokunBtTty.h"
#include "GaokunBtPower.h"
using namespace gaokun::bt;
using Bytes=std::vector<uint8_t>;
static uint64_t ms;
static bool opened,failWrite,sealed;
static unsigned drained;
static unsigned generation,cut,blocked,closeAfter;
static std::deque<uint8_t> tx,rx;
static Bytes sent,got;
static void (*schedule)();
static unsigned pauseCalls;
static void push(std::deque<uint8_t>& q,Bytes data){q.insert(q.end(),data.begin(),data.end());}
struct Owner {
    enum State{Ready,Verified} state=Ready;
    unsigned phase=0;
    struct {unsigned events=0,queries=0,sessions=0,wake=0,sleep=0,ack=0,quietMs=0;} metrics;
    uint64_t (*streamClock)()=[](){return ms;};
    State get(){return state;}
    bool move(State a,State b){if(state!=a)return false;state=b;return true;}
};
static TtyLink linkOps{
    [](bool b){opened=b;}, [](){return opened;}, [](){return generation;},
    [](){return unsigned(tx.size());},
    [](unsigned g,uint8_t *p,unsigned n){
        assert(g==generation);
        unsigned len=std::min({cut,n,unsigned(tx.size())});
        for(unsigned i=0;i<len;i++){p[i]=tx.front();tx.pop_front();}
        return len;
    },
    [](unsigned g,const uint8_t *p,unsigned n){
        assert(g==generation);
        if(ms<blocked)return 0u;
        n=std::min(7u,n);
        got.insert(got.end(),p,p+n);
        if(closeAfter && got.size()==closeAfter) {
            // The reader drains the last byte and seals the transport
            // after receive_for unlocks, before the worker resumes.
            opened=false;drained=generation;sealed=true;
        }
        return n;
    },
    [](unsigned g){return g && (g==drained || (generation==g && !opened && tx.empty()));},
    [](bool *a,unsigned *d,bool *stop){*a=opened;*d=drained;*stop=sealed;return generation;}
};
struct Port {
    bool rxErrors(){return false;}
    bool pendingRx(){return !rx.empty();}
    bool readBytes(uint8_t *p,size_t n){assert(n==1&&pendingRx());*p=rx.front();rx.pop_front();return true;}
    bool writeBytes(const uint8_t *p,size_t n){
        assert(n&&n<=32);
        sent.insert(sent.end(),p,p+n);
        return !failWrite;
    }
};
static Owner run(void (*tick)(),const char *want,bool resident=false){
    ms=0;generation=1;cut=128;blocked=0;failWrite=false;pauseCalls=0;
    tx.clear();rx.clear();sent.clear();got.clear();
    Owner o;
    Port uart;
    TtySession tty(&linkOps,true,0);
    drained=closeAfter=0;sealed=false;
    if(resident){generation=0;opened=false;}
    schedule=tick;tick();
    const char *rc=CorePump<Port,Owner>{uart,o,tty}.run([](unsigned n){ms+=n;assert(ms<300000);++pauseCalls;schedule();},resident);
    printf("%s at %llu ms\n",rc,(unsigned long long)ms);
    assert(!strcmp(rc,want));
    assert((o.state==Owner::Verified)==(!strcmp(rc,"power-ok")));
    return o;
}
static Bytes packet(){Bytes b{2,1,0,0x2c,1};for(unsigned i=0;i<300;++i)b.push_back(uint8_t(i));return b;}
static void testPowerOwner() {
    PowerRequest p;
    p.tty=&linkOps;
    p.streamClock=[](){return ms;};
    assert(p.claim() && !p.claim());
    assert(p.arm() && !p.arm() && !p.begin(true));
    assert(p.begin(false) && !p.begin(false));
    p.close();
    assert(p.get()==PowerRequest::Stopping);
    p.finish(true);
    assert(p.get()==PowerRequest::Off && !p.arm());
    PowerRequest cancelled;
    cancelled.tty=&linkOps;
    cancelled.streamClock=p.streamClock;
    assert(cancelled.claim() && cancelled.arm());
    cancelled.close();
    assert(cancelled.get()==PowerRequest::Failed && !cancelled.begin(false));
}
static void progressBoundaries() {
    qbt_platform ops{};
    ops.now_ns=[](void *){return uint64_t(0);};
    ops.uart_drained=[](void *){return true;};
    ops.clock=[](void *,bool){return 0;};
    ops.uart_write=ops.receive=[](void *,const uint8_t *,size_t n){return n;};
    auto *q=gk_runtime_attach(&ops);
    assert(q);
    auto feed=[&](Bytes b){assert(qbt_receive(q,b.data(),b.size())==b.size());};
    unsigned head=0;
    auto progress=[&]{return gk_runtime_progress(q,&head,false);};
    // A complete H4 packet followed by part of the next header is progress
    // exactly once, even for zero payload. Replaying the sample cannot help.
    for (Bytes b:{Bytes{4,0xff,0},Bytes{2,1,0,0,0},Bytes{3,1,0,0},Bytes{5,1,0,0,0}}) {
        feed(b);
        feed({4});
        assert(progress() && !progress());
        feed({0xff,0});
        assert(progress() && gk_runtime_idle(q));
    }
    feed({2,0xdc,0x2e,1,0,42,0xfe,0xfc,4});
    assert(!progress()); // dropped ACL and IBS followed by partial header
    feed({0xff,1,42});
    qbt_set_service(q,false);
    qbt_set_service(q,true);
    feed({4,0xff,1});
    assert(!progress()); // no credit left from the previous service
    feed({42,4});
    assert(progress() && !progress());
    gk_runtime_detach(q);
    q=gk_runtime_attach(&ops);
    assert(q);
    feed({4});
    assert(!progress());
    gk_runtime_detach(q);
    puts("PASS H4 watchdog boundaries, dropped ACL, service reset and reattach");
}
// The resident worker must keep ownership until the actual UART command
// gets its own reply. RX can run between short writes or before an IBS ACK.
static void replyOrdering() {
    run([]{
        if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});}
        if(ms==1)push(rx,{4,14,4,1,3,12,0});
        if(ms==2100)push(tx,{1,1,16,0}); // Read Local Version after TX sleep
        if(ms==2101){
            assert(sent==Bytes({1,3,12,0,0xfe,0xfd}));
            push(rx,{4,14,12,1,1,16,0,11,1,0,11,0x1d,0,2,0});
        }
        if(ms==2102)push(rx,{0xfc});
        if(ms==2103){opened=false;drained=1;sealed=true;}
    },"core-frame",true);
    assert(ms==2101 && got==Bytes({4,14,4,1,3,12,0}));

    run([]{
        if(!ms){
            opened=true;generation=1;
            push(tx,{1,1,0xfc,65});push(tx,Bytes(65,0xfe));
        }
        // At RX of the H4 indicator only 64 of 69 bytes are on the wire.
        // The last five leave before the rest of Command Status arrives.
        if(ms==1)push(rx,{4});
        if(ms==2){assert(sent.size()==69);push(rx,{15,4,0,1,1,0xfc});}
        if(ms==3){opened=false;drained=1;sealed=true;}
    },"core-frame",true);
    assert(ms==2 && got.empty());

    // A simultaneous peer wake is independent. A real reply can span
    // polls, with IBS-valued octets in the version fields.
    run([]{
        if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});}
        if(ms==1)push(rx,{4,14,4,1,3,12,0});
        if(ms==2100)push(tx,{1,1,16,0});
        if(ms==2101)push(rx,{0xfd,0xfc});
        if(ms==2102){
            assert(sent==Bytes({1,3,12,0,0xfe,0xfd,0xfc,1,1,16,0}));
            push(rx,{4,14,12,1,1,16});
        }
        if(ms==2103)push(rx,{0,11,0xfd,0xfe,11,0x1d,0,0xfc,0,0xfe});
        if(ms==2104){opened=false;drained=1;sealed=true;}
    },"power-ok",true);
    assert(got==Bytes({4,14,4,1,3,12,0,4,14,12,1,1,16,0,11,0xfd,0xfe,11,0x1d,0,0xfc,0}));

    // Two sent commands, one queued duplicate. Retire out of order, then
    // accept the duplicate only after it too has crossed the UART.
    run([]{
        if(!ms){
            opened=true;generation=1;
            push(tx,{1,1,16,0,1,3,12,0,1,1,16,0});
        }
        if(ms==1)push(rx,{4,14,4,1,3,12,0,4,15,4,0,1,1,16});
        if(ms==2)push(rx,{4,14,4,1,1,16,0});
        if(ms==3){opened=false;drained=1;sealed=true;}
    },"power-ok",true);
    assert(sent.size()==12 && got.size()==21);
    puts("PASS IBS pending, split early status and ordered UART eligibility");
}
static void queuedHandoff() {
    // The first reply removes the head. Moving the unsent duplicate
    // into that slot would make the second reply look legitimate.
    run([]{
        if(!ms){
            opened=true;generation=1;
            push(tx,{1,1,16,0,1,3,12,0,1,1,16,0});
        }
        if(ms==1)push(rx,{4,15,4,0,1,1,16,4,15,4,0,1,1,16});
        if(ms==2)push(rx,{4,14,4,1,3,12,0});
        if(ms==3){opened=false;drained=1;sealed=true;}
    },"core-frame",true);
    assert(ms==1 && got==Bytes({4,15,4,0,1,1,16}) && sent.size()==8);

    // A clean TTY FIFO does not make a partially written UART frame safe.
    // Generation 2 opens before the worker has observed generation 1 close.
    run([]{
        if(!ms){
            opened=true;generation=1;
            push(tx,{1,1,0xfc,65});push(tx,Bytes(65,0xfd));
        }
        if(ms==1){
            assert(tx.empty());
            drained=1;generation=2;
            push(rx,{4,15,4,0,1,1,0xfc});push(tx,{1,3,12,0});
        }
    },"core-undrained",true);
    assert(ms==1 && sent.size()==32 && got.empty() && rx.size()==7 && tx.size()==4);

    // A drained immediate handoff after idle sleep is safe. A stale ACK
    // before the new wake and peer SLEEPs cannot release the new command.
    auto o=run([]{
        if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});}
        if(ms==1)push(rx,{4,14,4,1,3,12,0});
        if(ms==2100){
            drained=1;generation=2;
            push(rx,{0xfc,0xfe,0xfd,0xfe});push(tx,{1,3,12,0});
        }
        if(ms==2101){
            assert(sent==Bytes({1,3,12,0,0xfe,0xfc,0xfd}));
            push(rx,{0xfe,0xfc});
        }
        if(ms==2102)push(rx,{4,14,4,1,3,12,0});
        if(ms==2103){opened=false;drained=2;sealed=true;}
    },"power-ok",true);
    assert(o.metrics.sessions==2 && got.size()==14);
    assert(sent==Bytes({1,3,12,0,0xfe,0xfc,0xfd,1,3,12,0}));
    puts("PASS queued duplicate, partial TX close and immediate reopen after sleep");
}
static void discoveryHandoff() {
    // Synthetic H4 only. Reset, let TX sleep, then reopen for LE scanning.
    // The next opener uses the same opcode to disable scanning. A late
    // completion from the previous generation must never answer it.
    static int status;
    for(int result:{0,0x0c,-1}) {
        status=result;
        auto o=run([]{
            if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});}
            if(ms==1)push(rx,{4,14,4,1,3,12,0});
            if(ms==2){opened=false;drained=1;}
            if(ms==2100){
                opened=true;generation=2;
                push(tx,{1,0x0c,0x20,2,1,0});
            }
            if(ms==2101){
                assert(sent==Bytes({1,3,12,0,0xfe,0xfd}));
                push(rx,{0xfd,0xfc});
            }
            if(ms==2102){
                assert(sent==Bytes({1,3,12,0,0xfe,0xfd,0xfc,1,0x0c,0x20,2,1,0}));
                push(rx,{4,14,uint8_t(status<0?3:4),1});
            }
            if(ms==2103){
                push(rx,{0x0c,0x20});
                if(status>=0)push(rx,{uint8_t(status)});
            }
            if(ms==2104){
                drained=2;generation=3;
                push(tx,{1,0x0c,0x20,2,0,0});
            }
            if(ms==2105)push(rx,{4,14,4,1,0x0c,0x20,0});
            if(ms==2106){opened=false;drained=3;sealed=true;}
        },status<0?"core-frame":"power-ok",true);
        if(status<0){
            assert(ms==2103 && o.metrics.sessions==2 && got==Bytes({4,14,4,1,3,12,0}));
            assert(sent.size()==13);
        }else{
            assert(ms==2106 && o.metrics.sessions==3 && o.metrics.wake==1 && o.metrics.ack==1);
            assert(sent==Bytes({1,3,12,0,0xfe,0xfd,0xfc,1,0x0c,0x20,2,1,0,1,0x0c,0x20,2,0,0}));
            assert(got==Bytes({4,14,4,1,3,12,0,4,14,4,1,0x0c,0x20,uint8_t(status),
                               4,14,4,1,0x0c,0x20,0}));
        }
    }
    puts("PASS LE scan after wake, rejection preserved and missing status blocks handoff");
}
static void discoveryReplyBoundaries() {
    // A credit-only event can legitimately omit Status. It must reach
    // the host without retiring the pending Inquiry. Its actual Command
    // Status carries the error before the opcode, unlike Command Complete.
    const Bytes inquiry{1,1,4,5,0x33,0x8b,0x9e,1,0},credit{4,14,3,1,0,0};
    const Bytes rejected{4,15,4,0x0c,1,1,4},scan{1,0x42,0x20,6,1,0,0,0,0,0};
    qbt_platform ops{};
    ops.now_ns=[](void *){return uint64_t(0);};
    ops.uart_drained=[](void *){return true;};
    ops.clock=[](void *,bool){return 0;};
    ops.uart_write=[](void *,const uint8_t *p,size_t n){sent.insert(sent.end(),p,p+n);return n;};
    ops.receive=[](void *,const uint8_t *p,size_t n){got.insert(got.end(),p,p+n);return n;};
    for(const Bytes &reply:{Bytes{4,14,4,1,0x42,0x20,0x0c},Bytes{4,14,3,1,0x42,0x20}}) {
        for(size_t split=0;split<reply.size();++split) {
            sent.clear();got.clear();
            auto *q=gk_runtime_attach(&ops);
            assert(q);
            gk_runtime_track(q);
            auto send=[&](const Bytes &cmd){
                sent.clear();
                assert(!qbt_transmit(q,cmd.data(),cmd.size()));
                qbt_step(q);
                assert(sent==cmd && !gk_runtime_boundary(q));
            };
            auto feed=[&](const uint8_t *p,size_t n){assert(qbt_receive(q,p,n)==n);};
            send(inquiry);
            feed(credit.data(),credit.size());
            assert(got==credit && !gk_runtime_failed(q) && !gk_runtime_boundary(q));
            got.clear();
            feed(rejected.data(),rejected.size());
            assert(got==rejected && !gk_runtime_failed(q) && gk_runtime_boundary(q));
            got.clear();
            send(scan);
            if(split)feed(reply.data(),split);
            assert(got.empty() && !gk_runtime_failed(q) && !gk_runtime_boundary(q));
            feed(reply.data()+split,reply.size()-split);
            qbt_stats stats{};
            qbt_get_stats(q,&stats);
            const auto &d=stats.discovery;
            assert(d.sent[QBT_INQUIRY]==1 && d.replied[QBT_INQUIRY]==1 && d.status[QBT_INQUIRY]==0x0c);
            assert(d.sent[QBT_LE_EXT_SCAN_ENABLE]==1);
            if(reply.size()==6){
                assert(got.empty() && gk_runtime_failed(q) && !gk_runtime_boundary(q));
                assert(stats.malformed==1 && !d.replied[QBT_LE_EXT_SCAN_ENABLE]);
            }else{
                assert(got==reply && !gk_runtime_failed(q) && gk_runtime_boundary(q));
                assert(d.replied[QBT_LE_EXT_SCAN_ENABLE]==1 && d.status[QBT_LE_EXT_SCAN_ENABLE]==0x0c);
            }
            gk_runtime_detach(q);
        }
    }
    puts("PASS command credits, Inquiry Status and all 13 extended scan completion splits");
}
static void finalReplyClose() {
    // Two peer wake requests around the final completion, concurrent
    // with host idle expiry. Both ACKs remain owed after the TTY closes.
    static bool failDrain;
    auto tick=[]{
        if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});closeAfter=7;}
        if(ms==2000)push(rx,{0xfd,4,14,4,1,3,12,0,0xfe,0xfd,0xfe});
        if(ms==2001)failWrite=failDrain;
    };
    failDrain=false;
    auto o=run(tick,"power-ok",true);
    assert(ms==2001 && o.metrics.ack==2 && o.metrics.sleep==1 && !o.metrics.wake);
    assert(rx.empty() && got==Bytes({4,14,4,1,3,12,0}));
    assert(sent==Bytes({1,3,12,0,0xfc,0xfc,0xfe}));
    failDrain=true;
    run(tick,"core-gap-tx",true);
    assert(ms==2001 && sent==Bytes({1,3,12,0,0xfc,0xfc})); // never replay a failed batch
    Port port;
    Owner owner;
    TtySession tty(&linkOps,true,0);
    CorePump<Port,Owner> pump{port,owner,tty};
    pump.gap=true;
    const uint8_t mixed[]={0xfc,0xfd};
    const auto before=sent;
    assert(!pump.send(&pump,mixed,sizeof(mixed)) && pump.fault && sent==before);
    puts("PASS final reply drained during idle expiry, two peer wake ACKs and sealed shutdown");
}
static void timerCollisions() {
    // A new complete command is already queued at the 2 s idle boundary,
    // either on the original descriptor or on a drained replacement.
    for(bool replace:{false,true}) {
        static bool handoff;
        handoff=replace;
        auto o=run([]{
            if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});}
            if(ms==1 || ms==2002)push(rx,{4,14,4,1,3,12,0});
            if(ms==2000){
                if(handoff){drained=1;generation=2;}
                push(tx,{1,3,12,0});
            }
            if(ms==2001 && sent.back()==0xfd)push(rx,{0xfc});
            if(ms==4002){opened=false;drained=generation;sealed=true;}
        },"power-ok",true);
        printf("idle handoff=%u sleep=%u wake=%u\n",unsigned(replace),o.metrics.sleep,o.metrics.wake);
        assert(o.metrics.sessions==1u+replace && o.metrics.sleep==1 && !o.metrics.wake);
        assert(sent==Bytes({1,3,12,0,1,3,12,0,0xfe}) && got.size()==14);
    }
    // The ACK is in the RX FIFO on the retry tick, including the tenth
    // and final deadline. Never retry or time out ahead of that byte.
    for(unsigned attempt:{1u,10u}) {
        static unsigned ackAt;
        ackAt=2100+attempt*100;
        auto o=run([]{
            if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});}
            if(ms==1 || ms==ackAt+1)push(rx,{4,14,4,1,3,12,0});
            if(ms==2100)push(tx,{1,3,12,0});
            if(ms==ackAt)push(rx,{0xfc});
            if(ms==ackAt+2){opened=false;drained=1;sealed=true;}
        },"power-ok",true);
        Bytes expected{1,3,12,0,0xfe};
        expected.insert(expected.end(),attempt,0xfd);
        expected.insert(expected.end(),{1,3,12,0});
        assert(sent==expected && got.size()==14 && o.metrics.sleep==1 && o.metrics.wake==1);
    }
    // A payload octet equal to WAKE_ACK cannot postpone the real timeout.
    run([]{
        if(!ms){opened=true;generation=1;push(tx,{1,3,12,0});}
        if(ms==1)push(rx,{4,14,4,1,3,12,0});
        if(ms==2100)push(tx,{1,3,12,0});
        if(ms>2100)push(rx,{4,0xff,1,0xfc});
    },"core-fault",true);
    assert(ms==3100 && sent.size()==15 && std::count(sent.begin(),sent.end(),0xfd)==10);
    assert(got.size()==4007 && rx.empty());
    puts("PASS TTY at idle expiry, drained handoff, ACK at first/last retry and H4 payload timeout");
}
int main(){
    progressBoundaries();
    testPowerOwner();
    setbuf(stdout,nullptr);
    replyOrdering();
    queuedHandoff();
    discoveryHandoff();
    discoveryReplyBoundaries();
    finalReplyClose();
    timerCollisions();
    auto o=run([]{
        if(!ms){cut=1;push(tx,{1,1,16,0});push(rx,{0xfd,4,0xff,3,0xfc,0xfd,0xfe});}
        if(ms==20)opened=false;
    },"power-ok");
    assert(o.metrics.ack==1 && o.phase==4);
    assert(sent==Bytes({0xfc,1,1,16,0})&&got==Bytes({4,0xff,3,0xfc,0xfd,0xfe}));
    run([]{
        if(!ms){blocked=15;push(tx,packet());push(rx,packet());push(rx,{4,0xff,0});}
        if(ms==150)opened=false;
    },"power-ok");
    auto want=packet();want.insert(want.end(),{4,0xff,0});
    assert(sent==packet()&&got==want);
    o=run([]{
        if(!ms||ms==2500||ms==6500||ms==12500)
            for(int j=0;j<6;++j)push(tx,{1,1,16,0});
        if(ms==2501||ms==6501||ms==12501){assert(sent.back()==0xfd);push(rx,{0xfc});}
        if(ms==12530)opened=false;
    },"power-ok");
    assert(o.metrics.sleep==3&&o.metrics.wake==3&&sent.size()==102);
    run([]{if(!ms){blocked=2999;push(tx,packet());push(rx,packet());}
           if(ms==2999)blocked=0;
           if(ms==3001){drained=generation;opened=false;}},"power-ok");
    auto expectedPacket=packet(); assert(sent.size()==expectedPacket.size()+1 && std::equal(expectedPacket.begin(),expectedPacket.end(),sent.begin()) && sent.back()==0xfe && got==expectedPacket);
    puts("PASS transient 2999 ms RX backpressure recovers before watchdog");
    run([]{if(!ms)push(tx,{1,1,16});},"core-stall");assert(sent.empty());
    run([]{if(!ms)push(rx,{4,0xff,2,42});},"core-stall");
    run([]{if(!ms)push(tx,{1,1,16,0});else generation=2;},"core-undrained");
    run([]{if(!ms){failWrite=true;push(tx,{1,1,16,0});}},"core-fault");
    assert(sent.size()==4);
    run([]{if(!ms)push(rx,{0xaa});},"core-frame");
    run([]{if(!ms||ms==2500)push(tx,{1,1,16,0});},"core-tx");
    assert(sent.size()==15&&sent[4]==0xfe&&std::count(sent.begin(),sent.end(),0xfd)==10);
    // Serve a fresh process on each open. Simulated client exits release
    // the same descriptor as an explicit close.
    o=run([]{
        if(ms<7000)return;
        unsigned t=unsigned(ms-7000);
        if(t==60000){sealed=true;return;}
        if(t%10000==0){opened=true;++generation;push(tx,{1,1,16,0});}
        if(t%10000==1 && generation>1)push(rx,{0xfc});
        if(t%10000==10)push(rx,{4,14,4,1,1,16,0});
        if(t%10000==30){opened=false;drained=generation;}
        if(t%10000==70)push(rx,{0xfe,0xfd,0xfe});
    },"power-ok",true);
    assert(o.metrics.sessions==6 && o.phase==6 && o.metrics.events==42 && got.size()==42);
    assert(o.metrics.sleep==6 && o.metrics.wake==5 && o.metrics.ack==6);
    // Reopen immediately, before the worker even observes the close.
    o=run([]{
        if(!ms){opened=true;generation=1;}
        else if(ms<=4095){drained=generation;++generation;}
        else {opened=false;drained=generation;sealed=true;}
    },"power-ok",true);
    assert(o.metrics.sessions==4096 && !o.phase);
    run([]{if(ms>=120000)sealed=true;},"power-ok",true);
    printf("IDLE_POLL_CALLS=%u TX_BYTES=%zu RX_BYTES=%zu\n",pauseCalls,sent.size(),rx.size());
    assert(pauseCalls<=120000 && sent.empty() && rx.empty());
    run([]{if(ms==1)push(rx,{4,1,0});},"core-gap",true);
    run([]{if(ms==1)push(rx,Bytes(33,0xfe));},"core-gap",true);
    run([]{if(ms==1){failWrite=true;push(rx,{0xfd});}},"core-gap-tx",true);
    run([]{if(!ms){generation=2;opened=true;}},"core-generation",true);
    run([]{if(!ms){generation=1;opened=true;sealed=true;}},"core-generation",true);
    run([]{if(!ms){generation=1;opened=true;push(tx,{1,1,16,0});}
           if(ms==3){drained=1;opened=false;}},"core-undrained",true);
    run([]{if(!ms){generation=1;opened=true;push(tx,{1,1,16,0});}
           if(ms==1)push(rx,{4,14,4,1,3,16,0});
           if(ms==3){drained=1;opened=false;}},"core-undrained",true);
    run([]{if(!ms){generation=1;opened=true;push(tx,{1,1,16,0});}
           if(ms==1)push(rx,{4,15,4,0,1,1,16});
           if(ms==3){drained=1;opened=false;sealed=true;}},"power-ok",true);
    run([]{if(!ms){generation=1;opened=true;push(tx,{1,1,16,0});}
           if(ms==4){drained=1;generation=2;}},"core-undrained",true);
    run([]{if(!ms){generation=1;opened=true;push(tx,{1,1,16,0});}},"core-stall",true);
    run([]{if(!ms){generation=1;opened=true;push(tx,{1,1,16});}
           if(ms==3){drained=1;opened=false;}},"core-undrained",true);
    run([]{if(!ms){generation=1;opened=true;}if(ms==1)opened=false;},"core-undrained",true);
    run([]{if(!ms){generation=1;opened=true;for(int i=0;i<33;++i)push(tx,{1,1,16,0});}},"core-fault",true);
    puts("PASS 4096 immediate handoffs, 120 s idle, late RX, command mismatch, incomplete close, IBS and contention");
}
