// SPDX-License-Identifier: GPL-2.0-only
// Synthetic H4 endpoints with a monotonic millisecond clock. Link the real gk_runtime.c and
// qbt_core.c with this test and run without arguments on the fixed tree.
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include "GaokunBtTty.h"
#include "GaokunBtPower.h"
#include "rbt_bus.h"

using namespace gaokun::bt;
using Bytes=std::vector<uint8_t>;
static constexpr uint8_t Wake=0xfd, Sleep=0xfe, Ack=0xfc;
static const Bytes cmd{1,1,16,0};
static void append(Bytes &to,const Bytes &b) {to.insert(to.end(),b.begin(),b.end());}
static Bytes packets(unsigned count,unsigned payload) {
    Bytes b;
    for(unsigned i=0;i<count;++i) {
        append(b,{2,1,0,uint8_t(payload),uint8_t(payload>>8)});
        for(unsigned j=0;j<payload;++j)b.push_back(uint8_t(i+j));
    }
    return b;
}

struct Rig {
    static inline Rig *s;
    PowerRequest power;
    uint64_t ms=0;
    unsigned gen=0, drained=0, refused=0, putMax=4096;
    bool online=false, active=false, stopping=false;
    Bytes rx,tx,got,sent;
    const Bytes *stream=nullptr;
    size_t in=0, out=0;
    std::vector<unsigned> writeAt;
    void *context=nullptr;
    void (*tick)(Rig &)=nullptr;
    TtyLink tty{
        [](bool v){assert(v!=s->online);s->online=v;if(v)s->tick(*s);},
        []{return s->active;}, []{return s->gen;},
        []{return unsigned(s->tx.size()-s->out);},
        [](unsigned g,uint8_t *p,unsigned n){
            assert(s->online && s->active && g==s->gen && n<=128);
            n=std::min(n,unsigned(s->tx.size()-s->out));
            std::copy_n(s->tx.data()+s->out,n,p);s->out+=n;return n;
        },
        [](unsigned g,const uint8_t *p,unsigned n){
            assert(s->online && s->active && g==s->gen);
            if(s->ms<s->refused)return 0u;
            n=std::min(n,s->putMax);
            s->got.insert(s->got.end(),p,p+n);return n;
        },
        [](unsigned g){return g==s->drained && s->out==s->tx.size();},
        [](bool *a,unsigned *d,bool *stop){
            *a=s->active;*d=s->drained;*stop=s->stopping;return s->gen;
        }
    };
    bool rxErrors() const {return false;}
    bool pendingRx() const {return in<rx.size();}
    bool readBytes(uint8_t *p,size_t n) {
        assert(in<rx.size() && n==1);*p=rx[in++];
        if(stream && !(in%4)){
            // At 3 Mbaud 8N1, one word arrives per 4/300 ms. Assume
            // synchronous processing takes that long per word too.
            size_t end=std::min(stream->size(),in+64);
            rx.insert(rx.end(),stream->begin()+rx.size(),stream->begin()+end);
            assert(rx.size()-in<=64);
            // Enter at 3099.25 ms. The 260th byte is ready at 3099.904
            // or earlier and the 256th read finishes at 3100.104 or earlier.
            if(in==228){assert(ms==3099 && rx.size()>=260);++ms;}
        }
        return true;
    }
    bool writeBytes(const uint8_t *p,size_t n) {
        assert(n && n<=32);writeAt.push_back(unsigned(ms));
        sent.insert(sent.end(),p,p+n);return true;
    }
    void open(){assert(!active);active=true;++gen;}
    void close(bool seal=true){assert(active);active=false;drained=gen;stopping=seal;}
    static void pause(unsigned n) {
        assert(n==1 && s->ms<10000);
        s->ms+=n;s->tick(*s);
    }
    template<class F> void run(const char *want,F schedule) {
        runPort(*this,want,schedule);
    }
    template<class Port,class F> void runPort(Port &port,const char *want,F schedule) {
        s=this;
        context=&schedule;
        tick=[](Rig &r){(*static_cast<F *>(r.context))(r);};
        power.streamClock=[](){return s->ms;};
        power.tty=&tty;
        assert(power.claim() && power.arm() && power.begin(false));
        const auto result=holdPower(power,port,LocalInfo{},pause);
        if(strcmp(result,want))std::fprintf(stderr,"at %llu: %s expected %s\n",
            (unsigned long long)ms,result,want);
        assert(!strcmp(result,want) && !online);
        assert((power.get()==PowerRequest::Verified)==!strcmp(want,"power-ok"));
        if(power.get()==PowerRequest::Verified)
            assert(out==tx.size() && in==rx.size() && power.metrics.events==got.size());
    }
};

static void saturated(bool fixed) {
    Rig r;
    r.tx=packets(480,507); // WLOOP continuousQueue, 480 * 512 bytes.
    r.run(fixed?"power-ok":"core-stall",[](Rig &r){
        if(!r.ms)r.open();
        if(r.ms==3841)r.close();
    });
    if(!fixed) {
        assert(r.ms==3001 && r.out==224832 && r.sent.size()==192096);
        assert(r.out-r.sent.size()==32736 && r.tx.size()-r.out==20928);
        assert(std::equal(r.sent.begin(),r.sent.end(),r.tx.begin()));
    } else {
        assert(r.ms==3841 && r.sent==r.tx && r.sent.size()==245760);
        assert(r.writeAt.size()==7680 && r.writeAt.back()==3840);
    }
    for(size_t i=0;i<r.writeAt.size();++i)assert(r.writeAt[i]==(i+1)/2);
    std::printf("480 ACL %s at %llu, sent=%zu queued=%zu TTY=%zu last-write=%u\n",
        fixed?"power-ok":"core-stall",(unsigned long long)r.ms,
        r.sent.size(),r.out-r.sent.size(),r.tx.size()-r.out,r.writeAt.back());
}

static void blocked() {
    // Even with full-rate ring turnover, preserve the exact old deadline.
    for(unsigned test=0;test<4;++test) {
        Rig r;
        if(test==0)r.tx=cmd;
        append(r.tx,packets(480,507));
        if(test==2)r.refused=4000;
        if(test==3)r.putMax=0;
        r.run("core-stall",[](Rig &r){
            if(!r.ms)r.open();
            if(r.ms==1) {
                if(r.tx.front()==1)r.rx={4,14,4,1,3,16,0}; // different opcode
                else if(!r.refused && r.putMax)r.rx={4,0xff,2,42};
                else {
                    r.rx={4,0xff,1,42};
                    if(!r.putMax)append(r.rx,{4,0xff,0}); // one held byte
                }
            }
            if(r.ms>1 && r.tx.front()==1)append(r.rx,{4,0xff,0});
        });
        assert(r.ms==3001 && r.writeAt.back()==3001);
        assert(r.out-r.sent.size()==32736 && std::equal(r.sent.begin(),r.sent.end(),r.tx.begin()));
        if(!test)assert(r.got==r.rx && r.got.size()==9007);
        else assert(r.got.empty() && r.in==(test==3?5u:4u));
    }
    std::puts("saturated missing reply + unrelated events, partial RX, blocked sink +/- held at 3001 PASS");
}

// A partial command is kept outside the TX ring. Neither complete inbound
// events nor outgoing IBS WAKE_ACKs can complete the host's command.
static void ibsOnly() {
    Rig r;
    r.tx={1,1,16};
    r.run("core-stall",[](Rig &r){
        if(!r.ms)r.open();
        else append(r.rx,{Wake,4,0xff,1,0x2a,Sleep});
    });
    assert(r.ms==3001 && r.sent==Bytes(3001,Ack) && r.out==3);
    Bytes expected;
    for(unsigned i=1;i<=3001;++i) {
        assert(r.writeAt[i-1]==i);
        append(expected,{4,0xff,1,0x2a});
    }
    assert(r.in==3001*6 && r.got==expected);
    std::puts("partial host command, 3001 IBS ACKs + 3001 delivered events stall at 3001 PASS");
}

// Never align an admission or a UART chunk to a fixed frame multiple.
// Each ACL needs 17 writes, with an extra write if the ring wraps mid-chunk.
static void split(bool fixed) {
    Rig r;
    r.tx=packets(500,508);
    r.run(fixed?"power-ok":"core-stall",[](Rig &r){
        if(!r.ms)r.open();
        if(r.ms==4300)r.close();
    });
    unsigned writes=0;
    for(size_t off=0;off<r.tx.size();) {
        off+=std::min({size_t(32),513-off%513,32768-off%32768});
        ++writes;
        if(writes==6003 && !fixed) {
            assert(r.ms==3001 && r.sent.size()==off && r.out-off==32736);
            assert(std::equal(r.sent.begin(),r.sent.end(),r.tx.begin()));
        }
    }
    assert(r.writeAt.size()==(fixed?writes:6003u));
    for(size_t i=0;i<r.writeAt.size();++i)assert(r.writeAt[i]==(i+1)/2);
    if(fixed) {
        assert(r.sent==r.tx && r.writeAt.back()==writes/2);
        assert(r.ms==4300);
    }
    std::printf("500 split ACLs, sent=%zu last-write=%u close/stall=%llu\n",
                r.sent.size(),r.writeAt.back(),(unsigned long long)r.ms);
}

static void cancelled() {
    for(bool stop: {false,true}) {
        Rig r;
        r.tx=packets(480,507);
        r.run(stop?"core-cancel":"core-undrained",stop? +[](Rig &r){
            if(!r.ms)r.open();
            if(r.ms==3001)r.power.stop();
        }: +[](Rig &r){
            if(!r.ms)r.open();
            if(r.ms==3001){r.close(false);r.open();}
        });
        assert(r.ms==3001 && r.sent.size()==192032 && r.writeAt.back()==3000);
        assert(std::equal(r.sent.begin(),r.sent.end(),r.tx.begin()));
    }
    std::puts("cancel and replaced owner at 3001 before next saturated write PASS");
}

// Each 256-byte pass finishes one ACL and stops halfway into another.
// Even the last 128 bytes of the first ACL are absent in the stuck control.
static void duplex(bool fixed,bool stall,bool saturatedTx) {
    Rig r;
    if(saturatedTx)r.tx=packets(800,507);
    Bytes incoming=packets(6400,251);
    const bool success=fixed && !stall;
    r.run(success?"power-ok":"core-stall",[&](Rig &r){
        if(!r.ms)r.open();
        if(r.ms==1)r.rx.assign(incoming.begin(),incoming.begin()+128);
        if(r.ms==2 && !stall)r.rx=incoming;
        if(r.ms>1 && r.ms<=6401 && !stall)
            assert(r.in==128+(r.ms-2)*256 && r.got.size()==r.in);
        if(!saturatedTx && r.ms<6400)append(r.tx,{2,1,0,1,0,uint8_t(r.ms)});
        if(r.ms==6402)r.close();
    });
    assert(r.ms==(success?6402u:3001u));
    assert(r.in==r.got.size() && std::equal(r.got.begin(),r.got.end(),incoming.begin()));
    assert(r.got.size()==(stall?128:success?incoming.size():128+3000*256));
    assert(r.writeAt.back()==(success?(saturatedTx?6400u:6399u):3001u));
    assert(r.sent.size()==(success?r.tx.size():saturatedTx?192096u:3002u*6));
    assert(std::equal(r.sent.begin(),r.sent.end(),r.tx.begin()));
    std::printf("%s TX %s RX %zu sent %zu terminal %llu\n",saturatedTx?"saturated":"short",
        stall?"half-stuck":"continuous",r.got.size(),r.sent.size(),(unsigned long long)r.ms);
}

static void trickle() {
    Rig r;
    r.tx={2,1,0,2,0,42}; // half of the payload, no further input
    r.run("core-stall",[](Rig &r){
        if(!r.ms)r.open();
        else if(r.ms%1000==0)append(r.rx,{Wake,4,0xff,1,0x2a,Sleep});
    });
    // Peer wake ACKs cannot be inserted inside this unfinished H4 frame.
    assert(r.ms==3001 && r.sent==r.tx && r.writeAt==std::vector<unsigned>{0});
    assert(r.in==18 && r.got==Bytes({4,0xff,1,42,4,0xff,1,42,4,0xff,1,42}));
    std::puts("truncated TX ACL, unrelated event + IBS every 1000 ms stall at 3001 PASS");
}

// A large backlog of short packets takes longer than the watchdog window
// to drain. Once the TTY ends mid-frame, that older traffic cannot buy time.
static void queuedTail(bool fixed) {
    Rig r;
    r.tx=packets(6540,0);
    append(r.tx,{2,1,0,2,0,42});
    unsigned lastAdmission=0;
    r.run("core-stall",[&](Rig &r){
        if(!r.ms)r.open();
        if(!lastAdmission && r.out==r.tx.size())lastAdmission=unsigned(r.ms)-1;
    });
    // 32706 input bytes fit without any refill dependency. Two 5-byte ACLs
    // leave per tick after a single write at tick zero.
    assert(lastAdmission==255 && r.ms==(fixed?lastAdmission+3001:3001));
    assert(r.writeAt.back()==r.ms && r.sent.size()==(2*r.ms+1)*5);
    assert(r.out>r.sent.size() && std::equal(r.sent.begin(),r.sent.end(),r.tx.begin()));
    std::printf("truncated input at %u, older ACLs still draining, stall at %llu, queued %zu\n",
                lastAdmission,(unsigned long long)r.ms,r.out-r.sent.size());
}

static void crossing() {
    for(unsigned closeAt:{3000u,3001u,3002u}) {
        Rig r;
        r.run(closeAt>3001?"core-stall":"core-undrained",[closeAt](Rig &r){
            if(!r.ms)r.open();
            if(r.ms==1)r.rx={4,0xff,2,42};
            if(r.ms==closeAt)r.close();
        });
        assert(r.ms==std::min(3001u,closeAt) && r.in==4 && r.got.empty());
        assert(r.active==(closeAt>3001) && r.sent.empty());
    }
    std::puts("undrained close at 3000/3001, stall before 3002 close PASS");
}

// A full ACK queue is backpressure. Do not lose the next WAKE_IND or
// insert replies in the middle of a partially written host ACL.
static void controlBursts() {
    const Bytes event{4,0xff,3,Ack,Wake,Sleep};
    for(unsigned cut:{1u,7u,16u,17u,33u,65u,256u}) {
        Rig r;
        r.tx=packets(4,92);
        Bytes input(65,Wake);
        append(input,event);
        input.insert(input.end(),63,Wake);
        append(input,event);
        r.run("power-ok",[&](Rig &r){
            if(!r.ms)r.open();
            else if(r.ms==150)r.close();
            else {
                size_t end=std::min(input.size(),r.rx.size()+cut);
                r.rx.insert(r.rx.end(),input.begin()+r.rx.size(),input.begin()+end);
            }
        });
        Bytes want=event;
        append(want,event);
        assert(r.got==want && r.power.metrics.ack==128 && !r.power.metrics.wake);
        unsigned ack=0, host=0;
        for(size_t i=0;i<r.sent.size();) {
            if(r.sent[i]==Ack){++ack;++i;continue;}
            assert(host+97<=r.tx.size() && i+97<=r.sent.size());
            assert(std::equal(r.tx.begin()+host,r.tx.begin()+host+97,r.sent.begin()+i));
            i+=97;host+=97;
        }
        assert(host==r.tx.size() && ack==128 && r.writeAt.front()==0);
        std::printf("control cut=%u ack=%u host=%u events=%zu last-write=%u\n",
                    cut,ack,host,r.got.size(),r.writeAt.back());
    }
}

// A full batch may coincide with a new local wake, a retry, or the last
// possible incoming WAKE_ACK. None may require a seventeenth slot.
static void controlDeadlines() {
    const auto frame=packets(1,3);
    for(unsigned ackAt:{2200u,3100u}) {
        Rig r;
        r.run("power-ok",[&](Rig &r){
            if(!r.ms){r.open();r.tx=frame;}
            if(r.ms==2100)append(r.tx,frame);
            if(r.ms>=2100 && r.ms<=ackAt && r.ms%100==0)append(r.rx,Bytes(16,Wake));
            if(r.ms==ackAt)r.rx.push_back(Ack);
            if(r.ms==ackAt+1)r.close();
        });
        Bytes want=frame;
        want.push_back(Sleep);
        for(unsigned t=2100;t<=ackAt;t+=100) {
            append(want,Bytes(16,Ack));
            if(t<ackAt)want.push_back(Wake);
        }
        append(want,frame);
        assert(r.sent==want && r.power.metrics.wake==1 && r.power.metrics.sleep==1);
    }
    std::puts("full ACK batch at host wake, retry and first/final incoming ACK PASS");
}

// An ACK already present before a host wake is stale. A whole 256-byte
// poll can precede that ACK. The one on the final deadline is essential.
static void queuedAckOrder() {
    const auto frame=packets(1,3);
    for(unsigned n:{17u,65u,255u,256u,257u,512u}) {
        Rig r;
        unsigned last=3100+n/256;
        unsigned replies=std::min(n,255u);
        Bytes want=frame;
        want.push_back(Sleep);append(want,Bytes(n,Ack));append(want,Bytes(10,Wake));
        r.run("power-ok",[&](Rig &r){
            if(!r.ms){r.open();r.tx=frame;}
            if(r.ms==2100){append(r.tx,frame);r.rx.assign(n,Wake);r.rx.push_back(Ack);}
            if(r.ms==last){
                assert(r.sent==want && r.got.empty());
                append(r.rx,Bytes(replies,Wake));r.rx.push_back(Ack);
            }
            if(r.ms==last+1)r.close();
        });
        append(want,Bytes(replies,Ack));append(want,frame);
        assert(r.sent==want && r.power.metrics.ack==n+replies && r.power.metrics.wake==1);
    }
    std::puts("stale ACK across 17..512 controls, final ACK within one poll PASS");
}

// Keep useful traffic moving through a complete watchdog window. ACKs
// alone must not give a truncated host command any additional lifetime.
static void continuousControls() {
    const auto frame=packets(1,3);
    for(bool partial:{false,true}) {
        Rig r;
        Bytes want;
        r.run(partial?"core-stall":"power-ok",[&](Rig &r){
            if(!r.ms){r.open();if(partial)r.tx={1,1,16};return;}
            if(r.ms==3002){r.close();return;}
            append(r.rx,Bytes(17,Wake));append(want,Bytes(17,Ack));
            if(!partial){append(r.tx,frame);append(want,frame);}
        });
        assert(r.ms==(partial?3001:3002) && r.sent==want && r.in==17*3001);
        if(!partial)assert(r.power.metrics.ack==17*3001 && !r.power.metrics.wake);
    }
    std::puts("51017 wake requests with 3001 concurrent ACLs, truncated command still times out PASS");
}

// Keep the 32-byte ownerless limit. At idle expiry admit a queued writer
// only after checking its generation, even if a positive hint goes stale.
static void controlHandoff() {
    const auto frame=packets(1,3);
    for(unsigned at:{1999u,2000u,2001u})for(unsigned count:{32u,33u}) {
        Rig r;
        r.run(count==32?"power-ok":"core-gap",[&](Rig &r){
            if(!r.ms){r.open();r.tx=frame;}
            if(r.ms==1)r.close(false);
            if(r.ms==2)r.ms=at; // resume after a gap without an intervening idle poll
            if(r.ms==at){r.open();append(r.tx,frame);r.rx.assign(count,Wake);}
            if(r.ms==at+1)r.close();
        });
        auto want=frame;
        append(want,Bytes(32,Ack));
        if(count==32)append(want,frame);
        assert(r.sent==want && r.in==32 && r.out==frame.size()*(count==32?2:1));
        assert(r.power.metrics.sessions==(count==32?2u:1u));
    }
    Rig r;
    r.tty.pending=[]{
        auto &r=*Rig::s;
        auto n=unsigned(r.tx.size()-r.out);
        if(r.gen==2 && r.active && n) {
            r.active=false;r.drained=0;r.tx.resize(r.out); // closed with unsent bytes
        }
        return n;
    };
    r.run("core-undrained",[&](Rig &r){
        if(!r.ms){r.open();r.tx=frame;}
        if(r.ms==1)r.close(false);
        if(r.ms==2000){r.open();append(r.tx,frame);r.rx.assign(32,Wake);}
    });
    auto want=frame;
    append(want,Bytes(32,Ack));
    want.push_back(Sleep);
    assert(r.ms==2000 && r.sent==want && r.power.metrics.sessions==1);
    std::puts("32/33 gap boundary at 1999/2000/2001 and closed pending writer PASS");
}

// A legal H4 frame can put the actual ACK just beyond one poll. Keep
// the 32 KiB ring full and one more ACL waiting in the TTY until then.
static void ackAfterData() {
    const auto first=packets(1,3), queued=packets(65,507);
    for(bool crossing:{false,true})for(unsigned n:{255u,256u,257u,258u}) {
        Rig r;
        Bytes data=packets(1,n-5);
        data.back()=Ack; // payload must not release TX
        Bytes wire=data;
        append(wire,{Ack,4,0xff,0});
        while(wire.size()%4)wire.push_back(Sleep);
        Bytes want=first;
        want.push_back(Sleep);append(want,Bytes(10,Wake));
        r.run("power-ok",[&](Rig &r){
            if(!r.ms){r.open();r.tx=first;}
            if(r.ms==2100)append(r.tx,queued);
            if(r.ms==3099){
                assert(r.out==first.size()+32768 && r.sent==want);
                if(crossing){
                    r.stream=&wire;
                    r.rx.assign(wire.begin(),wire.begin()+64);
                }else r.rx=wire;
            }
            if(r.ms==3100){
                assert(!crossing && r.in==256);
                if(n>=256)assert(r.sent==want);
            }
            if(r.ms==3650)r.close();
        });
        append(want,queued);append(data,{4,0xff,0});
        assert(r.got==data && r.sent==want && r.power.metrics.wake==1);
        assert(r.writeAt[12]==(n==255 && !crossing?3099u:3100u));
        std::printf("ACL=%u crossing=%u resumed=%u PASS\n",n,unsigned(crossing),r.writeAt[12]);
    }
    std::puts("255..258 byte ACL then ACK, full TX ring + TTY, next poll and deadline crossing PASS");
}

// Unlimited input in the test port stresses the cap independently of
// hardware FIFO depth. Payload 0xfc is data, including in the extra tail.
static void wakeTailLimit() {
    const auto frame=packets(1,3);
    for(unsigned n:{386u,387u,512u}) {
        Rig r;
        auto data=packets(1,n-5);
        data[256]=Ack;
        Bytes want=frame;
        want.push_back(Sleep);append(want,Bytes(10,Wake));
        r.run(n==386?"power-ok":"core-fault",[&](Rig &r){
            if(!r.ms){r.open();r.tx=frame;}
            if(r.ms==2100)append(r.tx,frame);
            if(r.ms==3100){r.rx=data;r.rx.push_back(Ack);}
            if(r.ms==3101)r.close();
        });
        if(n==386)append(want,frame);
        else assert(r.ms==3100);
        assert(r.in==387 && r.sent==want && r.got.size()==std::min(n,387u));
        assert(std::equal(r.got.begin(),r.got.end(),data.begin()));
    }
    std::puts("wake deadline: byte 387 accepted, byte 388 and payload ACK cannot extend wait PASS");
}

// Real GENI FIFO packing with a synthetic register bus. A worker may
// be descheduled during the first status read beyond the normal poll.
static void wakeTailClock() {
    struct Bus : rbt::Bus {
        bool late=false;
        bool setRootClock(uint32_t baud,uint32_t &hz){
            hz=48000000;return baud==3000000;
        }
        uint32_t read(uint32_t reg){
            using namespace gaokun::bt::geni_uart;
            if(reg==kSeHwParam1)return (32u<<24)|(32u<<16);
            if(reg==kRxFifoStatus && head==256 && rx.size()==256){
                if(late)++Rig::s->ms;
                append(rx,{Ack,4,0xff,0}); // ACK shares a word with an event
            }
            return rbt::Bus::read(reg);
        }
    };
    const auto frame=packets(1,3), data=packets(1,251);
    for(unsigned at:{3100u,2200u})for(bool late:{false,true}) {
        Rig r;
        Bus bus;
        bus.late=late;
        GeniUart2Transport<Bus> uart(bus,23);
        assert(!uart.initFifo(3000000));
        const bool expired=late && at==3100;
        Bytes want=frame, got=data;
        want.push_back(Sleep);append(want,Bytes((at-2100)/100,Wake));
        r.runPort(uart,expired?"core-fault":"power-ok",[&](Rig &r){
            if(!r.ms){r.open();r.tx=frame;}
            if(r.ms==2100)append(r.tx,frame);
            if(r.ms==at){assert(bus.tx==want);bus.rx=data;}
            if(r.ms==at+1+unsigned(late) && !expired){
                // On a retry, keep the late byte for the next poll. The
                // other three bytes must still be in the UART word cache.
                assert(bus.head==260 && uart.pendingRx() && r.got==data);
                if(late)want.push_back(Wake);
                else append(want,frame);
                assert(bus.tx==want);
            }
            if(r.ms==at+3)r.close();
        });
        if(expired)assert(r.ms==3101);
        else {
            if(late)append(want,frame);
            append(got,{4,0xff,0});
            assert(!uart.pendingRx());
        }
        assert(bus.tx==want && r.got==got && bus.fifoReads==65);
        std::printf("GENI tail deadline=%u late=%u PASS\n",at,unsigned(late));
    }
}

// Resume an idle SCO writer with ISO already buffered at the UART.
// A pending SLEEP_IND must not charge the preceding quiet time to RX.
static void audioResume() {
    const Bytes sco{3,1,0,3,Ack,Wake,Sleep}, iso{5,1,0,3,0,Sleep,Wake,Ack};
    enum Mode { Complete, Partial, Refused };
    for(auto mode:{Complete,Partial,Refused})for(unsigned gap:{3000u,3001u})
    for(bool cached:{true,false}) {
        Rig r;
        rbt::Bus bus;
        rbt::Uart uart(bus,23);
        assert(!uart.initFifo());
        const auto at=unsigned(cached)+gap;
        Bytes expected=sco;
        expected.push_back(Sleep);
        r.runPort(uart,mode==Complete?"power-ok":"core-stall",[&](Rig &r){
            if(!r.ms){r.open();r.tx=sco;}
            if(r.ms==1+unsigned(cached)) {
                assert(bus.tx==sco && r.got.empty());
                r.ms=at; // no polls during the scheduling delay
                bus.rx=iso;
                if(mode==Partial)bus.rx.pop_back();
                if(mode==Refused)r.putMax=0;
            }
            if(mode!=Complete)return;
            if(r.ms==at+1)assert(r.got==iso);
            if(r.ms==at+2){assert(bus.tx==expected);r.close(false);}
            if(r.ms==at+3){r.open();append(r.tx,iso);}
            if(r.ms==at+4){
                expected.push_back(Wake);
                assert(bus.tx==expected);
                bus.rx.push_back(Ack);
            }
            if(r.ms==at+5){append(expected,iso);r.close();}
        });
        assert(bus.tx==expected && !bus.us);
        if(mode==Complete) {
            assert(r.got==iso && r.power.metrics.sessions==2 && !uart.pendingRx());
            assert(r.power.metrics.wake==1 && r.power.metrics.sleep==1);
        } else {
            assert(r.ms==at+3001 && r.power.metrics.sessions==1);
            assert(mode==Partial ? r.got==bus.rx : r.got.empty());
        }
        std::printf("SCO idle=%u cached=%u ISO mode=%d end=%llu PASS\n",
                    gap,unsigned(cached),int(mode),(unsigned long long)r.ms);
    }
    // Time spent with an already partial frame still counts in full.
    Rig stalled;
    stalled.run("core-stall",[&](Rig &r){
        if(!r.ms)r.open();
        if(r.ms==1){r.rx=iso;r.rx.pop_back();}
        if(r.ms==2)r.ms=3001;
    });
    assert(stalled.ms==3001 && stalled.got==stalled.rx);
    // A partial SCO write still owns the UART when fresh ISO arrives.
    Rig writing;
    writing.run("core-stall",[&](Rig &r){
        if(!r.ms){r.open();r.tx=sco;r.tx.pop_back();}
        if(r.ms==1){r.ms=3001;r.rx=iso;}
    });
    assert(writing.ms==3001 && writing.got==iso && writing.sent==writing.tx);

    // Refuse the last ISO byte twice. The post-poll step flushes it,
    // leaving qbt clean but the next SCO type byte held by CorePump.
    Rig held;
    held.tty.receive=[](unsigned gen,const uint8_t *data,unsigned n) {
        auto &r=*Rig::s;
        assert(r.active && gen==r.gen && n);
        if(r.got.size()==7 && r.refused<2){++r.refused;return 0u;}
        r.got.insert(r.got.end(),data,data+n);
        return n;
    };
    held.run("core-stall",[&](Rig &r){
        if(!r.ms)r.open();
        if(r.ms==1){r.rx=iso;r.rx.push_back(sco.front());}
        if(r.ms==2){
            assert(r.in==r.rx.size() && r.got==iso && r.refused==2);
            r.ms=3001;
        }
    });
    assert(held.ms==3001 && held.got==iso && held.sent.empty());
    std::puts("partial RX, partial TX and held SCO still stall at 3001 PASS");
}

// The executor can also lose its time slice inside a clean FIFO poll.
// A new ISO prefix is not a stuck frame until the first byte is read.
static void audioPollDelay() {
    struct Bus : rbt::Bus {
        uint32_t inject=0;
        unsigned after=0;
        uint32_t read(uint32_t reg) {
            if(inject && reg==inject && fifoReads==after) {
                inject=0;
                Rig::s->ms+=3001;
            }
            return rbt::Bus::read(reg);
        }
    };
    using namespace gaokun::bt::geni_uart;
    const Bytes sco{3,1,0,3,Ack,Wake,Sleep}, iso{5,1,0,3,0,Sleep,Wake,Ack};
    for(auto reg:{kRxFifoStatus,kRxFifo0})for(unsigned after:{0u,1u})for(bool finish:{true,false}) {
        // After one word the parser is already inside the frame. The
        // very next pass must time out even with the tail still pending.
        if(after && (reg!=kRxFifo0 || finish))continue;
        Rig r;
        Bus bus;
        bus.after=after;
        GeniUart2Transport<Bus> uart(bus,23);
        assert(!uart.initFifo());
        const Bytes prefix(iso.begin(),iso.end()-1);
        r.runPort(uart,finish?"power-ok":"core-stall",[&](Rig &r){
            if(!r.ms){r.open();r.tx=sco;}
            if(r.ms==2){bus.inject=reg;bus.rx=prefix;}
            if(r.ms==3004)assert(!bus.inject && r.got==prefix);
            if(r.ms==3005 && finish)bus.rx.push_back(iso.back());
            if(r.ms==3006 && finish)r.close();
        });
        auto wire=sco;
        wire.push_back(Sleep);
        assert(bus.tx==wire && bus.head==bus.rx.size() && !bus.us);
        assert(r.got==(finish?iso:prefix) && r.ms==(after?3004u:finish?3006u:6004u));
        std::printf("SCO poll delay reg=%x words=%u complete=%u end=%llu PASS\n",
                    unsigned(reg),after,unsigned(finish),(unsigned long long)r.ms);
    }
    // The next writer can be delayed taking the TTY lock on an asleep
    // link. Its first wake must get the normal ACK window, not a stall
    // on the next poll, and missing ACKs must still exhaust ten attempts.
    for(bool takeLock:{false,true})for(bool reply:{true,false}) {
        Rig r;
        static const auto take=r.tty.take;
        if(takeLock)r.tty.take=[](unsigned gen,uint8_t *p,unsigned n){
            if(gen==2){assert(Rig::s->ms==2004);Rig::s->ms+=3001;}
            return take(gen,p,n);
        };
        else r.tty.pending=[](){
            auto &r=*Rig::s;
            if(r.ms==2004){assert(r.gen==2 && r.active);r.ms+=3001;}
            return unsigned(r.tx.size()-r.out);
        };
        Bytes wire=sco;
        wire.push_back(Sleep);
        r.run(reply?"power-ok":"core-tx",[&](Rig &r){
            if(!r.ms){r.open();r.tx=sco;}
            if(r.ms==2002){assert(r.sent==wire);r.close(false);}
            if(r.ms==2003)r.open();
            if(r.ms==2004)append(r.tx,iso);
            if(r.ms==5006){wire.push_back(Wake);assert(r.sent==wire);}
            if(reply && r.ms==5007){assert(r.sent==wire);r.rx={Ack};}
            if(reply && r.ms==5008){append(wire,iso);r.close();}
        });
        if(!reply)append(wire,Bytes(9,Wake));
        assert(r.sent==wire && r.ms==(reply?5008u:6005u) && r.power.metrics.sessions==2);
        assert(r.writeAt.size()==(reply?4u:12u));
        assert(r.writeAt[2]==5005 && r.writeAt.back()==(reply?5007u:5905u));
        std::printf("SCO delayed writer take=%u reply=%u end=%llu PASS\n",
                    unsigned(takeLock),unsigned(reply),(unsigned long long)r.ms);
    }
}

int main(int argc,char **argv) {
    assert(argc==1 || (argc==2 && !strcmp(argv[1],"--baseline")));
    std::setbuf(stdout,nullptr);
    bool fixed=argc==1;
    if(fixed){audioResume();audioPollDelay();}
    if(fixed){controlHandoff();controlDeadlines();controlBursts();queuedAckOrder();continuousControls();}
    if(fixed){ackAfterData();wakeTailLimit();wakeTailClock();}
    saturated(fixed);
    split(fixed);
    ibsOnly();
    blocked();
    cancelled();
    trickle();
    crossing();
    queuedTail(fixed);
    duplex(fixed,true,true);
    duplex(fixed,false,true);
    duplex(fixed,false,false);
}
