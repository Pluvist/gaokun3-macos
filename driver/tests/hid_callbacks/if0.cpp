/* SPDX-License-Identifier: BSD-2-Clause-Patent */
// Actual GaokunCoverIf and GaokunStylus::frame, synthetic USB/HID only.
#include "host.h"

namespace {
constexpr uint8_t descriptor[]={6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
constexpr uint8_t force[]={0x55,7,9,1,0,2,0,3,0,4,0};
constexpr uint8_t lift[]={0x55,7,9,4,0,3,0,2,0,0,0};
constexpr uint8_t zero[]={0x55,7,9,0,0,0,0,0,0,0,0};
constexpr uint8_t back[]={0x55,8,6,0,0,0,0,0,0,255,15};
struct Aux {
    IOService iface;
    Pipe pipe;
    GaokunCoverIf c;
    explicit Aux(IOService &bus) {
        iface.provider=&bus;
        iface.pipeRef=&pipe;
        iface.descriptorData=descriptor;
        iface.descriptorSize=sizeof descriptor;
    }
    bool start(){return c.start(&iface);}
    void packet(const uint8_t (&p)[11]){pipe.complete(0,p,sizeof p);}
    ~Aux(){
        if(c.opened)c.stop(&iface);
        pipe.abort();
        assert(!c.draining && !c.opened && !iface.openedMock && c.refs==1);
        c.free();
        assert(pipe.refs==1 && iface.refs==1);
    }
};
// Record what handleReport actually sees, before it checks the injected
// rejection. The input buffer is reused, so post hoc comparisons alone
// could miss an intervening submission.
struct Call {
    IOService *source;
    uint8_t data[11];
    bool rejected;
};
Call calls[8]{};
unsigned count=0, rejectAt=0;
void observe(IOService *provider){
    auto *s=static_cast<GaokunCoverIf *>(provider)->stylus;
    assert(count<8 && s->input->length==sizeof calls[0].data);
    auto &entry=calls[count++];
    entry.source=provider;
    std::memcpy(entry.data,s->input->getBytesNoCopy(),sizeof entry.data);
    s->reject=entry.rejected=(count==rejectAt);
    s->onSend=observe;
}
void checkCall(unsigned i,Aux &expected,const uint8_t *bytes){
    assert(i<count && calls[i].source==&expected.c && calls[i].rejected==(i+1==rejectAt));
    assert(!std::memcmp(calls[i].data,bytes,sizeof calls[i].data));
}
void inactiveCompletion(){
    // A USB completion already in flight can outlive the pressure child.
    // Do not submit it as HID or pollute the live accepted-packet count.
    for(unsigned mode=0;mode<2;++mode){
        IOService bus;
        Aux a(bus);
        assert(a.start());
        auto *s=a.c.stylus;
        a.packet(force);
        const auto before=errors;
        assert(s->accepted==1 && s->attempts==1 && a.pipe.armed()==1);
        s->terminate();
        if(mode==1)a.pipe.complete(0);
        else a.packet(zero);
        assert(s->attempts==1u && before==errors);
        assert(!a.pipe.armed() && gaokun_if0_accepted()==-1);
        const auto *b=static_cast<const uint8_t *>(a.c.rxBuf[0]->getBytesNoCopy());
        for(unsigned j=0;j<gkpen::maxBytes;++j)assert(!b[j]);
        Aux replacement(bus);
        assert(replacement.start());
        replacement.packet(back);
        assert(replacement.c.stylus->accepted==1 && gaokun_if0_accepted()==1);
    }
    std::puts("PASS delayed IF0 completion after child inactivation");
}
void fastRepeatedStrokes(){
    // Replay the real IF0 USB callback with equal-tick repeats. A rejected
    // all-zero sample gets one immediate retry, never a deferred re-send.
    IOService bus;
    Aux a(bus);
    assert(a.start());
    auto *s=a.c.stylus;
    auto before=errors;
    auto readBefore=clockReads;
    constexpr unsigned cycles=1024;
    unsigned failed=0;
    for(unsigned i=0;i<cycles;++i){
        ticks=100+i;
        count=0;
        rejectAt=(i%4==0)?3u:0u;
        failed+=unsigned(rejectAt!=0);
        s->onSend=observe;
        a.packet(force);
        a.packet(force);
        a.packet(zero);
        a.packet(back);
        a.packet(lift);
        const unsigned retry=rejectAt!=0;
        assert(count==5+retry && a.pipe.armed()==1);
        checkCall(0,a,force);
        checkCall(1,a,force);
        checkCall(2,a,zero);
        if(retry)checkCall(3,a,zero);
        checkCall(3+retry,a,back);
        checkCall(4+retry,a,lift);
    }
    assert(s->attempts==cycles*5+failed && s->accepted==cycles*5 &&
           errors==before+failed && clockReads==readBefore);
    s->onSend=nullptr;
    rejectAt=0;
    count=0;
    std::puts("PASS IF0 1024 rapid strokes, equal-tick repeats, 256 recovered zero reports");
}
void tiedEvents(){
    const auto reads=clockReads;
    ticks=42;
    unsigned total=0;
    for(bool reverse:{false,true})for(unsigned reject=0;reject<=3;++reject){
        IOService bus;
        Aux a(bus);
        assert(a.start());
        const auto before=errors;
        count=0;rejectAt=reject;
        auto *s=a.c.stylus;
        s->onSend=observe;
        // Deliver the opposite edge synchronously while rearming slot 0.
        a.pipe.after=reverse ? +[](Pipe &p,unsigned i){p.complete(i,back,11);}
                             : +[](Pipe &p,unsigned i){p.complete(i,lift,11);};
        a.packet(reverse?lift:back);
        const unsigned retryLift=!reverse && reject==2;
        const unsigned retryZero=reverse && reject==3;
        assert(count==2+retryLift && s->attempts==count && a.pipe.armed()==1);
        checkCall(0,a,reverse?lift:back);
        checkCall(1,a,reverse?back:lift);
        if(retryLift)checkCall(2,a,lift);
        a.pipe.complete(0,zero,10);
        a.pipe.complete(0);
        uint8_t padded[64];
        std::memset(padded,0xa5,sizeof padded);
        std::memcpy(padded,zero,11);
        a.pipe.complete(0,padded,sizeof padded);
        checkCall(2+retryLift,a,zero);
        if(retryZero)checkCall(3,a,zero);
        a.packet(force);
        checkCall(3+retryLift+retryZero,a,force);
        assert(count==4+retryLift+retryZero && s->attempts==count && s->accepted==count-unsigned(reject!=0));
        assert(gaokun_if0_accepted()==int(s->accepted) && errors==before+unsigned(reject!=0));
        total+=count;
    }
    assert(total==34 && clockReads==reads);
    std::puts("PASS same tick, both edge orders, inline completion, 8 sequences / 34 byte-exact calls / 6 rejections");
}
void liftRebind(){
    unsigned total=0;
    for(unsigned reject:{0u,2u,3u})for(bool lateForce:{false,true}){
        IOService first,second;
        Aux a(first),b(second);
        assert(a.start());
        count=0;rejectAt=reject;
        const unsigned before=errors;
        a.c.stylus->onSend=observe;
        a.packet(force);
        a.packet(lift);
        a.pipe.deferredAbort=true;
        b.pipe.after=[](Pipe &p,unsigned i){
            static_cast<GaokunCoverIf *>(p.owner)->stylus->onSend=observe;
            p.complete(i,back,11);
        };
        assert(b.start() && a.c.stylus->inactive && a.pipe.armed()==1);
        assert(gaokun_if0_accepted()==int(reject!=3));
        a.packet(lateForce?force:zero);
        const unsigned retry=reject==2;
        assert(count==3+retry && !a.pipe.armed() && a.c.stylus->attempts==2+retry && a.c.refs==1);
        b.packet(zero);
        checkCall(0,a,force);checkCall(1,a,lift);
        if(retry)checkCall(2,a,lift);
        checkCall(2+retry,b,back);checkCall(3+retry,b,zero);
        assert(count==4+retry && a.c.stylus->accepted==2);
        assert(b.c.stylus->attempts==2 && b.c.stylus->lastZero && gaokun_if0_accepted()==2-int(reject==3));
        assert(errors==before+unsigned(reject!=0));
        total+=count;
        if(reject==2 && lateForce){
            for(unsigned i=0;i<count;++i){
                std::printf("HID %s %s ",i<2+retry?"old":"new",calls[i].rejected?"reject":"accept");
                for(auto b:calls[i].data)std::printf("%02x",unsigned(b));
                std::puts("");
            }
        }
    }
    assert(total==26);
    std::puts("PASS lift/rebind: 6 sequences / 26 byte-exact calls / 4 rejections, 6 late completions suppressed");
}
Aux *newer=nullptr;
void silentRelease(){
    // Only the high byte of the newest slot carries force. A rejected
    // mixed-slot zero is the very last transfer and has USB padding.
    constexpr uint8_t high[]={0x55,7,9,0,0,0,0,0,0,0,1};
    enum {silent,stop,rebind};
    for(auto mode:{silent,stop,rebind}){
        IOService bus,other;
        Aux a(bus),b(other);
        assert(a.start());
        auto *s=a.c.stylus;
        count=0;rejectAt=2;
        const auto before=errors;
        s->onSend=observe;
        a.packet(high);
        if(mode==stop)s->onSend=[](IOService *p){observe(p);p->stop(p->getProvider());};
        if(mode==rebind){
            newer=&b;
            s->onSend=[](IOService *p){observe(p);assert(newer->start());};
        }
        uint8_t padded[64];
        std::memset(padded,0xa5,sizeof padded);
        std::memcpy(padded,lift,11);
        a.pipe.complete(0,padded,sizeof padded);
        checkCall(0,a,high);checkCall(1,a,lift);
        assert(errors==before+1 && s->attempts==count);
        if(mode!=silent){
            assert(count==2 && s->accepted==1 && !a.pipe.armed() && s->inactive);
            if(mode==rebind){
                assert(gaokun_if0_accepted()==0 && b.pipe.armed()==1);
                b.packet(back);
                assert(gaokun_if0_accepted()==1 && b.c.stylus->attempts==1);
                newer=nullptr;
            }
        }else{
            assert(count==3 && s->accepted==2 && gaokun_if0_accepted()==2 && a.pipe.armed()==1);
            checkCall(2,a,lift);
        }
    }
    std::puts("PASS last mixed zero before silence, high byte, padding, stop/rebind inside rejection");
}
void lateZeroAfterRecontact(){
    IOService first,second;
    Aux a(first),b(second);
    assert(a.start());
    auto *s=a.c.stylus;
    a.packet(force);
    const auto before=errors;
    // Reject both submissions of the first zero. A new stroke completes
    // synchronously on rearm, before the original USB callback returns.
    s->reject=true;
    count=rejectAt=0;
    a.pipe.after=[](Pipe &pipe,unsigned slot){
        auto *old=static_cast<GaokunCoverIf *>(pipe.owner)->stylus;
        assert(old->attempts==3 && old->accepted==1);
        old->onSend=observe;
        pipe.complete(slot,back,11);
    };
    a.packet(lift);
    assert(s->attempts==4 && s->accepted==2 && count==1 && errors==before+2);
    checkCall(0,a,back);
    a.pipe.complete(0);
    assert(count==1 && a.pipe.armed()==1);
    // Raw IF0 has no capture timestamp. A newly received zero must pass
    // unchanged even when its bytes match the earlier rejected packet.
    a.packet(lift);
    checkCall(1,a,lift);
    a.packet(force);
    checkCall(2,a,force);
    assert(count==3 && gaokun_if0_accepted()==4);
    // No successful pressure history carries over to a new child. A late
    // zero from the old pipe must not enter either child's retry path.
    a.pipe.deferredAbort=true;
    assert(b.start());
    b.c.stylus->onSend=observe;
    rejectAt=4;
    b.packet(lift);
    a.packet(zero);
    checkCall(3,b,lift);
    assert(count==4 && b.c.stylus->attempts==1 && gaokun_if0_accepted()==0);
    b.packet(back);
    checkCall(4,b,back);
    assert(count==5 && gaokun_if0_accepted()==1 && errors==before+3);
    std::puts("PASS IF0 immediate recontact, fresh identical zero and isolated rebind history");
}
void sequence(){
    IOService bus;
    Aux a(bus);
    assert(a.start());
    auto *s=a.c.stylus;
    const unsigned before=errors;
    for(auto p:{force,lift,back,back,zero}){
        a.pipe.complete(0,p,11);
        assert(!std::memcmp(s->input->bytes,p,11));
    }
    assert(s->attempts==5 && s->accepted==5 && s->lastZero && gaokun_if0_accepted()==5);
    s->reject=true;
    a.packet(back);
    s->reject=false;
    a.packet(zero);
    assert(s->accepted==6 && s->lastZero && s->attempts==7);
    a.packet(force);
    s->reject=true;
    a.packet(zero);
    // Persistent rejection leaves the last accepted raw sample unchanged.
    assert(s->attempts==10 && gaokun_if0_accepted()==7 && !s->lastZero);
    s->reject=false;
    a.packet(back);
    assert(s->attempts==11 && s->accepted==8 && gaokun_if0_accepted()==8);
    assert(!std::memcmp(s->input->bytes,back,11) && errors==before+3);
    std::puts("PASS raw force/lift/recontact, repeats, rejected force and persistently rejected zero (bounded retry)");
}
void overtaken(){
    for(bool defer:{false,true}){
        IOService first,second;
        Aux a(first),b(second);
        newer=&b;
        a.pipe.deferredAbort=defer;
        a.pipe.after=[](Pipe &,unsigned){assert(newer->start());};
        assert(!a.start() && !a.iface.openedMock && a.c.stylus->inactive);
        if(defer)a.packet(force);
        assert(!a.pipe.armed() && a.c.refs==1 && !a.c.stylus->attempts);
        assert(gIf0Owner==&b.c && gIf0Ref==&b.iface && gaokun_if0_accepted()==0);
        b.packet(zero);
        assert(gaokun_if0_accepted()==1 && b.c.stylus->lastZero);
        newer=nullptr;
    }
    std::puts("PASS IF0 overtaken during submit, inline abort and deferred late success");
}
// The preceding owner has no live pressure stream. It must not pin
// IF0 controls to a disconnected physical cover when another one arrives.
bool controlRebind(unsigned mode){
    IOService first,second;
    Aux a(first),b(second);
    if(mode==0)a.pipe.failures=1;
    if(mode==1)a.iface.descriptorSize=0;
    assert(a.start());
    if(mode==2){
        a.packet(force);
        a.packet(zero);
        a.pipe.complete(0,nullptr,0,17);
    }
    assert(gaokun_if0_accepted()==-1 && gIf0Ref==&a.iface);
    b.pipe.failures=1;
    const bool started=b.start();
    const bool ok=started && gIf0Ref==&b.iface && gIf0Owner==&b.c &&
                  !a.pipe.armed() && !b.pipe.armed() && gaokun_if0_accepted()==-1 &&
                  boundDevice[1]==second.registryId;
    std::printf("%s control-only rebind %u: started=%d new_owner=%d\n",ok?"PASS":"FAIL",
                mode,started,gIf0Owner==&b.c);
    return ok;
}
bool replacement(unsigned mode){
    IOService first,second;
    Aux a(first),b(second);
    assert(a.start());
    a.packet(force);
    if(mode==0)b.pipe.failures=1;
    if(mode==1)b.pipe.after=[](Pipe &p,unsigned i){p.complete(i,nullptr,0,17);};
    if(mode==2)b.pipe.after=[](Pipe &p,unsigned i){p.complete(i,nullptr,65);};
    if(mode==3)b.pipe.after=[](Pipe &p,unsigned){static_cast<GaokunCoverIf *>(p.owner)->getProvider()->inactive=true;};
    if(mode==4)b.pipe.after=[](Pipe &p,unsigned i){p.complete(i,zero,sizeof zero);};
    if(mode==5)b.pipe.after=[](Pipe &p,unsigned i){p.complete(i);};
    const bool started=b.start();
    bool ok;
    if(mode<4){
        ok=!started && !b.iface.openedMock && !b.pipe.armed() && b.c.stylus->inactive &&
           a.pipe.armed()==1 && !a.c.stylus->inactive && gIf0Owner==&a.c && gIf0Ref==&a.iface;
        if(a.pipe.armed()){
            a.packet(lift);
            a.packet(back);
            a.packet(zero);
        }
        ok=ok && a.c.stylus->accepted==4 && a.c.stylus->lastZero && gaokun_if0_accepted()==4;
    }else{
        ok=started && b.pipe.armed()==1 && gIf0Owner==&b.c && a.c.stylus->inactive &&
           !a.pipe.armed() && b.c.stylus->accepted==unsigned(mode==4);
        b.packet(back);
        ok=ok && gaokun_if0_accepted()==(mode==4?2:1);
    }
    std::printf("%s IF0 replacement %u: started=%d old_armed=%u old_accepted=%u live_count=%d\n",
                ok?"PASS":"FAIL",mode,started,a.pipe.armed(),a.c.stylus->accepted,gaokun_if0_accepted());
    return ok;
}
}
int main(){
    bindingLock=IOLockAlloc();
    ready=1;
    silentRelease();
    lateZeroAfterRecontact();
    sequence();
    inactiveCompletion();
    fastRepeatedStrokes();
    tiedEvents();
    liftRebind();
    overtaken();
    unsigned failures=0;
    for(unsigned i=0;i<3;++i)if(!controlRebind(i))++failures;
    for(unsigned i=0;i<6;++i){
        if(!replacement(i))++failures;
        assert(!bound && !gIf0Owner && !gIf0Ref && !held && !objects && locks==1);
    }
    IOLockFree(bindingLock);
    assert(!locks);
    return int(failures);
}
