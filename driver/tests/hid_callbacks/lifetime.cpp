// SPDX-License-Identifier: BSD-2-Clause-Patent
// Artificial reports only. Use single-threaded reentry to reproduce real
// interleavings at external call boundaries, with non-recursive locks checked.
#define TEST_LIFETIME
#include "host.h"
#include "consumer.inc"
#include "GaokunLidStandby.h"
#include "../../board/gaokun3/osk/OskPolicy.h"
namespace {
using C=GaokunCoverIf;
constexpr uint8_t desc[]={6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
constexpr uint8_t key[]={0,0,4,0,0,0,0,0},media[]={0xe9,0};
constexpr uint8_t touch[29]={3,100,0,100,0};
constexpr uint8_t pressure[]={0x55,7,9,1,0,2,0,3,0,4,0};
constexpr uint8_t zero[]={0x55,7,9,0,0,0,0,0,0,0,0};
unsigned total=0,fail=0;
void check(const char *what,bool value){
    ++total;
    fail+=!value;
    std::printf("%s %s\n",value?"PASS":"FAIL",what);
}
struct Device {
    IOService iface;
    Pipe pipe;
    C c;
    Device(IOService &bus,unsigned number=2){
        iface.number=number;
        iface.pipeRef=&pipe;
        iface.provider=&bus;
        if(!number){iface.descriptorData=desc;iface.descriptorSize=sizeof desc;}
    }
    bool start(){return c.start(&iface);}
    void wake(){c.retain();C::delayedWake(&c,0);}
    void stop(){if(c.opened)c.stop(&iface);}
    ~Device(){
        stop();
        pipe.abort();
        assert(!c.opened && !iface.openedMock && !pipe.armed());
        assert(c.refs==1 && !c.draining && !held && !inputHeld);
        c.free();
        assert(pipe.refs==1 && iface.refs==1);
    }
};
Device *next=nullptr;

void oneSlotLoss(){
    IOService bus;
    for(unsigned mode=0;mode<2;++mode){
        Device d(bus);
        assert(d.start());
        d.pipe.complete(1,key,sizeof key);
        d.pipe.complete(0,media,sizeof media);
        d.pipe.complete(1,touch,sizeof touch);
        auto *h=d.c.hid;
        auto *pad=d.c.trackpad;
        assert(h->down && h->media && h->readyProperty && pad->downs==1);
        d.pipe.complete(0,nullptr,mode?65:0,mode?0:17);
        assert(d.pipe.armed()==2 && d.c.readMask==2 && bound==4);
        check(mode?"other read live after oversize, held inputs unchanged":
                   "other read live after completion error, held inputs unchanged",
              h->down && h->media && h->readyProperty && !h->keyUps && !h->mediaUps && !pad->ups);
        d.pipe.complete(1,nullptr,0,17);
        assert(!h->down && !h->media && !h->readyProperty && pad->ups==1 && !bound);
        unsigned before=d.iface.controls;
        d.wake();
        check(mode?"no delayed control after oversize then read loss":"no delayed control after both reads lost",
              before==d.iface.controls);
    }
}
void initialFailure(){
    IOService bus1,bus2;
    for(unsigned mode=0;mode<2;++mode){
        Device old(bus1),bad(bus2);
        assert(old.start());
        old.pipe.complete(1,key,sizeof key);
        bad.pipe.after=[](Pipe &p,unsigned i){
            assert(!i);
            p.complete(i,nullptr,0,17);
            p.after=[](Pipe &q,unsigned j){q.complete(j,nullptr,0,17);};
        };
        if(mode)bad.pipe.failures=2;
        bool accepted=bad.start();
        assert(!bad.pipe.armed());
        check(mode?"synchronous error then rejected submit preserves predecessor":
                   "both initial completions fail synchronously, predecessor retained",
              !accepted && gIf2Owner==&old.c && old.pipe.armed()==3 && !old.c.hid->inactive && old.c.hid->down);
    }
}
void queuedArm(){
    IOService bus;
    Device d(bus);
    d.pipe.after=[](Pipe &p,unsigned i){
        assert(!i);
        p.complete(i,nullptr,0,17);
        p.after=[](Pipe &q,unsigned j){q.complete(j,key,sizeof key);};
    };
    assert(d.start());
    check("queued failure before valid key keeps owner and emits no phantom UP",
          gIf2Owner==&d.c && d.c.hid->down && !d.c.hid->keyUps && d.pipe.armed()==2);
}
void packedStop(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    uint8_t pair[58]{};
    std::memcpy(pair,touch,sizeof touch);
    std::memcpy(pair+29,touch,sizeof touch);
    pair[29]=7; // a different hardware contact ID
    auto *pad=d.c.trackpad;
    unsigned cancels=cancelInInput;
    pad->onReport=[](IOService *c){c->stop(c->getProvider());};
    d.pipe.complete(0,pair,sizeof pair);
    assert(pad->inactive && !d.pipe.armed() && !bound && pad->ups==pad->downs);
    check("stop in first of two packed MT reports suppresses second press",pad->downs==1);
    check("USB cancellation outside MT inputLock",cancelInInput==cancels);
}
void splitStop(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    d.pipe.complete(1,touch,sizeof touch);
    auto *pad=d.c.trackpad;
    pad->onReport=[](IOService *c){c->stop(c->getProvider());};
    uint8_t another[29]={7,100,0,100,0};
    d.pipe.complete(0,another,sizeof another);
    check("stop inside synthetic lift suppresses the replacement touch",
          pad->inactive && pad->downs==1 && pad->ups==1);
}
void queuedStop(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    d.pipe.after=[](Pipe &p,unsigned i){
        auto *owner=static_cast<C *>(p.owner);
        p.complete(i^1u,key,sizeof key);
        p.complete(i,touch,sizeof touch);
        assert(owner->pendingCount==2);
        owner->willTerminate(owner->getProvider(),0);
    };
    d.pipe.complete(0,key,sizeof key);
    assert(!d.c.draining && !d.c.hid->down && !d.c.trackpad->reports);
    check("willTerminate withdraws IF2 before eventual stop",!bound && !gIf2Owner);
    d.stop();
    check("pending reports discarded and refs balanced after termination",
          !d.c.hid->keyDowns && !d.c.trackpad->reports && d.c.refs==1 && !d.c.pendingCount);
}
void newProvider(){
    IOService bus1,bus2;
    Device old(bus1),replacement(bus2);
    assert(old.start());
    next=&replacement;
    unsigned before=old.iface.controls;
    duringControl=[](IOService *,Request r){assert(r.request==0 && next->start());};
    old.wake();
    check("no old wake controls after replacement inside first request",
          old.iface.controls==before+1 && gIf2Owner==&replacement.c);
    next=nullptr;
}
void providerRemoval(){
    IOService bus;
    for(unsigned number:{0u,2u}){
        Device d(bus,number);
        assert(d.start());
        d.pipe.deferredAbort=true;
        d.iface.inactive=true;
        assert(d.c.willTerminate(&d.iface,0));
        bool defer=false;
        assert(d.c.didTerminate(&d.iface,0,&defer));
        const bool scheduled=!defer && d.c.stopQueued && !d.iface.openedMock && !d.c.opened;
        if(scheduled)d.c.stop(&d.iface);
        const auto attempts=d.pipe.attempts;
        d.pipe.abort();
        check(number?"IF2 provider removal queues stop before abort drains":
                     "IF0 provider removal queues stop before abort drains",
              scheduled && !bound && attempts==d.pipe.attempts && d.c.refs==1 &&
              (number?(d.c.hid->inactive && d.c.trackpad->inactive):d.c.stylus->inactive));
    }
}
void wakeIdentity(){
    IOService bus,another;
    for(unsigned k=0;k<4;++k){
        Device aux(k==1?another:bus,0),keyboard(bus);
        // Missing identifiers must fail closed for cross-interface requests.
        if(k==3)bus.registryId=0;
        assert(aux.start() && keyboard.start());
        const auto a=aux.iface.providerReads,b=keyboard.iface.providerReads;
        const auto before=aux.iface.idleCount;
        if(k==2){
            // IF0 may disappear after the keyboard request was submitted
            // and before either willTerminate callback is delivered.
            duringControl=[](IOService *,Request){
                gIf0Ref->inactive=true;
                gIf0Ref->provider=nullptr;
            };
        }
        keyboard.wake();
        check("delayed wake uses stable matching device identity without walking parents",
              aux.iface.providerReads==a && keyboard.iface.providerReads==b &&
              aux.iface.idleCount==before+unsigned(k==0));
    }
}
void auxTeardown(){
    IOService bus;
    Device aux(bus,0),keyboard(bus);
    assert(aux.start() && keyboard.start());
    aux.pipe.deferredAbort=true;
    aux.c.willTerminate(&aux.iface,0);
    auto idle=aux.iface.idleCount;
    keyboard.wake();
    check("IF0 willTerminate makes still-active provider unavailable for delayed wake",
          !gIf0Ref && aux.iface.idleCount==idle && bound==4);
    aux.stop();
    aux.pipe.complete(0,pressure,sizeof pressure);
    assert(!aux.c.stylus->attempts && aux.c.stylus->inactive && aux.c.refs==1);
}
void terminateAtStart(){
    IOService bus;
    Device d(bus,0);
    duringChildStart=[](IOService *c){c->willTerminate(c->getProvider(),0);};
    bool started=d.start();
    check("IF0 termination during child start prevents publication",
          !started && !gIf0Ref && !bound && !d.iface.openedMock && d.c.stylus->inactive);
}
void stopAtStart(){
    for(unsigned which:{0u,1u,2u}){
        IOService bus;
        Device live(bus,which?2:0),candidate(bus,which?2:0);
        assert(live.start());
        auto stop=[](IOService *c){
            c->willTerminate(c->getProvider(),0);
            c->stop(c->getProvider());
        };
        if(!which)duringChildStart=stop;
        if(which==1)duringPadStart=stop;
        if(which==2)duringKeyStart=stop;
        auto &d=candidate.c;
        const bool started=candidate.start();
        const bool gone=(!d.stylus || d.stylus->inactive) &&
            (!d.trackpad || d.trackpad->inactive) && (!d.hid || (d.hid->inactive && !d.hid->ledSink));
        const bool same=which ? gIf2Owner==&live.c : gIf0Owner==&live.c;
        check(!which?"stop inside stylus start":which==1?"stop inside trackpad start":"stop inside keyboard start",
              !started && !d.opened && !candidate.iface.openedMock && !candidate.pipe.attempts &&
              gone && same && !d.draining && !duringChildStart && !duringKeyStart && !duringPadStart);
    }
}
void pressureStats(){
    IOService bus;
    Device a(bus,0),b(bus,0);
    assert(gaokun_if0_accepted()==-1);
    assert(a.start() && gaokun_if0_accepted()==-1);
    ready=1;
    assert(gaokun_if0_accepted()==0);
    a.c.stylus->reject=true;
    a.pipe.complete(0,pressure,sizeof pressure);
    assert(gaokun_if0_accepted()==0);
    a.c.stylus->reject=false;
    a.pipe.complete(0,pressure,sizeof pressure);
    a.pipe.complete(0,zero,sizeof zero);
    assert(gaokun_if0_accepted()==2);
    a.pipe.deferredAbort=true;
    assert(b.start() && gaokun_if0_accepted()==0);
    a.pipe.complete(0,pressure,sizeof pressure);
    assert(gaokun_if0_accepted()==0);
    b.pipe.complete(0,pressure,sizeof pressure);
    assert(gaokun_if0_accepted()==1);
    b.pipe.complete(0,nullptr,0,17);
    check("only accepted pressure packets count for the live child",gaokun_if0_accepted()==-1);
    ready=0;
}
void inactiveChildren(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    d.pipe.complete(0,key,sizeof key);
    d.pipe.complete(1,touch,sizeof touch);
    auto before=staleReports;
    d.c.willTerminate(&d.iface,0);
    // Model termination phase 1 reaching the child services before parent stop.
    d.c.hid->terminate();
    d.c.trackpad->terminate();
    d.stop();
    check("parent stop skips already inactive keyboard and MT children",before==staleReports);
}
void inactivePadActivity(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    auto *pad=d.c.trackpad;
    d.pipe.complete(0,touch,sizeof touch);
    assert(pad->downs==1);
    pad->terminate(); // the keyboard and its shared pipe remain live
    const auto before=inputActivities,stale=staleReports;
    const auto last=pad->stream.lastMs;
    for(unsigned i=0;i<128;++i)d.pipe.complete(i&1,touch,sizeof touch);
    d.pipe.complete(1,key,sizeof key);
    assert(d.c.hid->keyDowns==1 && d.c.hid->readyProperty && d.pipe.armed()==3 &&
           d.pipe.attempts==132 && pad->reports==1 && staleReports==stale);
    std::printf("IF2 retired pad: activity=%u\n",inputActivities-before);
    check("retired MT child ignores ongoing scans while shared IF2 still delivers keys",
          inputActivities==before && pad->stream.lastMs==last);
}
void pressureReentry(){
    IOService bus1,bus2;
    Device old(bus1,0),fresh(bus2,0);
    assert(old.start());
    next=&fresh;
    old.pipe.after=[](Pipe &p,unsigned i){
        auto *c=static_cast<C *>(p.owner);
        p.complete(i,zero,sizeof zero);
        assert(c->pendingCount==1);
        assert(next->start());
        c->willTerminate(c->getProvider(),0);
        c->stop(c->getProvider());
    };
    old.pipe.complete(0,pressure,sizeof pressure);
    fresh.pipe.complete(0,zero,sizeof zero);
    check("queued zero dropped on IF0 retirement, next child receives only its own report",
          old.c.stylus->accepted==1 && old.c.stylus->inactive && fresh.c.stylus->accepted==1 &&
          fresh.c.stylus->lastZero && gIf0Ref==&fresh.iface && old.c.refs==1);
    next=nullptr;
}
void abortReentry(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    d.pipe.complete(0,key,sizeof key);
    unsigned before=staleReports;
    duringAbort=[](void *ctx){
        auto *self=static_cast<C *>(ctx);
        self->stop(self->getProvider());
    };
    d.stop();
    check("reentrant finalization during abort emits only one all-up",
          d.c.hid->keyUps==1 && !d.c.hid->down && staleReports==before);
}
constexpr uint8_t up[8]={},taggedUp[9]={2},taggedKey[9]={2,0,0,0,0,0,0,0,4};
void packedUnplug(){
    IOService bus;
    for(bool fallback:{false,true})for(bool unplug:{false,true})for(unsigned slot:{0u,1u}){
        Device d(bus);
        GaokunTrackpad::unavailable=fallback;
        assert(d.start());
        GaokunTrackpad::unavailable=false;
        auto *h=d.c.hid;
        auto *pad=d.c.trackpad;
        assert(bool(pad)!=fallback);
        d.pipe.complete(0,taggedKey,sizeof taggedKey);
        d.pipe.complete(1,media,sizeof media);
        auto remove=[](IOService *owner){owner->getProvider()->inactive=true;};
        if(unplug){
            if(pad)pad->onReport=remove;
            else h->onPointer=remove;
        }
        // Two scans in one completion. USB may disappear during the first
        // HID call, before the owning interface receives willTerminate.
        uint8_t pair[58]={};
        std::memcpy(pair,touch,sizeof touch);
        pair[28]=1;
        std::memcpy(pair+29,pair,29);
        if(pad)pair[29]=7; // new contact, click held
        else {pair[30]=200;pair[57]=0;} // physical UP with relative motion
        ticks=24000*100;
        d.pipe.complete(slot,pair,sizeof pair);
        if(unplug){
            assert(!bound && !gIf2Owner && !h->down && !h->media && !h->readyProperty);
            assert(h->keyUps==1 && h->mediaUps==1);
            std::printf("packed unplug slot=%u %s reports=%u downs=%u lifts=%u moves=%u\n",
                        slot,pad?"MT":"pointer",pad?pad->reports:h->pointerReports,
                        pad?pad->downs:0,pad?pad->ups:0,h->pointerMoves);
            if(pad)check("unplug during packed MT: one press, one final lift",
                         pad->downs==1 && pad->ups==1 && pad->reports==2 &&
                         !pad->stream.delivered.count() && !pad->stream.delivered.click);
            else check("unplug during packed pointer: neutral release without stale motion",
                       h->pointerReports==2 && !h->pointerHeld && !h->pointerMoves);
        }else{
            assert(gIf2Owner==&d.c && h->down && h->media && h->readyProperty);
            if(pad)assert(pad->downs==2 && pad->ups==1 && pad->stream.delivered.click);
            else assert(h->pointerReports==2 && !h->pointerHeld && h->pointerMoves==1);
        }
    }
}
void splitUnplug(){
    // One scan can produce a lift followed by a new press. Lose USB
    // between the two, with a late keyboard completion already queued.
    IOService bus;
    for(unsigned slot:{0u,1u})for(bool click:{false,true}){
        unsigned stale=0,unclean=0;
        for(unsigned n=1;n<=gkpad::slots;++n)for(bool unplug:{false,true}){
            Device d(bus);
            assert(d.start());
            auto *pad=d.c.trackpad;
            auto *h=d.c.hid;
            uint8_t scan[30]={7};
            for(unsigned i=0;i<n;++i)scan[1+5*i]=uint8_t(3+4*i);
            scan[29]=click;
            d.pipe.complete(slot,key,sizeof key);
            d.pipe.complete(slot^1,scan+1,29);
            assert(pad->downs==n && pad->stream.delivered.click==click);
            if(unplug)pad->onReport=[](IOService *owner){
                auto *c=static_cast<C *>(owner);
                auto *p=c->getProvider();
                p->inactive=true;
                p->pipeRef->complete(0,taggedKey,sizeof taggedKey);
                assert(c->draining && c->pendingCount==1 && !get(c->stopping));
                c->trackpad->rejectNeutral=1;
            };
            scan[1]=3+4*15;
            d.pipe.complete(slot,scan,sizeof scan);
            if(!unplug){
                assert(pad->downs==n+1 && pad->ups==1 && pad->reports==3 &&
                       pad->stream.delivered.count()==n && pad->stream.delivered.click==click);
                continue;
            }
            const bool residual=n>1 || click;
            stale+=pad->downs-n;
            unclean+=pad->ups!=n || pad->reports!=2u+unsigned(residual) ||
                     pad->rejectNeutral!=unsigned(!residual) || pad->stream.resync ||
                     pad->stream.delivered.count() || pad->stream.delivered.click;
            assert(!gIf2Owner && !bound && !d.c.pendingCount && d.c.coverReleased &&
                   h->keyDowns==1 && h->keyUps==1 && !h->down && !h->readyProperty);
        }
        std::printf("split unplug slot=%u click=%u stale=%u unclean=%u\n",slot,unsigned(click),stale,unclean);
        check("split MT: disconnect during synthetic lift blocks replacement and drains old keys",
              !stale && !unclean);
    }
}
void unplugBeforeFrame(){
    IOService bus;
    unsigned faults=0;
    for(unsigned rejects:{1u,3u}){
        Device d(bus);
        assert(d.start());
        auto *pad=d.c.trackpad;
        d.pipe.complete(0,touch,sizeof touch);
        const unsigned before=errors;
        pad->rejectNeutral=rejects;
        unplugAtActivity=&d.iface; // after coverGone(), before the first HID send
        d.pipe.complete(1,touch,sizeof touch);
        assert(!unplugAtActivity && !bound && d.c.coverReleased);
        const bool recovered=rejects==1;
        const unsigned attempts=rejects-pad->rejectNeutral+pad->ups;
        std::printf("early unplug rejects=%u neutral=%u reports=%u\n",rejects,attempts,pad->reports);
        faults+=attempts!=2 || pad->reports!=1u+unsigned(recovered) ||
                pad->ups!=unsigned(recovered) || errors-before!=(recovered?1u:2u) ||
                pad->stream.delivered.count()!=unsigned(!recovered);
    }
    check("early MT: no stale motion or double release retry before teardown",!faults);
}
void idleActivity(){
    IOService bus;
    Device old(bus),d(bus);
    assert(old.start());
    old.pipe.complete(0,touch,sizeof touch);
    old.pipe.deferredAbort=true;
    const unsigned before=inputActivities;
    old.stop();
    assert(old.c.trackpad->ups==1);
    unsigned synthetic=inputActivities-before;
    assert(d.start());
    auto *pad=d.c.trackpad;
    auto *h=d.c.hid;
    const unsigned start=inputActivities;
    // A changing scan clock and an advertised count do not imply activity.
    // Alternate empty, invalid, palm-only and packed scans at 125 Hz.
    constexpr unsigned transfers=4096;
    for(unsigned i=0;i<transfers;++i){
        uint8_t raw[58]{};
        gkpad::write16(raw+25,i*80);
        if(i%4==1){raw[0]=3;gkpad::write16(raw+1,1481);raw[27]=1;}
        if(i%4==2){raw[0]=2;raw[27]=1;}
        ticks+=8*24000;
        d.pipe.complete(i&1,raw,i%4==3?58:29);
    }
    assert(!pad->reports && !pad->stream.lastMs && !h->keyDowns &&
           d.pipe.attempts==transfers+2 && d.pipe.armed()==3 && d.iface.controls==2);
    const unsigned idle=inputActivities-start;
    // The first valid scan is the second in a pair, during delayed wake.
    // Its HID call queues the first key on the other USB slot.
    pad->onReport=[](IOService *owner){
        owner->getProvider()->pipeRef->complete(1,taggedKey,sizeof taggedKey);
    };
    duringControl=[](IOService *p,Request){
        uint8_t pair[58]{};
        std::memcpy(pair+29,touch,sizeof touch);
        pair[57]=1;
        p->pipeRef->complete(0,pair,sizeof pair);
    };
    const unsigned first=inputActivities;
    d.wake();
    old.pipe.complete(0,touch,sizeof touch);
    old.pipe.complete(1,taggedKey,sizeof taggedKey);
    assert(inputActivities==first+1 && pad->reports==1 && pad->downs==1 && pad->stream.delivered.click &&
           h->keyDowns==1 && h->readyProperty && !h->repeatedDowns && !d.c.pendingCount &&
           d.pipe.attempts==transfers+4 && d.pipe.armed()==3 && old.c.refs==1);
    d.pipe.complete(1,taggedUp,sizeof taggedUp);
    assert(h->keyUps==1 && !h->down);
    uint8_t empty[29]{},pair[58]{};
    pad->rejectNeutral=4;
    d.pipe.complete(0,empty,sizeof empty);
    assert(inputActivities==first+2 && pad->stream.resync && pad->rejectNeutral==2);
    const unsigned retry=inputActivities;
    d.pipe.complete(1,empty,sizeof empty);
    assert(pad->stream.resync && !pad->rejectNeutral);
    const unsigned retryOnly=inputActivities-retry;
    std::memcpy(pair,touch,sizeof touch);
    std::memcpy(pair+29,touch,sizeof touch);
    const unsigned resume=inputActivities;
    d.pipe.complete(0,pair,sizeof pair);
    assert(inputActivities==resume+1 && !pad->stream.resync && pad->reports==4 &&
           pad->downs==2 && pad->ups==1 && !pad->stream.delivered.click);
    const unsigned stop=inputActivities;
    d.stop();
    synthetic+=inputActivities-stop;
    std::printf("IF2 activity: idle=%u retry_only=%u teardown=%u\n",idle,retryOnly,synthetic);
    check("idle scans, resync-only retries and synthetic lifts leave the input clock alone",
          !idle && !retryOnly && !synthetic && pad->ups==2);
}
void resyncActivity(){
    IOService bus;
    unsigned releases=0,retries=0;
    for(unsigned slot:{0u,1u})for(unsigned reject:{0u,1u,2u}){
        Device d(bus);
        assert(d.start());
        auto *pad=d.c.trackpad;
        uint8_t down[29]={3,100,0,100,0},held[29]{},up[29]{};
        down[28]=held[28]=1;
        d.pipe.complete(slot,down,sizeof down);
        // Both attempts to lift the finger while retaining the physical
        // button fail. A later retry with the button still down stays quiet.
        pad->rejectActive=2;
        d.pipe.complete(slot^1,held,sizeof held);
        assert(!pad->rejectActive && pad->stream.resync && pad->stream.heldClick &&
               pad->reports==1 && pad->stream.delivered.click);
        pad->rejectActive=1;
        const auto heldRetry=inputActivities;
        d.pipe.complete(slot,held,sizeof held);
        retries+=inputActivities-heldRetry;
        assert(!pad->rejectActive && pad->stream.resync && pad->stream.heldClick);
        // Now the physical button is released for the first time.
        pad->rejectNeutral=reject;
        ticks+=uint64_t(60000)*24000;
        const auto first=inputActivities;
        d.pipe.complete(slot,up,sizeof up);
        releases+=inputActivities==first+1;
        assert(!pad->rejectNeutral && pad->stream.resync==(reject==2));
        const auto retry=inputActivities;
        if(reject==2)d.pipe.complete(slot^1,up,sizeof up);
        retries+=inputActivities-retry;
        assert(pad->reports==2 && pad->downs==1 && pad->ups==1 &&
               !pad->stream.resync && !pad->stream.delivered.click);
    }
    std::printf("IF2 resync: button_up_once=%u retry_only=%u\n",releases,retries);
    check("new button release during contact resync notifies once, subsequent retries stay quiet",
          releases==6 && !retries);
}
void idleAndRebind(){
    IOService bus;
    for(unsigned slot:{0u,1u})for(unsigned drops:{0u,1u,3u}){
        Device old(bus),fresh(bus),again(bus);
        assert(old.start());
        uint8_t drag[29]={3,100,0,100,0,7,200,0,200,0},idle[29]={};
        drag[28]=1;
        auto *h=old.c.hid;
        auto *pad=old.c.trackpad;
        old.pipe.complete(0,key,sizeof key);
        old.pipe.complete(1,media,sizeof media);
        old.pipe.complete(0,drag,sizeof drag);
        // Model a suspended transfer queue, not a platform power callback.
        // Elapsed time and an empty completion are not evidence of a lift.
        ticks+=uint64_t(24000)*60000;
        old.pipe.complete(slot);
        assert(h->down && h->media && h->readyProperty && pad->stream.delivered.click &&
               pad->stream.delivered.count()==2 && !pad->ups);
        old.pipe.complete(slot,nullptr,0,17);
        assert(old.pipe.armed()==(1u<<(slot^1)) && h->down && !pad->ups);
        h->rejectKeyUps=h->rejectMediaUps=pad->rejectNeutral=drops;
        const unsigned before=errors;
        old.pipe.complete(slot^1,taggedUp,sizeof taggedUp);
        const uint8_t mediaUp[2]={};
        old.pipe.complete(slot^1,mediaUp,sizeof mediaUp);
        old.pipe.complete(slot^1,idle,sizeof idle);
        const bool missed=drops>1;
        assert(errors-before==3*(missed?2:drops) && h->down==missed && h->media==missed &&
               pad->stream.resync==missed && pad->stream.delivered.click==missed &&
               pad->stream.delivered.count()==(missed?2u:0u));
        // The surviving read may never carry another report. Teardown must
        // finish any rejected releases before two same-device rebindings.
        old.pipe.deferredAbort=fresh.pipe.deferredAbort=true;
        old.c.willTerminate(&old.iface,0);
        assert(!h->down && !h->media && !h->readyProperty && pad->ups==2 &&
               !h->rejectKeyUps && !h->rejectMediaUps && !pad->rejectNeutral &&
               !pad->stream.delivered.count() && !pad->stream.delivered.click && !pad->stream.resync);
        assert(fresh.start());
        fresh.pipe.complete(0,taggedKey,sizeof taggedKey);
        fresh.pipe.complete(1,drag,sizeof drag);
        assert(again.start());
        auto *live=again.c.trackpad;
        assert(!again.c.hid->readyProperty && !live->stream.lastMs && !live->stream.resync);
        again.pipe.complete(0,key,sizeof key);
        again.pipe.complete(1,drag,sizeof drag);
        old.pipe.complete(slot^1,drag,sizeof drag);
        fresh.pipe.complete(0,up,sizeof up);
        fresh.pipe.complete(1,idle,sizeof idle);
        old.stop();fresh.stop();
        check("idle, slot loss, rejected lifts and duplicate same-device reconnect",
              old.c.refs==1 && fresh.c.refs==1 && !fresh.c.hid->down && !fresh.c.hid->readyProperty &&
              fresh.c.trackpad->ups==2 && gIf2Owner==&again.c && bound==4 && again.pipe.armed()==3 &&
              again.c.hid->readyProperty && again.c.hid->down && !again.c.hid->keyUps &&
              live->downs==2 && !live->ups && live->stream.delivered.click);
        again.stop();
        assert(!again.c.hid->down && !again.c.hid->readyProperty && live->ups==2 && !live->stream.delivered.click);
    }
}
void unplugBeforeNotification(){
    IOService bus;
    for(unsigned phase=0;phase<4;++phase)for(unsigned slot:{0u,1u}){
        Device d(bus),fresh(bus);
        assert(d.start());
        auto *h=d.c.hid;
        d.pipe.complete(0,key,sizeof key);
        d.pipe.complete(1,media,sizeof media);
        d.pipe.complete(0,touch,sizeof touch);
        assert(h->down && h->media && h->readyProperty && d.c.trackpad->downs==1);
        const auto attempts=d.pipe.attempts,controls=d.iface.controls;
        d.pipe.deferredAbort=true;
        // USB phase 1 can precede the client's willTerminate. Lose the
        // provider before completion, during rearm or inside HID dispatch.
        if(phase<2)d.iface.inactive=true;
        if(phase==2)d.pipe.after=[](Pipe &p,unsigned i){
            auto *c=static_cast<C *>(p.owner);
            c->getProvider()->inactive=true;
            p.complete(i^1u,taggedKey,sizeof taggedKey);
        };
        if(phase==3)h->onSend=[](IOService *p){p->getProvider()->inactive=true;};
        if(phase==1)d.pipe.complete(slot);
        else d.pipe.complete(slot,taggedKey,sizeof taggedKey);
        d.wake();
        ErhaiOskPolicy policy{};
        const auto fallback=erhai_osk_evaluate(&policy,h->readyProperty,0,false,false);
        check("inactive IF2 releases held keys before willTerminate, no stale rearm or wake",
              !h->down && !h->media && h->keyUps==1 && h->mediaUps==1 &&
              h->keyDowns==1+unsigned(phase==3) && d.c.trackpad->ups==1 && !gIf2Owner && !bound &&
              d.pipe.attempts==attempts+unsigned(phase>=2) && !d.pipe.aborts &&
              d.iface.controls==controls && fallback.action==ERHAI_OSK_SHOW);
        assert(fresh.start());
        fresh.pipe.complete(slot,key,sizeof key);
        // A late successful completion can beat the old client's abort.
        const auto submissions=d.pipe.attempts,downs=h->keyDowns;
        d.pipe.complete(phase==2?slot:slot^1u,taggedKey,sizeof taggedKey);
        assert(d.pipe.attempts==submissions && h->keyDowns==downs && !h->down);
        d.c.willTerminate(&d.iface,0);
        bool defer=false;
        d.c.didTerminate(&d.iface,0,&defer);
        d.c.stop(&d.iface);
        d.pipe.abort();
        assert(h->keyUps==1 && h->mediaUps==1 && d.c.refs==1 &&
               gIf2Owner==&fresh.c && fresh.c.hid->down && fresh.c.hid->readyProperty);
    }
}
void reopenInterface(){
    IOService bus;
    Device old(bus);
    PendingThread wake;
    deferThread=&wake;
    assert(old.start() && wake.entry);
    old.pipe.complete(0,key,sizeof key);
    old.pipe.deferredAbort=true;
    old.c.willTerminate(&old.iface,0);
    bool defer=false;
    old.c.didTerminate(&old.iface,0,&defer);
    assert(!old.iface.openedMock && old.c.stopQueued && !defer);
    // The provider stays active. Reopen it with a new pipe before old
    // stop, the retained wake and both old completions have run.
    Pipe pipe;
    old.iface.pipeRef=&pipe;
    C fresh;
    assert(fresh.start(&old.iface));
    pipe.complete(0,taggedKey,sizeof taggedKey);
    const auto controls=old.iface.controls;
    old.c.stop(&old.iface);
    wake.entry(wake.context,0);
    old.pipe.complete(1,up,sizeof up);
    old.pipe.complete(0,key,sizeof key);
    check("same IF2 reopen survives old stop, wake and both late completions",
          old.c.refs==1 && old.c.hid->keyUps==1 && !old.c.hid->down &&
          old.iface.openedMock && old.iface.controls==controls && gIf2Owner==&fresh &&
          fresh.hid->down && fresh.hid->readyProperty && pipe.armed()==3);
    pipe.complete(1,up,sizeof up);
    assert(fresh.hid->keyUps==1 && !fresh.hid->down);
    fresh.stop(&old.iface);
    assert(!old.iface.openedMock && fresh.refs==1 && !pipe.armed());
    fresh.free();
}
void lastInactiveRead(){
    IOService bus;
    for(bool failed:{false,true}){
        Device d(bus);
        assert(d.start());
        d.pipe.complete(0,key,sizeof key);
        d.pipe.complete(1,nullptr,0,17);
        d.iface.inactive=true;
        d.c.hid->rejectKeyUps=1;
        if(failed)d.pipe.complete(0,nullptr,0,18);
        else d.pipe.complete(0,taggedKey,sizeof taggedKey);
        check(failed?"inactive IF2 final error preserves exhaustion cleanup":
                     "inactive IF2 final success retires without resubmitting",
              !bound && !d.pipe.armed() && !d.pipe.aborts && d.c.refs==1 &&
              d.c.hid->inactive && d.c.trackpad->inactive && !d.c.hid->readyProperty &&
              d.c.hid->keyDowns==1 && d.c.hid->keyUps==1 && !d.c.hid->down &&
              (!failed || pipeError==18));
    }
}
// Cut the wake sequence inside each request, including IF0 SET_IDLE.
// Registry IDs are deliberately equal across the two interface pairs.
struct WakeSwap {
    Device &aux,&old,&newAux,&fresh;
    unsigned remaining;
    static inline WakeSwap *active=nullptr;
    static void interrupt(IOService *,Request){
        auto &s=*active;
        if(--s.remaining){duringControl=interrupt;return;}
        for(auto *d:{&s.aux,&s.old}){
            d->iface.inactive=true;
            d->c.willTerminate(&d->iface,0);
        }
        assert(s.newAux.start() && s.fresh.start());
        s.fresh.pipe.complete(0,taggedKey,sizeof taggedKey);
    }
};
void reconnectDuringWake(){
    IOService first,second;
    second.registryId=first.registryId;
    for(unsigned rejected:{1u,3u})for(unsigned cut=1;cut<=10;++cut){
        Device aux(first,0),old(first),newAux(second,0),fresh(second);
        assert(aux.start() && old.start());
        old.pipe.complete(0,key,sizeof key);
        old.pipe.complete(1,media,sizeof media);
        auto *h=old.c.hid;
        h->rejectKeyUps=h->rejectMediaUps=rejected;
        old.pipe.deferredAbort=aux.pipe.deferredAbort=true;
        const auto controls=old.iface.controls+aux.iface.controls,before=errors;
        WakeSwap swap{aux,old,newAux,fresh,cut};
        WakeSwap::active=&swap;
        duringControl=WakeSwap::interrupt;
        old.wake();
        WakeSwap::active=nullptr;
        assert(!duringControl && !swap.remaining);
        old.stop();
        aux.stop();
        old.pipe.complete(0,key,sizeof key);
        old.pipe.complete(1,up,sizeof up);
        aux.pipe.complete(0,pressure,sizeof pressure);
        const bool recovered=rejected==1;
        check(recovered?"wake replug retries final key/media lifts, same ID":
                        "wake replug bounds permanent lift rejection, same ID",
              old.iface.controls+aux.iface.controls==controls+cut &&
              fresh.iface.controls==2 && newAux.iface.controls==2 &&
              old.c.refs==1 && aux.c.refs==1 && h->inactive && !h->readyProperty &&
              h->keyUps==unsigned(recovered) && h->mediaUps==unsigned(recovered) &&
              h->down!=recovered && h->media!=recovered && errors-before==(recovered?2u:4u) &&
              gIf2Owner==&fresh.c && gIf0Owner==&newAux.c && bound==5 &&
              fresh.c.hid->readyProperty && fresh.c.hid->down && fresh.c.hid->keyDowns==1 &&
              !fresh.c.hid->keyUps && !newAux.c.stylus->accepted);
        fresh.wake();
        assert(fresh.iface.controls==11 && newAux.iface.controls==3);
        fresh.pipe.complete(1,up,sizeof up);
        assert(!fresh.c.hid->down && fresh.c.hid->keyUps==1);
    }
}
void mediaRelease(){
    IOService bus;
    for(bool tagged:{false,true})for(unsigned rejects:{1u,3u}){
        Device d(bus);
        if(tagged){
            d.iface.descriptorData=consumerFixture;
            d.iface.descriptorSize=sizeof consumerFixture;
        }
        assert(d.start());
        auto *h=d.c.hid;
        const uint8_t down[]={WN8030_CONSUMER_ID,0xe9,0},lift[]={WN8030_CONSUMER_ID,0,0};
        d.pipe.complete(0,key,sizeof key);
        d.pipe.complete(1,tagged?down:down+1,tagged?3:2);
        assert(h->media);
        h->rejectMediaUps=rejects;
        const auto before=errors,sent=keys;
        d.pipe.complete(0,tagged?lift:lift+1,tagged?3:2); // no subsequent packet
        const bool recovered=rejects==1;
        check("consumer lift retries once without changing keyboard readiness",
              h->media!=recovered && h->mediaUps==unsigned(recovered) &&
              h->rejectMediaUps==unsigned(!recovered) && keys-sent==unsigned(recovered) &&
              errors-before==(recovered?1u:2u) && h->readyProperty && h->down && d.pipe.armed()==3);
    }
}
void lateCover(){
    IOService first,second;
    for(unsigned slot:{0u,1u})for(bool wakeFirst:{false,true}){
        Device old(first),fresh(second);
        PendingThread wake;
        deferThread=&wake;
        assert(old.start() && !deferThread && wake.entry==C::delayedWake);
        auto *past=old.c.hid;
        old.pipe.complete(0,key,sizeof key);
        old.pipe.complete(1,media,sizeof media);
        old.pipe.deferredAbort=true;
        assert(fresh.start());
        auto *active=fresh.c.hid;
        fresh.pipe.complete(1,taggedKey,sizeof taggedKey);
        old.iface.inactive=true;
        old.c.willTerminate(&old.iface,0);
        bool defer=false;
        old.c.didTerminate(&old.iface,0,&defer);
        assert(old.c.stopQueued && !defer);
        old.c.stop(&old.iface);
        assert(old.c.refs==4 && old.pipe.armed()==3);
        const unsigned attempts=old.pipe.attempts,controls=old.iface.controls,before=staleReports;
        if(wakeFirst)wake.entry(wake.context,0);
        old.pipe.complete(slot,taggedUp,sizeof taggedUp);
        assert(active->down && !active->keyUps);
        old.pipe.complete(slot^1u,key,sizeof key);
        if(!wakeFirst)wake.entry(wake.context,0);
        fresh.pipe.complete(0,up,sizeof up);
        check("IF2 replay: late old UP/DOWN and retained wake after provider stop",
              old.c.refs==1 && !old.pipe.armed() && old.pipe.attempts==attempts &&
              old.iface.controls==controls && staleReports==before &&
              past->inactive && !past->down && !past->media && !past->readyProperty &&
              past->keyDowns==1 && past->keyUps==1 && past->mediaUps==1 &&
              gIf2Owner==&fresh.c && fresh.pipe.armed()==3 && active->readyProperty &&
              !active->down && active->keyDowns==1 && active->keyUps==1);
    }
}
void failureReattach(){
    IOService bus;
    for(unsigned failed:{0u,1u}){
        Device lost(bus),rejected(bus),fresh(bus);
        assert(lost.start());
        lost.pipe.complete(0,key,sizeof key);
        lost.pipe.complete(1,media,sizeof media);
        lost.pipe.complete(failed,nullptr,0,17);
        lost.pipe.failures=3;
        lost.pipe.complete(failed^1u);
        auto *h=lost.c.hid;
        assert(h->inactive && !h->down && !h->media && !h->readyProperty && !bound);
        lost.stop();
        rejected.pipe.failures=3;
        assert(!rejected.start() && !rejected.iface.openedMock && !gIf2Owner);
        fresh.pipe.after=[](Pipe &p,unsigned s){p.complete(s,taggedKey,sizeof taggedKey);};
        assert(fresh.start());
        auto *active=fresh.c.hid;
        assert(active->down && active->readyProperty && active->keyDowns==1);
        const auto before=lost.iface.controls+rejected.iface.controls;
        lost.wake();
        rejected.wake();
        fresh.pipe.complete(1,taggedUp,sizeof taggedUp);
        check("IF2 replay: both reads lost, failed attach, fresh first key and lift",
              gIf2Owner==&fresh.c && fresh.pipe.armed()==3 && !active->down &&
              active->keyDowns==1 && active->keyUps==1 && h->keyUps==1 && h->mediaUps==1 &&
              !rejected.c.hid->keyDowns && before==lost.iface.controls+rejected.iface.controls);
    }
}
// Lose the scroll lift, then stall inside the wheel send while both IF2
// slots complete. The disjoint tap must survive draining and a later rebind.
void fallbackQueuedTap(){
    IOService bus;
    unsigned missed=0;
    for(unsigned slot:{0u,1u}){
        Device old(bus),fresh(bus);
        GaokunTrackpad::unavailable=true;
        assert(old.start() && !old.c.trackpad);
        auto *h=old.c.hid;
        uint8_t two[29]={7,220,0,100,0,11,240,0,100,0},empty[29]={};
        two[27]=2;
        const auto attempts=old.pipe.attempts;
        for(unsigned i=0;i<128;++i){
            const auto reports=h->pointerReports;
            ticks+=8*24000;
            two[3]=two[8]=100;
            old.pipe.complete(slot,two,sizeof two);
            h->onPointer=[](IOService *owner){
                auto *c=static_cast<C *>(owner);
                auto *pipe=owner->getProvider()->pipeRef;
                pipe->complete(0); // no sample, not an all-up
                pipe->complete(1,touch,sizeof touch); // ID 0 replaces IDs 1 and 2
                assert(c->draining && c->pendingCount==2 && !pipe->armed());
                ticks+=(WN8030_POINTER_GAP_MS+1)*24000;
            };
            ticks+=8*24000;
            two[3]=two[8]=116;
            old.pipe.complete(slot^1u,two,sizeof two);
            assert(!h->onPointer && !old.c.pendingCount && old.pipe.armed()==3);
            assert(h->pointerReports==reports+1 && h->pointerMoves==i+1 && !h->pointerHeld);
            h->onPointer=[](IOService *owner){
                assert(static_cast<C *>(owner)->hid->pointerHeld);
            };
            ticks+=12*24000;
            old.pipe.complete(slot,empty,sizeof empty);
            missed+=h->onPointer || h->pointerReports!=reports+3;
            h->onPointer=nullptr;
            assert(!h->pointerHeld && h->pointerMoves==i+1);
        }
        assert(old.pipe.attempts==attempts+5*128);
        old.pipe.deferredAbort=true;
        old.iface.inactive=true;
        old.c.willTerminate(&old.iface,0);
        old.stop();
        assert(old.pipe.armed()==3 && fresh.start() && !fresh.c.trackpad);
        GaokunTrackpad::unavailable=false;
        const auto oldReads=old.pipe.attempts,oldReports=h->pointerReports,stale=staleReports;
        two[28]=1;
        old.pipe.complete(slot,two,sizeof two);
        old.pipe.complete(slot^1u,empty,sizeof empty);
        assert(old.pipe.attempts==oldReads && h->pointerReports==oldReports && staleReports==stale);
        auto *active=fresh.c.hid;
        const auto reads=fresh.pipe.attempts;
        for(unsigned j=0;j<64;++j)fresh.pipe.complete(j&1,empty,sizeof empty);
        assert(!active->pointerReports && fresh.pipe.attempts==reads+64);
        fresh.pipe.complete(slot,touch,sizeof touch);
        active->onPointer=[](IOService *owner){
            assert(static_cast<C *>(owner)->hid->pointerHeld);
        };
        ticks+=12*24000;
        fresh.pipe.complete(slot^1u,empty,sizeof empty);
        assert(!active->onPointer && active->pointerReports==2 && !active->pointerHeld && !active->pointerMoves);
        assert(!fresh.c.pendingCount && fresh.pipe.armed()==3 && gIf2Owner==&fresh.c);
    }
    std::printf("fallback IF2 queued taps=256 missed=%u\n",missed);
    check("fallback scroll to disjoint tap, two queued slots and late old completions",!missed);
}
void rapidKeys(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    auto *h=d.c.hid;
    const auto before=errors;
    for(unsigned i=0;i<1024;++i){
        // A lift and another press arrive before the original send returns.
        h->onSend=[](IOService *owner){
            auto *p=owner->getProvider()->pipeRef;
            p->complete(1,taggedUp,sizeof taggedUp);
            p->complete(0,taggedKey,sizeof taggedKey);
            assert(static_cast<C *>(owner)->pendingCount==2);
        };
        d.pipe.complete(i&1,key,sizeof key);
        assert(h->down && h->keyDowns==2*i+2 && h->keyUps==2*i+1);
        if(i%32==0)h->rejectKeyUps=1;
        d.pipe.complete(i&1,up,sizeof up);
        assert(!h->down && h->keyUps==2*i+2 && !h->rejectKeyUps);
    }
    check("IF2 replay: 2048 rapid presses and lifts with 32 transient UP failures",
          !h->repeatedDowns && h->keyDowns==2048 && h->keyUps==2048 && !h->down &&
          d.pipe.armed()==3 && !d.c.pendingCount && errors-before==32);
}
// EC edges schedule the simulated USB events. The board does not synthesize
// keyboard reports on a lid edge, and a closed lid need not imply removal.
void lidModifierReplay(){
    using gaokun_standby::ClamshellAction;
    enum Path { bounce, pause, inactive, terminate };
    unsigned cases=0,badHeld=0,badLift=0,badFirst=0;
    for(auto path:{bounce,pause,inactive,terminate})
    for(unsigned drops:{0u,1u})for(unsigned slot:{0u,1u})
    for(unsigned bit=0;bit<8;++bit)for(bool tagged:{false,true}){
        if(path<=pause && drops)continue;
        IOService oldBus,newBus;
        Device old(oldBus),fresh(newBus);
        gaokun_standby::LidDebounce lid;
        auto sample=[&](uint8_t raw,ClamshellAction edge){
            assert(lid.observeEc(0,raw)==edge);
            ticks+=uint64_t(gaokun_standby::kLidPollMs)*24000;
        };
        sample(2,ClamshellAction::None);
        assert(old.start());
        auto *h=old.c.hid;
        const uint8_t mod=uint8_t(1u<<bit);
        const uint8_t modifier[]={2,mod,0,0,0,0,0,0,0};
        const uint8_t chord[]={2,mod,0,4,5,6,7,8,9};
        auto send=[&](const uint8_t (&packet)[9]){
            old.pipe.complete(slot,packet+!tagged,sizeof packet-!tagged);
        };
        auto matches=[](GaokunBoardHid *hid,const uint8_t *packet){
            return hid->acceptedKey[0]==WN8030_KEYBOARD_ID &&
                   !std::memcmp(hid->acceptedKey+1,packet+1,8);
        };
        send(modifier);
        assert(h->down && !h->readyProperty);
        badHeld+=!matches(h,modifier);
        send(chord);
        assert(h->readyProperty);
        badHeld+=!matches(h,chord);
        send(modifier); // all six ordinary keys lifted, modifier still down
        sample(0,ClamshellAction::None);
        if(path!=bounce)sample(0,ClamshellAction::Closed);
        // No USB input during the pause. Neither an empty completion nor
        // a nine-byte packet with a foreign ID is a key release.
        if(path!=bounce)ticks+=24000*1600;
        old.pipe.complete(slot^1);
        const uint8_t unrelated[9]={3};
        old.pipe.complete(slot,unrelated,sizeof unrelated);
        assert(h->keyDowns==3 && !h->keyUps && h->readyProperty);
        badHeld+=!matches(h,modifier);
        if(lid.stableClosed && path>=inactive){
            old.pipe.deferredAbort=true;
            old.iface.inactive=true;
            h->rejectKeyUps=drops;
            if(path==terminate)old.c.willTerminate(&old.iface,0);
            else send(chord); // provider gone before the termination callback
            assert(!h->down && !h->readyProperty && h->keyUps==1 && !h->rejectKeyUps);
            badLift+=!matches(h,taggedUp);
            old.stop();
        }
        sample(2,ClamshellAction::None);
        if(path!=bounce)sample(2,ClamshellAction::Opened);
        assert(!lid.stableClosed);
        if(path>=inactive){
            // Queue the first new key before start returns, then let a stale
            // modified chord complete on the old pipe after the handover.
            fresh.pipe.after=[](Pipe &p,unsigned i){p.complete(i,taggedKey,sizeof taggedKey);};
            assert(fresh.start());
            old.pipe.complete(slot^1,chord,sizeof chord);
            assert(h->inactive && h->keyDowns==3 && h->keyUps==1 && gIf2Owner==&fresh.c);
        }else{
            // Same pipe, no intervening all-up. The next full snapshot
            // replaces the modifier even if the physical lift was missed.
            send(taggedKey);
        }
        Device &live=path>=inactive?fresh:old;
        auto *active=live.c.hid;
        assert(active->keyDowns==(path>=inactive?1u:4u) && active->readyProperty &&
               active->down && !active->keyUps && live.pipe.armed()==3);
        badFirst+=!matches(active,taggedKey);
        live.pipe.complete(slot^1,up,sizeof up);
        assert(!active->down && active->keyUps==1);
        badLift+=!matches(active,taggedUp);
        ++cases;
    }
    check("192 lid/IF2 schedules preserve each modifier and all six usages",cases==192 && !badHeld);
    check("pause or rebind: first key in slot six has no stale modifiers or usages",!badFirst);
    check("disconnect and final key lifts clear every HID payload byte",!badLift);
}
// A quick tap can be completely queued when the replacement starts. Read
// its payload inside the HID callback, before its lift overwrites the sample.
void queuedFirstChord(){
    IOService first,second;
    Device old(first),fresh(second);
    assert(old.start());
    static constexpr uint8_t chord[]={2,0x12,0,0x1b,0,0,0,0,0};
    static bool exact;
    exact=false;
    static auto inspect=[](IOService *owner){
        auto *live=static_cast<C *>(owner);
        auto *h=live->hid;
        assert(gIf2Owner==live && live->pendingCount==1 && h->keyDowns==1 && !h->keyUps);
        exact=h->acceptedKey[0]==WN8030_KEYBOARD_ID &&
              !std::memcmp(h->acceptedKey+1,chord+1,sizeof chord-1);
    };
    // Complete in reverse slot order before the new drainer can run.
    fresh.pipe.after=[](Pipe &p,unsigned slot){
        assert(slot==0);
        p.after=[](Pipe &both,unsigned last){
            assert(last==1 && both.armed()==3);
            auto *incoming=static_cast<C *>(both.owner);
            incoming->hid->rejectKeyUps=1;
            incoming->hid->onSend=inspect;
            both.complete(1,chord,sizeof chord);
            both.complete(0,up,sizeof up);
            assert(incoming->pendingCount==2 && !incoming->hid->keyDowns);
        };
    };
    next=&fresh;
    auto *past=old.c.hid;
    past->rejectKeyUps=1;
    const unsigned before=errors;
    past->onSend=[](IOService *owner){
        auto *c=static_cast<C *>(owner);
        // One old completion is queued behind the in-progress modifier.
        c->getProvider()->pipeRef->complete(1,key,sizeof key);
        c->getProvider()->inactive=true;
        assert(c->pendingCount==1 && c->draining);
        assert(next->start());
        assert(c->stopping && c->draining && c->hid->down && !c->hid->inactive);
    };
    const uint8_t modifier[8]={0x81};
    old.pipe.complete(0,modifier,sizeof modifier);
    next=nullptr;
    auto *live=fresh.c.hid;
    assert(!old.c.pendingCount && !old.pipe.armed() && old.c.refs==1 &&
           past->inactive && !past->down && !past->readyProperty && past->keyDowns==1 && past->keyUps==1);
    assert(gIf2Owner==&fresh.c && fresh.pipe.armed()==3 && !fresh.c.pendingCount &&
           live->keyDowns==1 && live->keyUps==1 && !live->down && !live->readyProperty &&
           !live->rejectKeyUps && !past->rejectKeyUps && errors-before==2);
    fresh.pipe.complete(0,key,sizeof key);
    assert(live->down && live->readyProperty && live->keyDowns==2);
    fresh.pipe.complete(1,up,sizeof up);
    check("queued first chord keeps both modifiers before its immediate lift",exact && !live->down && live->keyUps==2);
}
void oskExit(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    auto *h=d.c.hid;
    ErhaiOskPolicy policy{};
    unsigned requests=0;
    // Model notification delivery on the main queue. The policy must see
    // current readiness even if Assistive Control exited before a key arrived.
    auto evaluate=[&](bool enabled,unsigned external=0){
        return erhai_osk_evaluate(&policy,h->readyProperty,external,enabled,false);
    };
    assert(!erhai_osk_is_external_keyboard(false,0x12d1,0x10b8,"USB",1,6));
    assert(evaluate(false).action==ERHAI_OSK_SHOW);
    d.pipe.complete(0,up,sizeof up);
    const auto idleUps=h->keyUps; // count the explicit idle report separately
    assert(idleUps==1 && !h->readyProperty && !evaluate(true).hasKeyboard);
    assert(!gaokun_osk_login_sync(&requests,true,true,true)); // suspended but still present
    d.pipe.complete(1,taggedKey,sizeof taggedKey);
    assert(evaluate(true).action==ERHAI_OSK_HIDE);
    assert(!gaokun_osk_login_sync(&requests,true,!policy.lastHasKeyboard,false));
    assert(!requests && h->keyDowns==1 && h->down);
    d.c.willTerminate(&d.iface,0);
    const bool fallback=evaluate(false).action==ERHAI_OSK_SHOW;
    d.stop();
    assert(evaluate(true,1).hasKeyboard && !gaokun_osk_login_sync(&requests,true,!policy.lastHasKeyboard,false));
    assert(!evaluate(true).hasKeyboard);
    for(unsigned i=0;i<5;++i)assert(gaokun_osk_login_sync(&requests,true,!policy.lastHasKeyboard,false)==(i<3));
    check("IF2 replay: pending login helper exit, cover readiness and OSK recovery",
          fallback && requests==3 && !h->down && !h->readyProperty &&
          h->keyDowns==1 && h->keyUps==idleUps+1);
}
void unplugKeys(){
    for(bool nested:{false,true}){
        IOService bus;
        Device d(bus);
        assert(d.start());
        auto *h=d.c.hid;
        d.pipe.complete(1,media,sizeof media);
        d.pipe.deferredAbort=true;
        if(nested)h->onSend=[](IOService *p){
            p->willTerminate(p->getProvider(),0);
            assert(static_cast<C *>(p)->hid->down); // wait for handleReport to unwind
        };
        d.pipe.complete(0,key,sizeof key);
        if(!nested){
            assert(h->readyProperty);
            d.iface.inactive=true;
            d.c.willTerminate(&d.iface,0);
        }
        const bool released=!h->inactive && !h->readyProperty && !h->down && !h->media &&
                            h->keyUps==1 && h->mediaUps==1;
        // Removal may reach the keyboard child before parent stop.
        h->terminate();
        const unsigned before=staleReports;
        d.stop();
        d.pipe.abort();
        check(nested?"unplug inside key DOWN releases after dispatch, before stop":
                     "unplug releases keyboard and media before child termination",
              released && !bound && !gIf2Owner && before==staleReports && d.c.refs==1);
    }
}
void stopDuringUnplug(){
    IOService bus;
    Device d(bus);
    assert(d.start());
    auto *h=d.c.hid;
    d.pipe.complete(0,key,sizeof key);
    d.pipe.complete(1,media,sizeof media);
    h->onSend=[](IOService *p){
        auto *owner=static_cast<C *>(p);
        owner->stop(owner->getProvider());
        assert(!owner->hid->inactive && !held && !inputHeld);
    };
    d.c.willTerminate(&d.iface,0);
    check("stop reentered from unplug UP waits for both releases",
          !h->onSend && h->inactive && !h->readyProperty && !h->down && !h->media &&
          h->keyUps==1 && h->mediaUps==1 && !d.c.opened && !d.c.draining && d.c.refs==1);
}
void handoverRelease(){
    IOService first,second;
    for(unsigned rejects:{1u,3u}){
        Device old(first),candidate(second);
        assert(old.start());
        auto *h=old.c.hid;
        old.pipe.complete(0,key,sizeof key);
        old.pipe.complete(1,media,sizeof media);
        h->rejectKeyUps=h->rejectMediaUps=rejects;
        const unsigned before=errors;
        candidate.pipe.after=[](Pipe &p,unsigned i){
            const uint8_t firstKey[9]={2,0,0,5};
            p.complete(i,firstKey,sizeof firstKey);
        };
        assert(candidate.start());
        const auto controls=old.iface.controls;
        old.wake();
        old.stop();
        auto *fresh=candidate.c.hid;
        const bool once=rejects==1;
        check(once?"replacement retries rejected UPs, queued first key once":
                   "permanent UP rejection bounded to two attempts per report",
              h->inactive && !h->readyProperty && h->keyDowns==1 &&
              h->keyUps==unsigned(once) && h->mediaUps==unsigned(once) &&
              h->down==!once && h->media==!once && errors-before==(once?2u:4u) &&
              old.iface.controls==controls && gIf2Owner==&candidate.c &&
              fresh->keyDowns==1 && fresh->down && fresh->readyProperty && !fresh->keyUps);
    }
}
void deadKeyboardCandidate(){
    IOService first,second;
    for(bool delayed:{false,true}){
        Device old(first),candidate(second);
        assert(old.start());
        old.pipe.complete(1,key,sizeof key);
        candidate.pipe.deferredAbort=delayed;
        candidate.pipe.after=[](Pipe &p,unsigned i){
            p.complete(i,key,sizeof key); // queued while start still owns the drainer
            p.after=[](Pipe &q,unsigned){static_cast<C *>(q.owner)->hid->terminate();};
        };
        const unsigned before=staleReports;
        const bool started=candidate.start();
        const auto controls=candidate.iface.controls;
        candidate.wake();
        candidate.pipe.abort();
        check(delayed?"inactive keyboard cannot replace working IF2, deferred abort":
                      "inactive keyboard cannot replace working IF2, inline abort",
              !started && gIf2Owner==&old.c && old.c.hid->down && old.c.hid->readyProperty &&
              old.pipe.armed()==3 && !candidate.c.opened && candidate.c.refs==1 &&
              !candidate.c.hid->keyDowns && staleReports==before && candidate.iface.controls==controls);
    }
}
void inactiveCandidate(){
    IOService oldBus,newBus;
    for(bool delayed:{false,true}){
        Device current(oldBus),candidate(newBus);
        assert(current.start());
        current.pipe.complete(0,key,sizeof key);
        candidate.pipe.deferredAbort=delayed;
        candidate.pipe.after=[](Pipe &pipe,unsigned slot){
            assert(slot==0);
            // Both requests have been accepted. The provider enters phase 1
            // of termination before the child receives willTerminate.
            pipe.after=[](Pipe &p,unsigned s){
                assert(s==1);
                static_cast<C *>(p.owner)->getProvider()->inactive=true;
            };
        };
        const bool started=candidate.start();
        const unsigned attempts=candidate.pipe.attempts;
        if(candidate.pipe.armed()&1)candidate.pipe.complete(0,key,sizeof key);
        candidate.pipe.abort();
        check(delayed?"inactive IF2 before publication, late successful completion cannot rearm":
                      "inactive IF2 before publication, inline abort preserves previous keyboard",
              !started && !candidate.iface.openedMock && !candidate.c.hid->keyDowns &&
              candidate.pipe.attempts==attempts && candidate.c.refs==1 &&
              current.pipe.armed()==3 && current.c.hid->down && gIf2Owner==&current.c);
    }
    Device current(oldBus,0),candidate(newBus,0);
    assert(current.start());
    current.pipe.complete(0,pressure,sizeof pressure);
    duringChildStart=[](IOService *c){c->getProvider()->inactive=true;};
    const bool started=candidate.start();
    check("inactive IF0 during HID creation cannot evict the active pressure source",
          !started && !candidate.iface.openedMock && !candidate.pipe.attempts &&
          candidate.c.stylus->inactive && gIf0Ref==&current.iface &&
          !current.c.stylus->inactive && current.c.stylus->accepted==1);
}
void overtakenPressureStart(){
    IOService oldBus,newBus;
    for(bool nestedControl:{false,true})for(unsigned result=0;result<3;++result){
        Device earlier(oldBus,0),newer(newBus,0);
        next=&newer;
        static unsigned outcome;
        outcome=result;
        auto hook=+[](IOService *){
            if(outcome==2){
                duringChildStart=[](IOService *p){p->getProvider()->inactive=true;};
                assert(!next->start());
                return;
            }
            assert(next->start());
            next->pipe.complete(0,pressure,sizeof pressure);
            if(outcome==1)next->stop();
        };
        if(nestedControl){
            static auto startNext=hook;
            duringControl=[](IOService *p,Request r){assert(r.request==6);startNext(p);};
        }else duringChildStart=hook;
        const unsigned previous=errors;
        const bool started=earlier.start();
        if(result==2){
            check("unpublished IF0 cannot block an earlier start",
                  started && earlier.pipe.armed()==1 && gIf0Owner==&earlier.c &&
                  gIf0Ref==&earlier.iface && !newer.pipe.attempts);
        }else{
            const bool held=result==0;
            check("older pressure start cannot replace or resurrect a published IF0",
                  !started && !earlier.iface.openedMock && !earlier.pipe.attempts &&
                  earlier.iface.idleCount==unsigned(!nestedControl) && errors==previous &&
                  gIf0Owner==(held?&newer.c:nullptr) && gIf0Ref==(held?&newer.iface:nullptr) &&
                  newer.c.stylus->accepted==1 && newer.pipe.armed()==unsigned(held));
        }
        next=nullptr;
    }
}
void overtakenCoverStart(){
    IOService oldBus,newBus;
    for(bool late:{false,true})for(unsigned result=0;result<4;++result){
        Device earlier(oldBus),newer(newBus);
        static unsigned outcome;
        outcome=result;
        next=&newer;
        earlier.pipe.deferredAbort=late;
        earlier.pipe.after=[](Pipe &p,unsigned i){
            assert(i==0);
            p.after=[](Pipe &q,unsigned j){
                assert(j==1);
                q.complete(0,key,sizeof key); // queued until both submits return
                if(outcome==2){
                    next->pipe.failures=3;
                    assert(!next->start());
                }else if(outcome==3){
                    // B publishes with two empty completions, then loses both
                    // rearms during the initial drain. Its start returns false.
                    next->pipe.after=[](Pipe &r,unsigned s){
                        r.complete(s);
                        r.after=[](Pipe &u,unsigned v){u.complete(v);u.failures=3;};
                    };
                    assert(!next->start() && next->pipe.attempts==4);
                }else{
                    assert(next->start());
                    next->pipe.complete(1,key,sizeof key);
                    if(outcome==1)next->stop();
                }
            };
        };
        const unsigned before=errors;
        const bool started=earlier.start();
        auto *h=earlier.c.hid;
        if(result==2){
            check("unpublished IF2 preserves earlier queued key",
                  started && earlier.pipe.armed()==3 && gIf2Owner==&earlier.c &&
                  h->down && h->readyProperty && !h->keyUps && errors-before==3);
        }else{
            if(!started && earlier.pipe.armed())earlier.pipe.complete(1,key,sizeof key);
            const bool live=result==0;
            auto *winner=newer.c.hid;
            check("overtaken IF2 discards queued key before draining",
                  !started && !earlier.iface.openedMock && !earlier.pipe.armed() &&
                  earlier.pipe.attempts==2 && earlier.c.refs==1 && !h->keyDowns &&
                  h->inactive && h->keyUps==1 && !h->readyProperty &&
                  errors-before==(result==3?3u:0u) &&
                  gIf2Owner==(live?&newer.c:nullptr) && newer.pipe.armed()==(live?3u:0u) &&
                  winner->down==live && winner->readyProperty==live && winner->keyUps==unsigned(!live));
        }
        next=nullptr;
    }
}
void wakeDuringRelease(){
    IOService bus;
    Device aux(bus,0),d(bus);
    assert(aux.start() && d.start());
    d.pipe.complete(0,key,sizeof key);
    d.pipe.failures=3;
    d.pipe.complete(0);
    assert(d.c.readMask==2 && d.c.hid->down);
    auto controls=d.iface.controls,idles=aux.iface.idleCount;
    d.c.hid->onSend=[](IOService *p){
        // Interleave a previously scheduled worker with the first all-up.
        auto *owner=static_cast<C *>(p);
        assert(!owner->readMask);
        owner->retain();
        C::delayedWake(owner,0);
    };
    d.pipe.complete(1);
    check("no wake on either interface during all-up after final read loss",
          !d.c.hid->down && !d.c.hid->onSend && !gIf2Owner && bound==1 &&
          d.iface.controls==controls && aux.iface.idleCount==idles);
}
}
int main(){
    bindingLock=IOLockAlloc();
    for(auto test:{oneSlotLoss,initialFailure,queuedArm,packedStop,splitStop,queuedStop,newProvider,providerRemoval,auxTeardown,
                   terminateAtStart,stopAtStart,pressureStats,inactiveChildren,inactivePadActivity,pressureReentry,abortReentry,
                   packedUnplug,splitUnplug,unplugBeforeFrame,idleActivity,resyncActivity,idleAndRebind,unplugBeforeNotification,
                   reopenInterface,lastInactiveRead,reconnectDuringWake,
                   mediaRelease,lateCover,failureReattach,fallbackQueuedTap,rapidKeys,lidModifierReplay,queuedFirstChord,oskExit,
                   unplugKeys,stopDuringUnplug,handoverRelease,deadKeyboardCandidate,
                   inactiveCandidate,overtakenPressureStart,overtakenCoverStart,wakeIdentity,wakeDuringRelease}){
        test();
        assert(!objects && locks==1 && !held && !inputHeld && !bound && !gIf0Ref && !gIf2Owner);
    }
    unsigned bad=0;
    for(unsigned failed:{0u,1u})for(unsigned loss:{0u,1u,2u,3u}){
        IOService bus;
        Device aux(bus,0),d(bus),replacement(bus);
        assert(aux.start() && d.start());
        d.pipe.complete(0,key,sizeof key);
        d.pipe.complete(1,media,sizeof media);
        d.pipe.complete(0,touch,sizeof touch);
        aux.c.willTerminate(&aux.iface,0);
        d.pipe.failures=3;
        d.pipe.complete(failed);
        assert(d.c.hid->down && d.pipe.armed()==(1u<<(failed^1)));
        next=&replacement;
        auto controls=d.iface.controls, idle=aux.iface.idleCount;
        d.c.hid->onSend=[](IOService *p){
            auto *c=static_cast<C *>(p);
            c->retain();C::delayedWake(c,0);
            c->stop(c->getProvider());
            assert(next->start());
            next->pipe.complete(0,key,sizeof key);
        };
        const unsigned last=failed^1;
        if(loss==0)d.pipe.complete(last,nullptr,0,17);
        if(loss==1)d.pipe.complete(last,nullptr,65);
        if(loss==2)d.pipe.complete(last);
        if(loss==3)d.pipe.complete(last,key,sizeof key);
        aux.stop();
        assert(gIf2Owner==&replacement.c && replacement.c.hid->down && bound==4);
        auto *h=d.c.hid;
        bad+=h->keyUps!=1 || h->mediaUps!=1 || d.c.trackpad->ups!=1 || !h->inactive ||
             !d.c.trackpad->inactive || !aux.c.stylus->inactive || d.pipe.aborts ||
             d.iface.controls!=controls || aux.iface.idleCount!=idle || d.c.refs!=1;
        next=nullptr;
    }
    assert(!objects && locks==1 && !held && !inputHeld && !bound);
    check("replacement inside final HID release", !bad);
    IOLockFree(bindingLock);
    assert(!locks);
    std::printf("%s: %u/%u checks passed, %u unmet; object, retain and lock assertions passed.\n",
                "HID lifetime",total-fail,total,fail);
    return fail?1:0;
}
