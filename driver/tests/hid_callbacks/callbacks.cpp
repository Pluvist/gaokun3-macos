// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "host.h"
#include "consumer.inc"

namespace {
// Synthetic FF0A collection as in bb4eecf:tests/pen_input_completion.py.
// All four LE16 samples are tested as a block. No tip/position inference.
constexpr uint8_t desc[]={6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
constexpr uint8_t pressure[]={0x55,7,9,1,0,2,0,3,0,4,0};
constexpr uint8_t zero[]={0x55,7,9,0,0,0,0,0,0,0,0};
constexpr uint8_t key[]={0,0,4,0,0,0,0,0};
constexpr uint8_t pad[29]={};
static_assert(sizeof(pressure)==gkpen::minBytes && sizeof(zero)==sizeof(pressure));
using C=GaokunCoverIf;
struct Device {
    IOService iface;
    Pipe usb;
    C c;
    bool started=false;
    Device(unsigned id,IOService &parent,bool valid=true){
        iface.number=id;
        iface.provider=&parent;
        iface.pipeRef=&usb;
        if(!id && valid){iface.descriptorData=desc;iface.descriptorSize=sizeof desc;}
    }
    void start(bool ok=true){
        assert(!started);
        started=c.start(&iface);
        assert(started==ok);
    }
    void stop(){
        if(started && c.opened)c.stop(&iface);
    }
    void wake(){c.retain();C::delayedWake(&c,0);}
    ~Device(){
        stop();
        assert(!iface.openedMock && !usb.armed() && c.refs==1 && !c.draining);
        if(c.hid)assert(c.hid->inactive && !c.hid->down && !c.hid->readyProperty);
        if(c.stylus)assert(c.stylus->inactive);
        c.free();
        assert(usb.refs==1 && iface.refs==1 && !held);
    }
};
void clean(){
    assert(!objects && locks==1 && !held && !bound && !gIf0Ref && !gIf2Owner);
}
unsigned checks=0,failures=0;
void property(const char *name,bool ok){
    ++checks;
    if(!ok)++failures;
    std::printf("%s %s\n",ok?"PASS":"FAIL",name);
}
void ordinary(){
    IOService parent;
    Device aux(0,parent),cover(2,parent);
    aux.start();cover.start();
    assert(bound==5 && aux.usb.armed()==1 && cover.usb.armed()==3);
    char stats[160]{};
    gaokun_cover_input_stats(stats,sizeof stats);
    assert(std::strstr(stats," id=a/b "));
    auto *s=aux.c.stylus;
    assert(s && aux.c.refs==2 && cover.c.refs==3);
    const auto reads=clockReads;
    ticks=0;
    aux.usb.complete(0,pressure,sizeof pressure);
    assert(s->accepted==1 && !s->lastZero && !std::memcmp(s->input->bytes,pressure,sizeof pressure));
    for(auto byte:aux.c.rxBuf[0]->bytes)assert(!byte);
    ticks=(uint64_t(UINT32_MAX)+37)*24000+23999;
    aux.usb.complete(0);
    aux.usb.complete(0,zero,sizeof zero-1);
    uint8_t other[64]={0x10};
    aux.usb.complete(0,other,sizeof other);
    assert(clockReads==reads && s->attempts==1 && !s->lastZero && !s->inactive);
    assert(!cover.c.hid->keyDowns && !cover.c.trackpad->frames);
    cover.usb.complete(0,pad,sizeof pad);
    assert(clockReads==reads+1 && cover.c.trackpad->ms==uint64_t(UINT32_MAX)+37);
    cover.usb.complete(1,key,sizeof key);
    assert(cover.c.hid->down && cover.c.hid->readyProperty);
    cover.wake();
    assert(aux.iface.idleCount==2 && aux.iface.refs==1);
    aux.usb.failures=1;
    aux.usb.complete(0,zero,sizeof zero);
    assert(s->accepted==2 && s->lastZero && s->inactive && !aux.usb.armed());
    assert(cover.c.hid->down && cover.c.hid->readyProperty);
    cover.usb.failures=3;
    cover.usb.complete(0,key,sizeof key);
    assert(cover.c.hid->down && cover.usb.armed()==2);
    cover.usb.complete(1);
    assert(!cover.c.hid->down && !cover.c.hid->readyProperty && bound==1);
}
void losses(){
    IOService parent;
    for(unsigned mode=0;mode<8;++mode){
        Device aux(0,parent,mode!=0);
        if(mode==1)aux.usb.failures=1;
        aux.start();
        auto *s=aux.c.stylus;
        if(mode==0){
            aux.usb.complete(0,pressure,sizeof pressure);
            assert(!s && aux.usb.armed()==1);
            continue;
        }
        if(mode==1){assert(s->inactive && !s->attempts && !aux.usb.armed());continue;}
        aux.usb.complete(0,pressure,sizeof pressure);
        if(mode==2)aux.usb.complete(0,nullptr,0,17);
        if(mode==3)aux.usb.complete(0,nullptr,65);
        if(mode==4){aux.usb.failures=1;aux.usb.complete(0);}
        if(mode==5){
            s->onSend=[](IOService *p){p->stop(p->getProvider());};
            aux.usb.complete(0,zero,sizeof zero);
        }
        if(mode==6){
            aux.usb.before=[](Pipe &p,unsigned){
                auto *c=static_cast<C *>(p.owner);
                c->stop(c->getProvider());
            };
            aux.usb.complete(0);
            assert(aux.usb.aborts==2);
        }
        if(mode==7){
            aux.usb.deferredAbort=true;
            aux.c.willTerminate(&aux.iface,0);
            aux.stop();
            assert(aux.c.refs==2);
            aux.usb.complete(0,zero,sizeof zero);
        }
        assert(s->inactive && !aux.usb.armed() && aux.c.refs==1);
        assert(s->accepted==(mode==5?2u:1u) && s->lastZero==(mode==5));
    }
    Device failed(2,parent);
    failed.usb.failures=3;
    failed.start(false);
    assert(!bound && !failed.usb.armed());
}
void queued(){
    IOService parent;
    Device aux(0,parent),cover(2,parent);
    aux.start();cover.start();
    aux.usb.after=[](Pipe &p,unsigned slot){p.complete(slot,zero,sizeof zero);};
    aux.usb.complete(0,pressure,sizeof pressure);
    assert(aux.c.stylus->accepted==2 && aux.c.stylus->lastZero && aux.c.refs==2);
    cover.usb.after=[](Pipe &p,unsigned slot){
        auto *c=static_cast<C *>(p.slots[slot].cb.owner);
        p.complete(slot^1,key,sizeof key);
        const uint8_t up[8]={};
        p.complete(slot,up,sizeof up);
        assert(c->pendingCount==2 && !c->hid->down);
    };
    cover.usb.complete(0,key,sizeof key);
    assert(cover.c.hid->keyDowns==2 && !cover.c.hid->down && cover.usb.armed()==3);
    cover.c.hid->onSend=[](IOService *p){p->stop(p->getProvider());};
    cover.usb.complete(1,key,sizeof key);
    assert(cover.c.hid->inactive && !cover.c.hid->down && !cover.usb.armed() && bound==1);
}
void handover(){
    IOService oldParent,newParent;
    Device old0(0,oldParent),old2(2,oldParent),new0(0,newParent),new2(2,newParent);
    old0.start();old2.start();
    auto *prev=old0.c.stylus;
    old0.usb.complete(0,pressure,sizeof pressure);
    auto *retained=copyAuxInterface(&old2.c);
    assert(retained==&old0.iface);
    old0.usb.deferredAbort=old2.usb.deferredAbort=true;
    new0.start();
    property("old IF0 pressure child retired at replacement",prev->inactive);
    old2.wake();
    property("old IF2 wake leaves a different USB device's IF0 alone",new0.iface.idleCount==1);
    new2.start();
    assert(!copyAuxInterface(&old2.c) && new0.c.stylus && !new0.c.stylus->accepted);
    new0.usb.complete(0,zero,sizeof zero);
    new2.usb.complete(0,key,sizeof key);
    old0.usb.complete(0,pressure,sizeof pressure);
    old2.usb.complete(0,key,sizeof key);
    property("late IF0 completion cannot publish or rearm",prev->accepted==1 && !old0.usb.armed());
    property("late IF2 completion cannot press a key or rearm",!old2.c.hid->keyDowns && !(old2.usb.armed()&1));
    old0.stop();old2.stop();
    old0.usb.abort();old2.usb.abort();
    assert(retained->refs==2);
    retained->release();
    assert(bound==5 && new0.c.stylus->accepted==1 && new0.c.stylus->lastZero && !new0.c.stylus->inactive);
    assert(new2.c.hid->down && new2.c.hid->readyProperty);
    new2.wake();
    assert(new0.iface.refs==1);
}
void earlyFailure(){
    IOService parent;
    Device aux(0,parent),cover(2,parent);
    aux.start();
    cover.usb.after=[](Pipe &p,unsigned slot){assert(slot==0);p.complete(slot,nullptr,0,17);};
    cover.start();
    assert(cover.usb.armed()==2 && cover.c.readMask==2);
    cover.usb.complete(1,key,sizeof key);
    assert(cover.c.hid->down && cover.c.hid->readyProperty);
    cover.wake();
    property("IF2 first completion fails before second submit, live slot keeps wake binding",
             bound==5 && aux.iface.idleCount==2);
}
Device *successor=nullptr;
void overlapping(){
    IOService first,second;
    for(unsigned mode=0;mode<2;++mode){
        Device old(0,first),next(0,second);
        old.start();
        successor=&next;
        if(mode==0){
            old.c.stylus->onSend=[](IOService *p){
                successor->start();
                successor->usb.complete(0,zero,sizeof zero);
                p->stop(p->getProvider()); // release must wait for handleReport
            };
        }else{
            old.usb.after=[](Pipe &pipe,unsigned slot){
                pipe.complete(slot,zero,sizeof zero); // queued behind current completion
                successor->start();
            };
        }
        old.usb.complete(0,pressure,sizeof pressure);
        if(mode==0){
            assert(old.c.stylus->inactive && old.c.stylus->accepted==1);
            assert(next.c.stylus->accepted==1 && next.c.stylus->lastZero);
        }else{
            property("IF0 replacement drops queued old reports after drainer returns",
                     old.c.stylus->inactive && old.c.stylus->accepted==1 && !old.usb.armed());
        }
        old.stop();
        assert(gIf0Ref==&next.iface && !next.c.stylus->inactive && next.usb.armed()==1);
        successor=nullptr;
    }
    Device old(2,first),rejected(2,second);
    old.start();
    old.usb.complete(1,key,sizeof key);
    rejected.usb.failures=3;
    rejected.start(false);
    property("unsuccessful IF2 activation preserves the working owner",
             gIf2Owner==&old.c && old.usb.armed()==3 && old.c.hid->down);
}
void descriptors(){
    // A valid synthetic consumer application taken from the pinned sheng
    // descriptor, then a fresh instance with no descriptor. No MCU assumptions.
    IOService first,second;
    Device failed(2,first),old(2,first),replacement(2,second);
    const uint8_t media[]={WN8030_CONSUMER_ID,0xe9,0};
    failed.iface.descriptorData=consumerFixture;
    failed.iface.descriptorSize=sizeof consumerFixture;
    failed.iface.descriptorStatus=17;
    failed.start();
    failed.usb.complete(0,media,sizeof media);
    property("IF2 ignores descriptor bytes returned alongside a failed request",!failed.c.hid->media);
    failed.stop();
    old.iface.descriptorData=consumerFixture;
    old.iface.descriptorSize=sizeof consumerFixture;
    old.start();
    old.usb.complete(0,media,sizeof media);
    assert(old.c.hid->media);
    old.stop();
    assert(!old.c.hid->media);
    replacement.start();
    replacement.usb.complete(0,media,sizeof media);
    property("IF2 reattach with descriptor failure does not consume stale report ID",
             !replacement.c.hid->media);
}
void rejectedRelease(){
    IOService parent;
    Device aux(0,parent);
    aux.start();
    auto *s=aux.c.stylus;
    aux.usb.complete(0,pressure,sizeof pressure);
    s->reject=true;
    unsigned before=errors;
    aux.usb.complete(0,zero,sizeof zero);
    // Both attempts failed. Keep the raw feed live without inventing a lift.
    assert(errors==before+2 && s->attempts==3 && s->accepted==1 && !s->lastZero);
    assert(!s->inactive && aux.usb.armed()==1);
    s->reject=false;
    aux.usb.complete(0,zero,sizeof zero);
    assert(s->accepted==2 && s->lastZero);
}
}
#include "integration.inc"
int main(){
    bindingLock=IOLockAlloc();
    for(auto run:{ordinary,losses,queued,rejectedRelease,handover,earlyFailure,overlapping,descriptors}){run();clean();}
    integration::run();
    clean();
    IOLockFree(bindingLock);
    assert(!locks);
    std::printf("%s: %u differential properties, %u unexpected. Lifetime, clock, report and abort assertions passed.\n",
                "HID callbacks",checks,failures);
    return failures?1:0;
}
