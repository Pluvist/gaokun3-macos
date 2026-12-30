// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run with usb_keyboard.py. Synthetic input only, no device access.
#include <host.h>

namespace {
struct Keyboard {
    IOService iface;
    Pipe pipe;
    GaokunCoverIf driver;
    explicit Keyboard(IOService &bus) {
        iface.number=2;
        iface.provider=&bus;
        iface.pipeRef=&pipe;
    }
    void start(){assert(driver.start(&iface) && pipe.armed()==3);}
    void wake(){driver.retain();GaokunCoverIf::delayedWake(&driver,0);}
    ~Keyboard(){
        if(driver.opened)driver.stop(&iface);
        pipe.abort();
        assert(driver.refs==1 && !driver.draining && !iface.openedMock);
        driver.free();
        assert(iface.refs==1 && pipe.refs==1);
    }
};

unsigned cases=0,missedFirst=0,staleModifier=0,other=0,budget=0;
constexpr uint8_t up[8]={};

void replay(unsigned slot,bool tagged,unsigned mask,unsigned mode){
    IOService bus;
    Keyboard old(bus),fresh(bus);
    old.start();
    auto *previous=old.driver.hid;
    const uint8_t held[8]={uint8_t(mask),0,4};
    old.pipe.complete(slot,held,sizeof held);
    assert(previous->down && previous->readyProperty);
    old.pipe.deferredAbort=true;
    old.iface.inactive=true;
    old.pipe.complete(slot,nullptr,0,kIOReturnAborted);
    assert(!previous->down && !previous->readyProperty);
    fresh.start();
    fresh.wake(); // delayed wake housekeeping, not a physical sleep
    auto *h=fresh.driver.hid;
    uint8_t report[9]={2,uint8_t(mask),0,0,0,0,0,0,5};
    auto send=[&](){fresh.pipe.complete(slot,report+!tagged,tagged?9:8);};
    auto matches=[&](){return !std::memcmp(h->acceptedKey+1,report+1,8);};
    allocCalls=hidCalls=0;
    dropAlloc=(mode==1 || mode==7)?1:mode==3?3:0;
    rejectHid=(mode==4 || mode==7)?1:0;
    send();
    old.pipe.complete(slot^1,held,sizeof held); // late old USB read
    assert(!previous->down && !previous->readyProperty);
    if(mode==3 || mode==4 || mode==7){
        // Permanent allocation failure and rejected DOWN must be bounded.
        budget+=allocCalls!=(mode==4?1u:2u);
        other+=h->down || h->readyProperty || h->keyDowns || hidCalls!=(mode==3?0u:1u);
        dropAlloc=rejectHid=0;
        send();
        assert(h->down && h->readyProperty && matches());
    }else{
        missedFirst+=!h->readyProperty || !matches() || h->keyDowns!=1 ||
                     allocCalls!=(mode==1?2u:1u) || hidCalls!=1;
    }
    if(mode==2){
        // Only the modifier is lifted. The ordinary key remains held and
        // the device can stay silent until its next state change.
        report[1]=0;
        dropAlloc=1;
        allocCalls=hidCalls=0;
        send();
        staleModifier+=!matches() || !h->readyProperty || allocCalls!=2 || hidCalls!=1;
    }
    allocCalls=hidCalls=0;
    dropAlloc=mode==5?1:0;
    rejectHid=mode==6?1:0;
    fresh.pipe.complete(slot^1,up,sizeof up);
    other+=h->down || h->keyUps!=1 || allocCalls!=((mode==5 || mode==6)?2u:1u) ||
           hidCalls!=(mode==6?2u:1u) || dropAlloc || rejectHid || fresh.pipe.armed()!=3;
    ++cases;
}

// Interleave removal with either the failed allocation or the successful
// retry. A final all-up can hide an obsolete DOWN, so count accepted edges.
enum class Removal { UsbGone, Terminate, Stop, Replace, ChildGone };
Keyboard *retiring=nullptr,*successor=nullptr;
Removal removal;
unsigned transitions=0,unreached=0,obsolete=0,deadSink=0,extraAlloc=0;
constexpr uint8_t nextKey[8]={0,0,6};

void removeDuringAllocation(){
    auto &old=*retiring;
    switch(removal){
    case Removal::UsbGone: old.iface.inactive=true; break;
    case Removal::Terminate: old.driver.willTerminate(&old.iface,0); break;
    case Removal::Stop: old.driver.stop(&old.iface); break;
    case Removal::Replace:
        successor->start();
        successor->pipe.complete(1,nextKey,sizeof nextKey);
        break;
    case Removal::ChildGone: old.driver.hid->terminate(); break;
    }
}

void allocationRace(unsigned slot,bool tagged,unsigned when,Removal event){
    IOService bus;
    Keyboard old(bus),fresh(bus);
    old.start();
    old.wake();
    auto *h=old.driver.hid;
    retiring=&old;
    successor=&fresh;
    removal=event;
    allocCalls=hidCalls=0;
    dropAlloc=1;
    atAlloc=when;
    onAlloc=removeDuringAllocation;
    const unsigned before=staleReports;
    const uint8_t report[9]={2,0x81,0,4,5,6,7,8,9};
    old.pipe.complete(slot,report+!tagged,tagged?9:8);
    if(onAlloc){
        ++unreached;
        onAlloc=nullptr;
    }else{
        obsolete+=h->keyDowns!=0 || h->down || h->readyProperty;
        deadSink+=staleReports-before;
        // Old all-up and the successor's first report are counted separately.
        assert(h->keyUps==unsigned(event!=Removal::ChildGone));
        extraAlloc+=allocCalls!=when+h->keyUps+unsigned(event==Removal::Replace);
        if(event==Removal::Replace){
            auto *live=fresh.driver.hid;
            assert(gIf2Owner==&fresh.driver && live->keyDowns==1 && live->readyProperty &&
                   !std::memcmp(live->acceptedKey+1,nextKey,sizeof nextKey));
            fresh.pipe.complete(0,up,sizeof up);
            assert(!live->down && live->keyUps==1);
        }
    }
    retiring=successor=nullptr;
    ++transitions;
}

// A slot can complete synchronously while start() is arming the other one.
// A lift during allocation must remain queued behind the initial chord.
unsigned firstSlot=0,queued=0,badQueue=0;
bool hasId=false;
void duringArm(Pipe &pipe,unsigned slot){
    if(slot!=firstSlot){pipe.after=duringArm;return;}
    const uint8_t chord[9]={2,0x81,0,0,0,0,0,0,5};
    pipe.complete(slot,chord+!hasId,hasId?9:8);
}
void queuedLift(){
    successor->pipe.complete(firstSlot^1,up,sizeof up);
    assert(!successor->driver.hid->keyUps);
}
void queuedFirst(unsigned slot,bool tagged,unsigned when){
    IOService bus;
    Keyboard fresh(bus);
    firstSlot=slot;
    hasId=tagged;
    successor=&fresh;
    fresh.pipe.after=duringArm;
    allocCalls=hidCalls=0;
    dropAlloc=1;
    atAlloc=when;
    onAlloc=queuedLift;
    fresh.start();
    auto *h=fresh.driver.hid;
    badQueue+=onAlloc || h->keyDowns!=1 || h->keyUps!=1 || h->repeatedDowns ||
              h->down || !h->readyProperty || fresh.driver.pendingCount ||
              allocCalls!=3 || hidCalls!=2;
    onAlloc=nullptr;
    successor=nullptr;
    ++queued;
}
}

int main(){
    bindingLock=IOLockAlloc();
    for(unsigned mode=0;mode<8;++mode)for(unsigned slot:{0u,1u})
        for(bool tagged:{false,true})for(unsigned bit=0;bit<8;++bit){
            replay(slot,tagged,1u<<bit,mode);
            assert(!objects && locks==1 && !held && !inputHeld && !bound && !gIf2Owner && !staleReports);
        }
    for(unsigned slot:{0u,1u})for(bool tagged:{false,true})for(unsigned when:{1u,2u}){
        queuedFirst(slot,tagged,when);
        assert(!objects && locks==1 && !held && !inputHeld && !bound && !gIf2Owner && !staleReports);
    }
    for(auto event:{Removal::UsbGone,Removal::Terminate,Removal::Stop,Removal::Replace,Removal::ChildGone})
        for(unsigned slot:{0u,1u})for(bool tagged:{false,true})for(unsigned when:{1u,2u}){
            allocationRace(slot,tagged,when,event);
            assert(!objects && locks==1 && !held && !inputHeld && !bound && !gIf2Owner);
        }
    IOLockFree(bindingLock);
    std::printf("IF2 cases=%u missed_first=%u stale_modifier=%u budget=%u other=%u\n",
                cases,missedFirst,staleModifier,budget,other);
    std::printf("IF2 removal=%u unreached=%u obsolete_down=%u inactive_sink=%u extra_alloc=%u\n",
                transitions,unreached,obsolete,deadSink,extraAlloc);
    std::printf("IF2 queued=%u bad_queue=%u\n",queued,badQueue);
    return cases!=256 || missedFirst || staleModifier || budget || other ||
           transitions!=40 || unreached || obsolete || deadSink || extraAlloc || staleReports ||
           queued!=8 || badQueue;
}
