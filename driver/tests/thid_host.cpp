// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// Only bindPanel needs IOKit. Compile the full board header and the same
// generated PianoTouch router, descriptor and delivery used by the device.
struct OSString { const char *getCStringNoCopy(); void release(); };
struct IOService {
    static IOService *serviceMatching(const char *), *getMatchingServices(IOService *);
    IOService *getNextObject();
    OSString *copyProperty(const char *);
    bool setProperty(const char *, OSString *);
    void release();
};
#define OSDynamicCast(T,p) static_cast<T *>(p)
#define OSSafeReleaseNULL(p) do { if(p) (p)->release(); (p)=nullptr; } while(0)
#include "GaokunDigitizer.h"
#include "GaokunLidStandby.h"

GaokunTouchStats gTouch{};
using namespace pianotouch;

struct Sink {
    gaokun::Digitizer d{};
    unsigned calls=0, accepted=0, reject=0, cancels=0, lifts=0;
    uint8_t last[61]{};

    bool send(const uint8_t *b,unsigned len) {
        assert(len==sizeof(last) && b[0]==1);
        ++calls;
        if(reject) { --reject; return false; }
        ++accepted;
        for(unsigned i=0;i<10;++i) {
            const auto *p=b+1+6*i;
            assert(!p[1] || p[1]==i+1);
            if(!p[1]) assert(!p[0] && !le16(p+2) && !le16(p+4));
            else assert(p[0]==4 || p[0]==7 || p[0]==15);
            cancels+=p[0]==15;
            lifts+=p[0]==4;
        }
        memcpy(last,b,len);
        return true;
    }
    void frame(const NativeContact *c=nullptr,unsigned n=0,bool cancel=false) {
        d.update(c,n,cancel,[&](const uint8_t *b,unsigned len){return send(b,len);});
    }
    bool flush() {
        return d.delivery.flush([&](const uint8_t *b){return send(b,kScreenReportBytes);});
    }
    void check(unsigned i,unsigned flags,int x,int y) const {
        const auto *p=last+1+6*i;
        assert(p[0]==flags && p[1]==i+1);
        assert(le16(p+2)==x*32767/2559 && le16(p+4)==y*32767/1599);
    }
};

static void axesAndHold(bool panel) {
    Sink s;
    s.d.router.panelAxes=panel;
    NativeContact c{255,false,-1,1600,2560,-1};
    s.frame(&c,1);
    s.check(0,7,panel?2559:0,panel?0:1599);
    c={255,false,0,1599,2559,0}; // Same clamped positions.
    for(unsigned i=1;i<=120;++i) {
        s.frame(&c,1);
        assert(s.calls==1+i/8);
        assert(s.d.output.count==unsigned(i%8==0));
        s.check(0,7,panel?2559:0,panel?0:1599);
    }
    c.x=1;
    c.px=2558;
    s.frame(&c,1);
    assert(s.calls==17 && s.d.router.downs==1);
    s.check(0,7,panel?2558:1,panel?0:1599);
    s.frame();
    s.check(0,4,panel?2558:1,panel?0:1599);
    assert(s.lifts==1 && s.d.router.ups==1 && s.d.router.reports==s.calls);
}

static void tenFingers() {
    Sink s;
    NativeContact c[10];
    for(int i=0;i<10;++i)c[i]={uint8_t(i+1),false,i*200,i*100,0,0};
    s.frame(c,10);
    assert(s.d.router.maxFingers==10);
    for(unsigned i=0;i<5;++i) {
        const auto t=c[i]; c[i]=c[9-i]; c[9-i]=t;
    }
    s.frame(c,10);
    assert(s.calls==1);
    ++c[0].y;
    s.frame(c,10);
    assert(s.calls==2);
    for(int i=0;i<10;++i)s.check(i,7,i*200,i*100+(i==9));
    s.frame(c+1,9);
    s.check(9,4,1800,901);
    c[0]={10,false,5,6,0,0};
    s.frame(c,10);
    s.check(9,7,5,6);
    assert(s.d.router.downs==11 && s.d.router.ups==1);
    s.frame();
    assert(s.lifts==11 && nativeIdle(s.d.router));

    // I2C can introduce a different ID in the scan that releases a slot.
    // Its DOWN must not overwrite that UP or renumber the surviving tip.
    s.frame(c,2);
    s.frame(c+1,2);
    s.check(0,4,5,6);
    s.check(1,7,1600,800);
    s.check(2,7,1400,700);
    s.frame(c,3);
    s.check(0,7,5,6);
    s.check(1,7,1600,800);
    s.check(2,7,1400,700);
}

static void samePixelHandoff(bool stall) {
    Sink s;
    NativeContact c{3,false,110,220,0,0};
    s.frame(&c,1);
    for(unsigned i=0;i<6;++i)s.frame(&c,1);
    assert(s.calls==1 && s.d.stationary==6);
    c.id=4; // Same pixel, new track. Slot zero cannot be reused yet.
    s.frame(&c,1);
    assert(s.calls==2 && !s.d.stationary);
    s.check(0,4,110,220);
    s.check(1,7,110,220);
    s.frame(&c,1);
    assert(s.calls==2 && s.d.stationary==1);
    ++c.y; // The only moving tip is beyond a free slot.
    s.reject=1;
    s.frame(&c,1);
    assert(s.calls==4 && s.accepted==3 && s.lifts==1 && !s.d.stationary);
    s.check(1,7,110,221);

    s.reject=2; // The final UP and its immediate retry both failed.
    s.frame();
    assert(s.d.delivery.retry && s.d.recovering && s.lifts==1);
    if(stall) {
        s.reject=2;
        assert(!s.flush());
        s.frame(&c,1); // A fresh DOWN cannot overtake the pending UP.
        assert(s.d.delivery.retry && s.d.recovering && s.accepted==3);
        assert(s.flush());
        s.check(1,4,110,221);
    }
    // Either the worker drained the UP or submit must drain it first.
    s.frame(&c,1);
    assert(s.accepted==5 && s.lifts==2 && !s.last[8]);
    assert(!s.d.delivery.retry && !s.d.recovering && !s.d.stationary);
    s.check(0,7,110,221);
    s.frame(&c,1);
    assert(s.accepted==5 && s.d.stationary==1);
    s.frame(nullptr,0,true);
    assert(s.accepted==7 && s.cancels==1 && s.lifts==3);
    s.frame(&c,1);
    assert(s.accepted==8 && !s.d.stationary);
    s.check(0,7,110,221);
}

static void sparseHolds(bool addPalm) {
    // Keep every nonempty proper subset of ten tips, in reverse input order.
    // A new palm occupies an input entry but never claims a HID slot.
    NativeContact all[kScreenSlots]{};
    for(int i=0;i<int(kScreenSlots);++i)all[i]={uint8_t(i+1),false,0,0,i*200,i*100};
    for(unsigned mask=1;mask<(1u<<kScreenSlots)-1;++mask) {
        Sink s;
        s.d.router.panelAxes=true;
        s.frame(all,kScreenSlots);
        NativeContact keep[kScreenSlots]{};
        unsigned n=0;
        for(unsigned i=kScreenSlots;i>0;--i)
            if(mask & (1u<<(i-1)))keep[n++]=all[i-1];
        const auto lifted=kScreenSlots-n;
        if(addPalm)keep[n++]={255,true,0,0,0,0};
        s.frame(keep,n);
        assert(s.calls==2 && s.lifts==lifted);
        ++keep[0].x; // Unselected axis.
        s.frame(keep,n);
        assert(s.calls==2 && s.d.stationary==1 && !s.d.router.blocked);
        ++keep[0].py; // Last surviving slot in the comparison loop.
        s.frame(keep,n);
        assert(s.calls==3 && !s.d.stationary);
        s.check(keep[0].id-1,7,keep[0].px,keep[0].py);
        s.d.stationary=7; // Forced refresh at a pen policy transition.
        s.reject=1;
        s.frame(keep,n);
        assert(s.calls==5 && s.accepted==4 && !s.d.stationary && !s.d.recovering);
        s.frame();
        assert(s.lifts==kScreenSlots && s.d.router.reports==5 && nativeIdle(s.d.router));
    }
}

static void recovery() {
    Sink s;
    NativeContact c[]{ {6,false,17,19,0,0}, {1,false,0,9,0,0} };
    s.frame(c,2);
    ++c[0].x;
    s.reject=1;
    s.frame(c,2);
    assert(s.calls==3 && s.lifts==0);
    s.check(0,7,18,19);
    s.check(1,7,0,9);
    s.frame(c,2);
    assert(s.calls==3);
    s.reject=3; // Initial UP, immediate retry, first idle worker flush.
    s.frame();
    assert(s.d.delivery.retry && !s.flush() && s.flush());
    s.check(0,4,18,19);
    s.check(1,4,0,9);
    const auto calls=s.calls;
    assert(s.lifts==2 && s.flush() && s.calls==calls);

    s.reject=1; // Failed DOWN causes a precautionary lift, never two.
    s.frame(c,1);
    assert(s.lifts==3);
    s.frame();
    assert(s.lifts==3);
    s.frame(c,1);
    for(unsigned i=0;i<7;++i)s.frame(c,1);
    s.reject=2; // A failed heartbeat and retry still use the pinned lift.
    s.frame(c,1);
    s.check(0,4,18,19);
    s.frame(c,1);
    s.check(0,7,18,19);
}

static void lostMotion() {
    for(unsigned scenario=0;scenario<4;++scenario) {
        Sink s;
        NativeContact c[]{ {6,false,0,1599,0,0}, {1,false,2559,0,0,0} };
        s.frame(c,2);
        s.reject=3; // Move, retry, precautionary lift. Drain on next wakeup.
        ++c[0].x;
        s.frame(c,2);
        assert(s.d.delivery.retry && s.flush() && s.lifts==2);
        const auto before=s.accepted;
        NativeContact reversed[]{c[1],c[0]};
        if(scenario==0) {
            s.frame(reversed,2);
            s.check(0,7,1,1599);
            s.check(1,7,2559,0);
        } else if(scenario==1) {
            c[0].palm=true;
            s.frame(c,2);
            assert(s.d.router.blocked && s.accepted==before);
        } else if(scenario==2) {
            s.frame(c+1,1);
            assert(!s.last[2] && s.lifts==2);
            s.check(1,7,2559,0);
        } else {
            s.frame(nullptr,0,true);
            assert(s.accepted==before);
        }
        s.frame();
        assert(nativeIdle(s.d.router) && !s.d.delivery.retry);
        for(const auto &slot:s.d.delivery.slots)assert(!slot.contact);
    }
}

static void mixedRate() {
    Sink s;
    NativeContact c[]{ {6,false,0,1599,0,0}, {1,false,2559,0,0,0} };
    s.frame(c,2);
    assert(s.accepted==1);
    unsigned ticks=0, previous=0, maxGap=0;
    for(unsigned i=0;i<360;++i) {
        ticks+=i%90<30?2:1; // 30 scans at 60 Hz, then 60 at 120 Hz.
        if(i%23==10)continue; // Lost raw sample, no update.
        const auto before=s.accepted;
        s.frame(c,2);
        if(s.accepted==before)continue;
        if(ticks-previous>maxGap)maxGap=ticks-previous;
        previous=ticks;
        s.check(0,7,0,1599);
        s.check(1,7,2559,0);
    }
    assert(s.accepted==44 && maxGap==18);
    for(int i=0;i<160;++i) {
        c[0].x=(i&1)?0:1;
        c[0].y=(i&1)?1599:1598;
        if(i%19==0)s.reject=1;
        s.frame(c,2);
        s.check(0,7,c[0].x,c[0].y);
        s.check(1,7,2559,0);
    }
    assert(s.accepted==204 && s.lifts==0 && s.calls==213);
    s.frame();
    assert(s.lifts==2);
}

static void cancellation() {
    Sink s;
    NativeContact c[]{ {5,false,1,2,0,0}, {2,false,3,4,0,0} };
    s.frame(c,2);
    s.frame(c,2);
    c[0].palm=true;
    s.frame(c,2);
    assert(s.d.router.blocked && s.cancels==2 && s.lifts==2);
    c[0].palm=false;
    s.frame(c,2);
    assert(s.calls==3);
    s.frame();
    s.frame(c,2);
    gaokun_standby::TouchLidGate lid{};
    auto poll=[&](bool closed) {
        using gaokun_standby::TouchAction;
        s.flush();
        const auto action=lid.step(closed);
        if(action==TouchAction::Release)s.frame(nullptr,0,true);
        if(action==TouchAction::Pass)s.frame(c,2);
    };
    poll(true);
    poll(true);
    assert(s.cancels==4 && s.lifts==4 && s.calls==6);
    poll(false);
    s.check(0,7,1,2);
    s.check(1,7,3,4);
    c[1].id=5;
    s.frame(c,2);
    assert(s.cancels==6 && s.lifts==6);
    s.frame(c,1);
    NativeContact tooMany[11]{};
    for(unsigned i=0;i<11;++i)tooMany[i].id=uint8_t(i+1);
    s.frame(tooMany,11);
    assert(s.cancels==7 && s.lifts==7);
    s.frame(c,1);
    s.frame(nullptr,1);
    assert(s.cancels==8 && s.lifts==8);
}

int main() {
    axesAndHold(false);
    axesAndHold(true);
    tenFingers();
    samePixelHandoff(false);
    samePixelHandoff(true);
    sparseHolds(false);
    sparseHolds(true);
    recovery();
    lostMotion();
    mixedRate();
    cancellation();
    puts("PASS THID axes, stationary heartbeats, ten slots, recovery, palm and lid");
}
