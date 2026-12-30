// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run via tloop.py. One falling-edge latch, acknowledged at the beginning
// of a raw read. The frame returned is the one visible at that instant.
#define GK3_MAIN 1
#define GK3_NATIVE_TOUCH 1
#define GK3_BOOTARG_HOST 1
#include "GaokunBootArgs.h"
#include "GaokunLidStandby.h"
#include "GaokunTouchPointer.h"
#include "Himax/GaokunHimaxFilter.h"
#include "Himax/GaokunSpi.h"
#include "Himax/GaokunSpiRetry.h"
#include "Himax/GaokunTouchPitchPalm.h"
#include "Himax/GaokunGeniFrame.h"
#include "../display/GaokunPanelMode.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace pianotouch {
constexpr unsigned kScreenSlots=10;
struct NativeContact {uint8_t id;bool palm;int x,y,rawX,rawY;};
}
GaokunTouchStats gTouch{};
GaokunRuntimeRate gRuntimeRate{};
GaokunPanelHandoff gPanelHandoff{};
enum Mode { Idle, ClosedIdle, Drag, Tap, Late, Mixed, Reverse, Duplicate, ClosedDuplicate, Corrupt, Foreign, Interleaved, Quiet, Loss, PointerClock, ClockMotion, RetryPhase,
            I2cEmpty, I2cAlternating, I2cDrag, I2cFlushStop, I2cReadStop, I2cLid };
enum Noise { Silent, Alternating, Bursts, Sustained, SleepWake };
struct Trace {
    Mode mode;
    unsigned now, limit, period, edge, tap, sleeps, probes, solver, reads, acks;
    unsigned down, up, cancel, first, last, retries, reports, handoff, moves, worstLag;
    unsigned scan, received, missing, errors, sampleAt, latestEdge, delayOn, stopOnUp;
    bool latched, starting, held, retry, stuck, storm, unlatched;
    unsigned readUs, oversleepAt, rawAt[256];
    Noise noise;
    bool hover, gate, checking, expectedHigh, expectIdle;
    unsigned frames, renewals, clears, expectedClears, highFrames, idleAt, idleRead;
} t;
static bool i2cBoundary() {
    return t.mode==I2cFlushStop || t.mode==I2cReadStop || t.mode==I2cLid;
}

// First read is DOWN, second read is corrupt. Independently phase the
// following scan stream relative to the END of that corrupt transfer.
enum StaleFrame { DuplicateUntilEdge, BadUntilEdge, FourBad, StuckLow };
struct RetryTrace {
    unsigned period, phase, schedule, kind;
    unsigned end, retry, fresh, probes, sleeps, low;
    unsigned prevSleeps=0, prevProbes=0, opens=0, closes=0, reopened=0;
} rt;

static unsigned retryLateness(unsigned schedule,unsigned i) {
    // i=0 is the independent recovery sleep. Schedules 1 and 2 land
    // exactly 1 us before, or exactly on, the nominal guard deadline.
    constexpr unsigned jitter[][5]={
        {}, {500,5000,2999,500}, {500,5000,3000,500},
        {500,5000,2999,500,25000}
    };
    return schedule==4 ? 5000 : i<5 ? jitter[schedule][i] : 0;
}

// Keep the read start, pointer input and the actual HID dispatch separate.
// Cross 2^32 ms with a 24 MHz timebase so ticks and nanoseconds cannot alias.
struct ClockTrace {
    uint64_t epochUs=(1ULL<<32)*1000-10000;
    bool enabled, held;
    unsigned slowRead, reject, blocked, frames, sent, mismatches, worstUs;
    unsigned scanUs, maxErrorMs, maxHoldErrorMs, changes;
    unsigned fineGapUs, lastX;
    uint64_t prevMs, downMs, expectedDownMs;
} clk;

namespace ego_pen {
bool palmActive(){return false;}
bool recentForIdleHold(){return t.hover;}
#define EGO_PEN_HAS_STYLUS_NOISE_GATE 1
void setStylusNoiseHigh(bool high){
    t.gate=high;
    if(high)++t.renewals;
    else ++t.clears;
}
void setCascadeIdle(bool idle){
    if(t.checking) {
        // A successful request and the next two heartbeats override high
        // raw noise. Derive the expected gate from the injected trace.
        const bool asleep=t.idleAt && (!t.idleRead || t.reads-t.idleRead<=2);
        assert(idle==asleep);
        assert(t.gate==(t.expectedHigh && !asleep));
        if(t.noise!=SleepWake)assert(t.renewals==t.highFrames);
        t.checking=false;
    }
}
void forgetSlaveFrames(){}
}

void reset(Mode m,unsigned hz,unsigned end,unsigned period=0,unsigned tap=0) {
    t={};
    clk={};
    t.mode=m;
    t.limit=end;
    t.period=period;
    t.tap=tap;
    t.edge=tap ? tap : period;
    gTouch={};
    gTouch.ready=1;
    gRuntimeRate={};
    gRuntimeRate.state=hz;
}
void advance(unsigned us) {
    t.now+=us;
    while(t.edge && t.edge<=t.now) {
        t.latched=true;
        t.latestEdge=t.edge;
        ++t.scan;
        if(t.mode==Mixed && t.scan==2)t.period=8333;
        if(t.mode==ClockMotion && (t.scan==2 || t.scan==5)) {
            t.period=t.period==8333 ? 16666 : 8333;
            ++clk.changes;
        }
        if(t.mode==Reverse)t.period=(t.scan/12)%2 ? 8333 : 16667;
        t.edge+=t.period;
        if(!t.period || (t.tap && t.edge>t.tap+2*t.period))t.edge=0;
    }
    if(t.now>=t.limit)gTouch.ready=0;
}
uint64_t mach_absolute_time(){
    return clk.enabled ? (clk.epochUs+t.now)*24 : uint64_t(t.now)*1000;
}
void absolutetime_to_nanoseconds(uint64_t ticks,uint64_t *out){
    *out=clk.enabled ? ticks*1000/24 : ticks;
}
void IOSleep(unsigned ms){
    assert(ms);
    ++t.sleeps;
    // Delay the first sleep following the selected read, even if the
    // worker is still acquiring cadence and uses a shorter initial sleep.
    if(t.mode==Late && t.reads==t.delayOn){ms+=7;t.delayOn=0;}
    if((t.mode==Drag || t.mode==I2cDrag) && t.oversleepAt && t.reads==t.oversleepAt){ms+=5;t.oversleepAt=0;}
    if(t.mode==RetryPhase && t.reads==2) {
        assert(ms==1 && rt.sleeps<11);
        const unsigned i=rt.sleeps++;
        advance(1000+retryLateness(rt.schedule,i));
        if(!i)assert(gRuntimeRate.request(120));
        return;
    }
    advance(ms*1000);
}
void IOLog(const char *,...){}
static unsigned reopenAt;
uint32_t gaokun_ec_lid_recheck_ms(){
    if(reopenAt)return t.now+gaokun_standby::kLidPollMs*1000<reopenAt?125:16;
    return t.mode==ClosedIdle?125:16;
}
uint32_t gaokun_ec_is_lid_closed(){
    if(reopenAt)return t.now<reopenAt;
    return t.mode==ClosedIdle || (t.mode==ClosedDuplicate && t.now>=9000 && t.now<20000) ||
           (t.mode==I2cLid && t.now>=1800);
}
extern "C" bool PE_parse_boot_argn(const char *k,void *v,int n) {
    if(strcmp(k,"gaokun-touch-geni") && strcmp(k,"gk-pair"))return false;
    assert(n==sizeof(unsigned));
    *static_cast<unsigned *>(v)=!strcmp(k,"gk-pair")?3:1;
    return true;
}
bool gaokun_refresh_lost_touch(){
    if(t.mode!=Loss)return false;
    assert(t.held && t.retry && !t.retries && gRuntimeRate.claim(true)==60);
    t.handoff=t.now;
    gRuntimeRate.complete(60,4);
    return true;
}
void gaokun_refresh_idle(bool (*scan)(void *),void *arg){
    if(t.mode==RetryPhase)assert(!t.latched && !t.held && !t.retry && (rt.fresh || rt.reopened));
    const unsigned target=gRuntimeRate.claim();
    assert(!t.handoff && (target==120 || (clk.enabled && target==60)));
    t.handoff=t.now;
    if(target==120)assert(scan(arg));
    if(clk.enabled)advance(27000); // panel work after a checked post-switch scan
    gRuntimeRate.complete(target,0);
    if(t.mode==RetryPhase)gTouch.ready=0; // end only after a checked handoff
}
bool configurePanelWithRetry(unsigned){assert(false);return false;}
namespace gaokun {
bool openSpi(){
    if(t.mode==RetryPhase) {
        assert(rt.opens==rt.closes);
        if(rt.opens)assert(t.cancel==1 && t.now==t.last+100000 && !t.handoff);
        ++rt.opens;
    }
    gTouch.bus=3;
    return true;
}
void closeSpi(){
    if(t.mode==RetryPhase) {
        assert(rt.opens==rt.closes+1);
        if(!t.handoff)assert(t.cancel==1 && t.last==t.now && !t.up);
        ++rt.closes;
    }
}
void clearSpiContacts(){t.starting=false;}
bool geniIrqLatched(){return !t.unlatched;}
// This harness exercises the polled path. test_touch_recovery drives
// interrupt wake, controller idle and mailbox transfers independently.
bool geniIrqArmed(){return false;}
bool waitForGeniIrq(unsigned,bool (*)(void *),void *,bool &){assert(false);return false;}
bool geniFrameIdle(){return t.idleRead && t.reads-t.idleRead<=2;}
bool geniFrameQuiet(){return !t.starting && !t.held;}
GeniFrameMeta geniFrameMeta(){
    if(t.noise==Silent && t.mode!=Idle)return {};
    const unsigned i=t.frames++;
    const bool high=t.noise==Sustained || t.noise==SleepWake || (t.noise==Alternating && i%2) ||
                    (t.noise==Bursts && i%4>=2);
    if(!high && (!i || t.expectedHigh))++t.expectedClears;
    t.highFrames+=unsigned(high);
    t.expectedHigh=high;
    t.checking=true;
    GeniFrameMeta m{};
    if(t.noise==Silent)return m;
    m.stylusNoise=t.noise==SleepWake ? UINT16_MAX : high ? 3000 : 2999;
    m.noiseF0=i%2==0 ? 1500 : 1499;
    return m;
}
int requestEnterIdle(){
    assert(t.expectIdle && !t.hover && !t.idleAt);
    t.idleAt=t.now;
    if(t.noise==SleepWake) {
        t.idleRead=t.reads;
        t.edge=t.now+6000000;
        t.period=3000000;
    } else gTouch.ready=0; // stop at the mailbox boundary
    return 1;
}
int requestExitIdle(){assert(false);return 0;}
int requestFreqPoint(uint8_t){assert(false);return 0;}
int requestClearStatus(uint8_t){assert(false);return 0;}
bool geniPending(){++t.probes;return t.latched;}
void geniAckPending(){++t.acks;t.latched=false;}
bool geniStartingContact(){++t.solver;return t.starting;}
bool armRawScan120(){assert(false);return false;}
bool reprobeScan120(){assert(false);return false;}
bool restoreRawScan60(){return true;}
int sampleSpi(GkContact *c,bool dedupe) {
    const unsigned at=t.now;
    gTouch.scanStart=mach_absolute_time();
    clk.scanUs=at;
    const unsigned scan=t.scan;
    const unsigned lag=at-t.latestEdge;
    const bool pending=t.latched;
    t.latched=false;
    gTouch.rawUs=t.readUs?t.readUs:4300;
    if(t.mode==Drag || t.mode==Idle || t.mode==Tap || t.mode==RetryPhase) {
        assert(t.reads<256);
        t.rawAt[t.reads]=at;
    }
    if(t.reads+1==clk.slowRead)gTouch.rawUs=37700;
    if(clk.fineGapUs && !t.reads)gTouch.rawUs=clk.fineGapUs;
    advance(gTouch.rawUs);
    ++t.reads;
    if(t.mode==Corrupt && t.noise==Sustained) {
        if(t.reads==2)assert(t.gate);
        if(t.reads==3)assert(!t.gate && t.clears==1);
    }
    c[0]={160,230,1,false};
    if(t.mode==RetryPhase) {
        if(t.reads==1)return 1;
        if(rt.reopened) {
            assert(t.cancel==1 && !t.up && !t.held);
            return 0;
        }
        if(rt.fresh) {
            assert(t.up==1 && !t.held);
            return 0;
        }
        if(t.reads==7 && rt.kind==BadUntilEdge) {
            // A fifth consecutive error must cancel before resync. The first
            // checked scan on the new bus must not manufacture a normal UP.
            assert(t.cancel==1 && !t.up && !t.held && !dedupe && !t.handoff);
            assert(gTouch.recoveries==1 && rt.opens==2 && rt.closes==1);
            assert(at==t.last+100000 && scan>=2 && gRuntimeRate.pending());
            rt.reopened=at-rt.end;
            return 0;
        }
        assert(t.held && dedupe && !t.handoff && !t.cancel && !t.up);
        rt.low+=unsigned(pending);
        assert(gTouch.low==rt.low && gTouch.guardReads+rt.low==t.reads-1);
        if(t.reads==2) {
            assert(scan==1 && pending);
            rt.end=t.now;
            rt.probes=t.probes;
            t.edge=rt.end+rt.phase;
            t.period=rt.period;
            if(rt.kind==StuckLow)t.latched=true;
            return -2;
        }
        assert(gRuntimeRate.pending() && gRuntimeRate.hz()==60);
        if(t.reads==3) {
            rt.retry=at-rt.end;
            rt.probes=t.probes-rt.probes;
            assert(rt.probes==rt.sleeps && rt.sleeps>=1 && rt.sleeps<=11);
            if(rt.kind==StuckLow)assert(rt.sleeps==1 && pending);
        } else if(rt.kind!=DuplicateUntilEdge) {
            constexpr unsigned backoff[]={12000,20000,40000};
            assert(t.reads<=6 && at-t.rawAt[t.reads-2]==4300+backoff[t.reads-4]);
            // Timestamp equality alone cannot detect a polling storm or
            // a single long backoff silently split into many short sleeps.
            assert(t.sleeps==rt.prevSleeps+1);
            assert(t.probes==rt.prevProbes+1);
            if(rt.kind==StuckLow)assert(pending);
        }
        rt.prevSleeps=t.sleeps;
        rt.prevProbes=t.probes;
        if(rt.kind>=FourBad && t.reads<=5) {
            if(rt.kind==StuckLow)t.latched=true;
            return rt.kind==FourBad && t.reads%2 ? -1 : -2;
        }
        // Only the record present at CS assertion may release the tip.
        // Edges during this transfer are acknowledged by the next read.
        if(scan<2)return rt.kind==DuplicateUntilEdge ? kSpiDuplicate : -2;
        assert(pending || rt.kind==FourBad);
        rt.fresh=at-rt.end;
        return 0;
    }
    if(clk.fineGapUs) {
        // An IRQ arrived during the long read. The next scan starts immediately.
        if(t.reads==2)assert(at==clk.fineGapUs);
        c[0].x+=4*int(t.reads-1);
        return t.reads<=4;
    }
    if(t.mode==PointerClock)return t.reads==1 || t.reads==3;
    if(t.mode==ClockMotion) {
        c[0].x+=int(t.reads)*40;
        return t.reads<=7;
    }
    if(t.idleRead) {
        const unsigned phase=t.reads-t.idleRead;
        if(phase==1)assert(!t.gate && at==t.idleAt+6000000);
        if(phase==2) {
            assert(!t.gate && at>=t.idleAt+9000000 && lag<4000);
            t.sampleAt=t.edge=t.now+9000;
            t.period=16667;
        }
        if(phase==3){assert(!t.gate && lag<4000);return 1;}
        if(phase==5){assert(t.gate);return -2;}
        if(phase==6)assert(!t.gate); // corrupt scan cleared before retry
        if(phase==7){assert(t.gate);gTouch.ready=0;}
        return 0;
    }
    if(t.mode==Loss) {
        if(t.reads==1)return 1;
        if(t.reads==2){t.starting=true;return -3;}
        if(t.reads==3)assert(!t.starting && !t.retries && at==t.handoff);
        if(t.reads==4)assert(t.retries==1 && at==t.latestEdge);
        if(t.storm && t.reads>=4)assert(t.retries==t.reads-3 && lag==0);
        if(!t.storm && t.reads==5)assert(t.retries==3);
        return 0;
    }
    if(t.mode==Drag) {
        c[0].x+=int(t.reads);
        t.worstLag=at%t.period>t.worstLag?at%t.period:t.worstLag;
        return at<1000000U;
    }
    if(t.mode==Reverse) {
        if(!scan || scan>48)return 0;
        if(t.sampleAt==scan)return kSpiDuplicate;
        t.missing+=scan-t.sampleAt-1;
        t.sampleAt=scan;
        if(lag>t.worstLag)t.worstLag=lag;
        // Reverse direction at both edges and permute input order on every scan.
        const int x=int((scan-1)%6);
        const int px=(x<3?x:5-x)*8;
        c[scan%2]={px,1599,9,false};
        c[1-scan%2]={2559-px,0,2,false};
        return 2;
    }
    if(t.mode==Tap || t.mode==Late || t.mode==Mixed) {
        // A two-scan contact needs both records. A worker that misses
        // the first sees the second as a start, then an empty scan.
        const bool present=at>=t.tap && at<t.tap+2*t.period;
        if(t.starting && present && at<t.tap+t.period) {
            assert(dedupe);
            return kSpiDuplicate;
        }
        const bool down=t.starting && present;
        t.starting=present && !down;
        return down;
    }
    if(t.mode==Idle || t.mode==ClosedIdle)return 0;
    if(t.reads==2) {
        assert(dedupe);
        if(t.mode==Corrupt)return -2;
        return kSpiDuplicate;
    }
    return t.reads==1 || (t.mode==ClosedDuplicate && t.reads==3);
}
int sampleSpiFirst(GkContact *c,uint16_t *){return sampleSpi(c);}
int sampleScan120(GkContact *c,bool d){return sampleSpi(c,d);}
}

void gaokun_input_activity(){}
struct PointerProbe : gaokun::TouchPointer {
    template<class Send>
    void frame(unsigned n,const int *ids,const int *xs,const int *ys,
               uint64_t ms,bool cancel,const Send &send,unsigned palms) {
        const unsigned origin=cancel || t.mode==Interleaved ? t.now : clk.scanUs;
        const uint64_t expected=(clk.epochUs+origin)/1000;
        assert(clk.enabled && ms>=clk.prevMs && ms<=(clk.epochUs+t.now)/1000);
        clk.prevMs=ms;
        ++clk.frames;
        if(ms!=expected) {
            ++clk.mismatches;
            const auto error=ms>expected ? ms-expected : expected-ms;
            if(error>clk.maxErrorMs)clk.maxErrorMs=unsigned(error);
        }
        if(n && !clk.held) {
            clk.downMs=ms;
            clk.expectedDownMs=expected;
        }
        clk.held=n!=0;
        gaokun::TouchPointer::frame(n,ids,xs,ys,ms,cancel,send,palms);
        if(!n) {
            assert(gTouch.heldMs==ms-clk.downMs);
            const uint64_t span=expected-clk.expectedDownMs;
            const auto error=span>gTouch.heldMs ? span-gTouch.heldMs : gTouch.heldMs-span;
            if(error>clk.maxHoldErrorMs)clk.maxHoldErrorMs=unsigned(error);
        }
    }
};

struct GaokunTouch {
    PointerProbe pointer{};
    uint8_t last=0;
    bool native=true;
    bool send(const uint8_t *bytes,unsigned len) {
        assert(clk.enabled && len==pianotouch::kPointerBytes && bytes[0]<=1);
        if(!bytes[0] && last && clk.reject) { --clk.reject;return false; }
        if(!bytes[0] && last && clk.blocked) {
            advance(clk.blocked);
            clk.blocked=0;
        }
        if(bytes[0] && !last) {
            ++t.down;
            if(t.mode!=Interleaved) {
                const unsigned lag=t.now-clk.scanUs;
                if(lag>clk.worstUs)clk.worstUs=lag;
            }
        }
        if(!bytes[0] && last) {
            ++t.up;
            if(i2cBoundary())t.last=t.now;
            // Stop during the successful flush of an UP rejected twice.
            if(t.mode==I2cFlushStop)GaokunTouchStats::set(gTouch.ready,0);
        }
        clk.lastX=bytes[1]+256U*bytes[2];
        ++clk.sent;
        last=bytes[0];
        return true;
    }
    bool flushRelease(){
        if(!native)return pointer.flushRelease([this](const uint8_t *b,unsigned n){return send(b,n);});
        if(t.retry) {
            ++t.retries;
            if(t.stopOnUp==2)gTouch.ready=0;
            if(t.mode==Loss) {
                // The initial cancellation and its immediate retry already failed.
                if(t.storm || t.retries==1){t.latched=true;t.latestEdge=t.now;}
                if(t.stuck || t.retries<=2)return false;
                assert(t.reads==4);
            }
            t.held=false;t.retry=false;
        }
        return !t.retry;
    }
    bool isNative() const{return native;}
    bool keepHeldTip(int) const { assert(false); return false; } // No HX misses in this fixture.
    void direct(const pianotouch::NativeContact *c,unsigned n,bool cancel,bool=false) {
        if(t.mode==I2cDrag && n) {
            assert(n==1 && c[0].id==1 && c[0].x>int(t.received));
            t.received=unsigned(c[0].x);
        }
        if(t.mode==Reverse && n) {
            constexpr int path[]={0,8,16,16,8,0};
            const int x=path[t.received++%6];
            assert(n==2 && c[0].id!=c[1].id);
            for(unsigned i=0;i<n;++i) {
                const bool left=c[i].id==9;
                if((!left && c[i].id!=2) || c[i].x!=(left?x:2559-x) ||
                   c[i].y!=(left?1599:0) || c[i].palm)++t.errors;
            }
        }
        if(n && !t.held) {
            if(!t.down)t.first=t.now;
            ++t.down;
            t.held=true;
        } else if(n) {
            ++t.moves;
        } else if(t.held) {
            t.last=t.now;
            if(cancel)++t.cancel;
            else ++t.up;
            if(t.stopOnUp && !cancel) {
                t.retry=true;
                if(t.stopOnUp==1)gTouch.ready=0;
            } else if(cancel && (t.mode==ClosedDuplicate || t.mode==Loss))t.retry=true;
            else t.held=false;
        }
    }
#include "pointer.inc"
    bool routedTip() const {return native;}
    void reportSpi(bool=false){++t.reports;}
    void release(){}
} hid;
GaokunTouch *publishHid(){return &hid;}

struct BitField {unsigned offset=0,maxVal=4096;bool valid=false;};
struct Layout {struct Slot {BitField tip,conf,id,x,y;} slots[5];unsigned reportId=1;} g_layout;
unsigned extractBits(const uint8_t *b,unsigned n,const BitField &field) {
    assert(field.offset<n);
    return b[field.offset];
}
constexpr unsigned kTouchAddr=0x4f;
struct I2c {
    unsigned lastSleep=0, consecutive=0, longest=0;
    bool intLow(){
        if(i2cBoundary())return t.reads<6;
        if(t.mode==I2cEmpty || t.mode==I2cAlternating)return t.now<100000;
        if(t.mode==I2cDrag)return t.reads<9 && (t.now<6000 || t.now>=11000);
        return t.mode!=Quiet && (t.mode!=Interleaved || t.reads<3);
    }
    int xferRead(unsigned,uint8_t *b,unsigned n) {
        assert(n==44);
        std::memset(b,0,n);
        b[0]=44;
        if(i2cBoundary()) {
            // Four moving contacts, lift, then a fresh contact.
            b[2]=1;
            b[3]=t.reads!=4;
            b[8]=t.reads<4?60*(t.reads+1):20;
        } else if(t.mode==I2cEmpty || t.mode==I2cAlternating || t.mode==I2cDrag) {
            if(lastSleep!=t.sleeps)consecutive=0;
            lastSleep=t.sleeps;
            if(++consecutive>longest)longest=consecutive;
            // Hold INT low across four reports, with a foreign ID on the
            // boundary. Its queued successor must be read without sleeping.
            const bool drag=t.mode==I2cDrag;
            if(drag && t.reads==5)t.sampleAt=t.now;
            b[2]=(drag ? t.reads==3 : t.mode==I2cAlternating && t.reads%2)?2:1;
            b[3]=drag && t.reads<8;
            if(drag)b[8]=20*(t.reads+1);
        } else {
            b[2]=(t.mode==Foreign || t.reads==1)?2:1;
            b[3]=t.reads==0;
        }
        ++t.reads;
        advance(400);
        if(i2cBoundary())clk.scanUs=t.now;
        if(t.mode==I2cReadStop && t.reads==6)GaokunTouchStats::set(gTouch.ready,0);
        return 0;
    }
} g_i2c;
#include "workers.inc"

static void i2cPressure(bool profile) {
    for(auto mode:{I2cEmpty,I2cAlternating}) {
        // Stop in the idle interval after the 100 ms stream, not inside
        // its final transfer. Count burst pauses separately from that idle.
        reset(mode,0,104000);
        g_i2c={};
        poll(&hid);
        std::printf("I2C %s: reads=%u sleeps=%u longest=%u\n",
                    mode==I2cEmpty?"empty":"alternating",t.reads,g_i2c.lastSleep,g_i2c.longest);
        assert(!t.down && !t.up && !t.cancel && t.reads==gTouch.packets+gTouch.otherId);
        assert(gTouch.otherId==(mode==I2cEmpty?0:t.reads/2));
        // At 400 us per transfer, 155 reads and 38 one-ms waits fill 100 ms.
        if(!profile)assert(t.reads==155 && g_i2c.lastSleep==38 && g_i2c.longest==(mode==I2cEmpty?4u:5u));
        assert(t.now==104000 && t.sleeps==g_i2c.lastSleep+1);
    }
    for(bool late:{false,true}) {
        reset(I2cDrag,0,20000);
        g_i2c={};
        g_layout.slots[0].y.offset=5;
        if(late)t.oversleepAt=5;
        poll(&hid);
        std::printf("I2C drag late=%d: reads=%u longest=%u sixth=%u up=%u us\n",
                    int(late),t.reads,g_i2c.longest,t.sampleAt,t.last);
        std::fflush(stdout);
        assert(t.reads==9 && t.down==1 && t.moves==6 && t.up==1 && !t.held && !t.cancel);
        // Wake at 8 ms with INT high, then use the ordinary 4 ms idle
        // interval. Reading once at 8 ms and then sleeping can still give
        // the same lift time, so check the first read after wake directly.
        if(!profile)assert(t.sampleAt==(late?12000u:3000u));
        if(!profile)assert(!t.oversleepAt && g_i2c.longest==5 && t.last==(late?13600u:4600u));
    }
}

static void i2cShutdown(bool profile) {
    // Exercise the real TouchPointer delivery queue as well as poll().
    for(auto mode:{I2cFlushStop,I2cReadStop,I2cLid}) {
        reset(mode,0,24000);
        g_i2c={};
        g_layout.slots[0].y.offset=5;
        clk.enabled=true;
        clk.reject=2;
        hid={};
        hid.native=false;
        hid.pointer.configure(true);
        poll(&hid);
        const bool lid=mode==I2cLid;
        std::printf("I2C %s: reads=%u packets=%u down=%u up=%u held=%u lift=%u us\n",
                    lid?"lid":mode==I2cFlushStop?"stop in flush":"stop in read",
                    t.reads,gTouch.packets,t.down,t.up,unsigned(hid.last),t.last);
        std::fflush(stdout);
        if(!profile) {
            assert(t.reads==(lid?4u:mode==I2cFlushStop?5u:6u) && gTouch.packets==(lid?4u:5u));
            assert(t.down==1 && t.up==1 && !hid.last && !clk.held && !clk.reject);
            assert(clk.frames==5 && clk.sent==6 && !clk.mismatches && !clk.maxHoldErrorMs);
            assert(gTouch.cancel==unsigned(lid) && gTouch.drags==unsigned(!lid));
            // Cover closes during the first burst pause. The rejected
            // cancel is flushed at the next 16 ms lid check, with no read.
            assert(t.last==(lid?18600u:3000u));
        }
        hid={};
    }
    reset(I2cEmpty,0,2000); // ready clears inside the first 1 ms sleep
    g_i2c={};
    poll(&hid);
    if(!profile)assert(t.reads==4 && t.sleeps==1 && t.now==2600);
}

void show(const char *name) {
    std::printf("%-18s us=%u sleeps=%u pending=%u solver=%u reads=%u ack=%u down=%u up=%u"
                " cancel=%u first=%u last=%u moves=%u lag=%u handoff=%u\n",name,t.now,t.sleeps,
                t.probes,t.solver,t.reads,t.acks,t.down,t.up,t.cancel,t.first,t.last,t.moves,
                t.worstLag,t.handoff);
}
static void activePacing(bool profile) {
    // Compare the production guard against its unlatched polling path.
    // Replay the same schedule through both, including a delayed worker,
    // IRQ during transfer, variable SPI costs and mismatched panel rates.
    unsigned pairs=0, baseline=0, merged=0;
    for(unsigned panel:{60U,120U})
    for(unsigned period:{8333U,16667U})
    for(unsigned raw:{3100U,4300U,4800U,6100U,7400U})
    for(unsigned phase:{100U,3000U,4100U,7100U,8333U,13101U,16667U})
    for(unsigned late:{0U,8U,19U}) {
        auto exercise=[&](bool unlatched) {
            reset(Drag,panel,1030000U,period);
            t.edge=phase;
            t.readUs=raw;
            t.unlatched=unlatched;
            t.oversleepAt=late;
            assert(runSpi());
            assert(!t.acks && !t.cancel && t.down==1 && t.up==1 && !t.held);
            return t;
        };
        const Trace base=exercise(true);
        const Trace fast=exercise(false);
        assert(base.reads==fast.reads && base.moves==fast.moves && base.first==fast.first &&
               base.last==fast.last && base.worstLag==fast.worstLag);
        assert(!std::memcmp(base.rawAt,fast.rawAt,sizeof(base.rawAt)));
        assert(fast.probes<=base.probes && fast.sleeps<=base.sleeps);
        baseline+=base.sleeps;
        merged+=fast.sleeps;
        ++pairs;
    }
    std::printf("active guard: %u pairs, sleeps %u -> %u, identical raw timestamps\n",pairs,baseline,merged);
    if(!profile)assert(merged<baseline);
}

static void retryPhases(bool profile) {
    unsigned cases=0;
    for(unsigned hz:{40U,60U,120U})
    for(unsigned schedule=0;schedule<5;++schedule)
    for(unsigned kind=0;kind<=StuckLow;++kind) {
        const unsigned period=(1000000+hz/2)/hz;
        auto exercise=[&](unsigned phase,bool unlatched) {
            reset(RetryPhase,60,500000);
            clk.enabled=true;
            t.edge=9000;
            t.unlatched=unlatched;
            rt={period,phase,schedule,kind,0,0,0,0,0,0};
            assert(runSpi() && !t.acks && !gTouch.recoveries && !t.retry);
            assert(rt.opens==1 && rt.closes==1 && !rt.reopened);
            assert(t.down==1 && t.up==1 && !t.cancel && !t.moves && !t.held);
            assert(rt.fresh>=phase && rt.fresh>=rt.retry && t.last==rt.end+rt.fresh+4300);
            assert(t.handoff>=t.last && t.handoff<=t.last+8600);
            assert(gRuntimeRate.hz()==120 && gRuntimeRate.changes()==1);
            ++cases;
            return rt;
        };
        auto same=[](const RetryTrace &a,const RetryTrace &b) {
            return a.retry==b.retry && a.fresh==b.fresh && a.sleeps==b.sleeps &&
                   a.probes==b.probes && a.low==b.low;
        };
        // Run-length encode adjacent phases with identical worker decisions.
        RetryTrace prev{};
        auto emit=[&](unsigned last) {
            if(profile)std::printf("phase %u %u %u %u %u %u %u %u %u\n",hz,schedule,kind,
                prev.phase,last,prev.retry,prev.fresh+4300,prev.sleeps,prev.probes);
        };
        for(unsigned phase=1;phase<=period;++phase) {
            const auto a=exercise(phase,false);
            const auto b=exercise(phase,true);
            assert(same(a,b));
            if(phase==1 || !same(a,prev)) {
                if(phase>1)emit(phase-1);
                prev=a;
            }
        }
        emit(period);
    }
    assert(cases==2000000);
    std::printf("retry phases: %u periodic worker runs\n",cases);

    // Suppress complete scan periods, then resume a periodic stream 1 us
    // before, on, or 1 us after each read boundary of all three schedules.
    // The fourth retry is also the last chance to avoid a five-error reset.
    unsigned gaps=0, resets=0;
    constexpr unsigned offsets[]={0,16300,40600,84900};
    for(unsigned hz:{40U,60U,120U})
    for(unsigned first:{12999U,13999U,19999U})
    for(unsigned offset:offsets)
    for(int shift:{-1,0,1})
    for(bool unlatched:{false,true}) {
        const unsigned phase=unsigned(int(first+offset)+shift);
        reset(RetryPhase,60,700000);
        clk.enabled=true;
        t.edge=9000;
        t.unlatched=unlatched;
        rt={(1000000+hz/2)/hz,phase,1,BadUntilEdge,0,0,0,0,0,0};
        assert(runSpi() && !t.acks && !t.retry && !t.held && !t.moves && t.down==1);
        assert(gRuntimeRate.hz()==120 && gRuntimeRate.changes()==1);
        unsigned visible=0;
        for(unsigned d:offsets)if(rt.retry+d>=phase){visible=rt.retry+d;break;}
        if(visible) {
            assert(t.up==1 && !t.cancel && rt.fresh==visible && !rt.reopened);
            assert(t.last==rt.end+visible+4300 && !gTouch.recoveries && rt.opens==1);
        } else {
            assert(t.cancel==1 && !t.up && !rt.fresh && rt.reopened==rt.retry+189200);
            assert(t.last==rt.end+rt.retry+89200 && gTouch.recoveries==1 && rt.opens==2);
            ++resets;
        }
        const unsigned checked=rt.end+(visible ? visible : rt.reopened)+4300;
        assert(rt.closes==rt.opens && t.handoff>=checked && t.handoff<=checked+8600);
        if(profile)std::printf("gap %u %u %u %u %u %u %u %u %u\n",hz,phase,unsigned(unlatched),
            rt.retry,t.last-rt.end,t.up,t.cancel,t.handoff-rt.end,rt.reopened);
        ++gaps;
    }
    assert(gaps==216 && resets && resets<gaps);
    std::printf("retry gaps: %u runs, up=%u cancel=%u\n",gaps,gaps-resets,resets);
}

static void idleBudget(bool profile) {
    for(unsigned hz:{60U,120U})
    for(unsigned period:{0U,8333U,16667U}) {
        auto replay=[&](bool hover,Noise noise) {
            reset(Idle,hz,1000000,period);
            t.hover=hover;
            t.noise=noise;
            assert(runSpi());
            assert(!t.down && !t.up && !t.cancel && !t.gate && !t.checking && !t.idleAt);
            assert(t.frames==gTouch.packets && t.frames>=44 && t.frames<=121);
            assert(t.renewals==t.highFrames && gTouch.stylusNoiseHits==t.highFrames);
            assert(gTouch.stylusNoisePeak==(t.highFrames?3000U:0U));
            assert(gTouch.chargerNoiseFrames==(noise==Silent?0U:(t.frames+1)/2));
            assert(gTouch.noisePeak==(noise==Silent?0U:1500U) && !gTouch.fhopCmds);
            // Shutdown clears the lease independently of the last checked frame.
            if(!profile)assert(t.clears==t.expectedClears+1);
            return t;
        };
        const Trace base=replay(false,Silent);
        std::printf("idle panel=%u period=%u sleeps=%u probes=%u reads=%u clears=%u\n",
                    hz,period,base.sleeps,base.probes,base.reads,base.clears);
        const bool fast=period==8333;
        const unsigned sleepLimit=!period?720U:fast?(hz==120?323U:246U):505U;
        const unsigned probeLimit=!period?765U:fast?(hz==120?443U:366U):565U;
        const unsigned reads=!period?45U:fast?(hz==120?61U:120U):60U;
        assert(base.sleeps<=sleepLimit && base.probes<=probeLimit && base.reads==reads);
        for(bool hover:{false,true})
        for(Noise noise:{Silent,Alternating,Bursts,Sustained}) {
            const Trace other=replay(hover,noise);
            assert(base.sleeps==other.sleeps && base.probes==other.probes &&
                   base.acks==other.acks && base.reads==other.reads && base.reports==other.reports);
            assert(!std::memcmp(base.rawAt,other.rawAt,sizeof(base.rawAt)));
            if(hover && hz==120 && period==8333)
                std::printf("hover pattern=%u frames=%u renewals=%u clears=%u\n",
                            unsigned(noise),other.frames,other.renewals,other.clears);
        }
    }
    for(bool hover:{false,true}) {
        reset(Idle,60,4000000,16667);
        t.hover=hover;
        t.expectIdle=!hover;
        assert(runSpi());
        if(hover)assert(!t.idleAt && t.reads>=239 && t.reads<=241);
        else assert(t.idleAt>=3004000 && t.idleAt<3022000);
        show(hover?"4s hover":"idle request");
    }
    for(unsigned at:{3100U,8300U,25500U}) {
        reset(Tap,120,85000,8333,at);
        assert(runSpi() && t.down==1 && t.up==1);
        const Trace base=t;
        reset(Tap,120,85000,8333,at);
        t.noise=Bursts;
        t.hover=true;
        assert(runSpi() && t.down==1 && t.up==1 && !t.cancel && !t.gate);
        assert(t.first==base.first && t.last==base.last && t.reads==base.reads);
        assert(!std::memcmp(t.rawAt,base.rawAt,sizeof(t.rawAt)));
    }
    reset(Corrupt,60,90000,0,9000);
    t.noise=Sustained;
    assert(runSpi() && t.reads>=3 && t.down==1 && t.up==1 && !t.cancel && !t.gate);

    // Raw stylus noise stays high through Asked, On, touch wake and a bad frame.
    reset(Idle,60,13000000,16667);
    t.noise=SleepWake;
    t.expectIdle=true;
    assert(runSpi() && t.idleRead && t.reads==t.idleRead+7);
    assert(t.down==1 && t.up==1 && !t.cancel && !t.gate && !t.checking);
    assert(t.first-t.sampleAt==7300 && !gTouch.recoveries && gTouch.idleFrames==2);
    assert(gTouch.stylusNoisePeak==UINT16_MAX && gTouch.stylusNoiseHits==t.frames);
    assert(t.renewals==t.frames-3);
    if(!profile)assert(t.clears==3); // Asked, corrupt frame, shutdown
    std::printf("noise across IDLE  wakeToDown=%u frames=%u renewals=%u clears=%u\n",
                t.first-t.sampleAt,t.frames,t.renewals,t.clears);
}

static void pointerClock(bool profile) {
    auto begin=[](Mode mode,unsigned hz) {
        reset(mode,hz,550000,(mode==PointerClock || mode==ClockMotion) ? 1000000/hz : 0,
              mode==ClosedDuplicate ? 9000 : 0);
        clk.enabled=true;
        hid={};
        hid.native=false;
        hid.pointer.configure(true);
    };
    unsigned cases=0, frames=0, mismatches=0, worst=0, hold=0, lag=0;
    unsigned fineErrors=0;
    auto check=[&](unsigned taps,unsigned moves=0,unsigned suppressed=0) {
        assert(t.down==taps && t.up==taps && !hid.last && !clk.reject && !clk.blocked);
        assert(clk.frames==2*taps+moves+suppressed && clk.sent==3*taps+moves && !clk.held);
        ++cases;
        frames+=clk.frames;
        mismatches+=clk.mismatches;
        if(clk.maxErrorMs>worst)worst=clk.maxErrorMs;
        if(clk.maxHoldErrorMs>hold)hold=clk.maxHoldErrorMs;
        if(clk.worstUs>lag)lag=clk.worstUs;
    };
    for(unsigned hz:{60U,120U}) {
        for(unsigned slow:{0U,1U,2U,3U,4U})for(unsigned block:{0U,46000U}) {
            begin(PointerClock,hz);
            clk.slowRead=slow;
            // Fail UP and immediate retry. The next scan has already been
            // read when the worker finally succeeds in sending the old UP.
            clk.reject=block ? 2 : 0;
            clk.blocked=block;
            assert(runSpi());
            check(2);
            if(block)assert(clk.worstUs==(slow==3 ? 37700 : 4300)+block);
        }
        // Three 4 px steps cross the fine drag threshold only if the first
        // gap stays below 70 ms. Check the actual HID release coordinate.
        for(bool zero:{false,true})for(unsigned gap:{69000U,70000U}) {
            begin(PointerClock,hz);
            if(zero)clk.epochUs=0;
            clk.fineGapUs=gap;
            assert(runSpi() && gTouch.drags+gTouch.taps==1);
            const bool moved=gTouch.drags==1;
            assert(clk.lastX==(moved ? 172U : 160U)*32767U/2559U);
            if(moved!=(gap<70000U))++fineErrors;
            check(1,unsigned(moved),3U-unsigned(moved));
        }
        begin(PointerClock,hz);
        assert(gRuntimeRate.request(180-hz) && runSpi());
        assert(t.handoff && gRuntimeRate.hz()==180-hz && gRuntimeRate.changes()==1);
        if(hz==60)assert(clk.worstUs==31300);
        check(2);
        // Unlike the panel handoff above, sensor cadence may change mid-drag.
        begin(ClockMotion,hz);
        assert(runSpi() && clk.changes==2 && gTouch.drags==1);
        check(1,6);
        begin(ClosedDuplicate,hz);
        assert(runSpi() && t.reads>=4 && gTouch.cancel==1);
        check(2);
    }
    begin(Interleaved,0);
    gTouch.scanStart=1; // stale SPI metadata must not time an I2C frame
    for(unsigned i=0;i<5;++i)g_layout.slots[i].tip.offset=i;
    poll(&hid);
    check(1);
    hid={};
    std::printf("pointer clock: %u cases, %u frames, mismatches=%u worst=%u ms, "
                "hold error=%u ms, max DOWN lag=%u us, fine errors=%u\n",
                cases,frames,mismatches,worst,hold,lag,fineErrors);
    std::fflush(stdout);
    if(!profile)assert(!mismatches && !hold && !fineErrors);
}

int main(int argc,char **argv) {
    const bool profile=argc==2 && !std::strcmp(argv[1],"--profile");
    pointerClock(profile);
    idleBudget(profile);
    activePacing(profile);
    retryPhases(profile);
    for(unsigned i=0;i<3;++i) {
        reset(Idle,i==1?120:60,1000000,i==2?0:i==1?8333:16667);
        assert(runSpi());
        show(i==2?"no IRQ":i?"120 Hz idle":"60 Hz idle");
        if(!profile) {
            assert(t.solver<=t.reads);
            if(i!=2)assert(t.reads>=59 && t.reads<=62);
            else assert(t.reads==45 && gTouch.guardReads==45);
        }
    }
    reset(ClosedIdle,60,1000000,16667);
    assert(runSpi());
    show("closed idle");
    // One initial validated handoff. No further ADC or IRQ polling.
    assert(t.reads==1 && !t.probes && !t.acks && !t.solver && t.sleeps<=9);
    // A two-scan tap must reach both debounce samples while the panel
    // retries wake. GPIO175 resumes at debounced OPEN, independently of
    // backlight success. Sweep the EC phase and both possible scan rates.
    if(!profile)for(unsigned hz:{60U,120U})for(unsigned period:{8333U,16667U}) {
        for(unsigned phase=0;phase<16000;phase+=500)
        for(unsigned delay:{0U,10U,20U,30U,80U,180U,330U,530U,531U,650U}) {
            reopenAt=4000000+phase;
            const unsigned tap=reopenAt+((delay*1000+period-1)/period)*period;
            reset(Tap,hz,tap+85000,period,tap);
            t.edge=reopenAt;
            assert(runSpi() && t.down==1 && t.up==1 && !t.cancel && !t.held);
            assert(t.first>=tap+period+4300 && t.first<tap+2*period+4300);
            assert(t.rawAt[0]==0 && t.rawAt[1]>=reopenAt && !gTouch.recoveries);
            reopenAt=0;
        }
    }
    for(unsigned hz:{60U,120U}) {
        reset(Drag,hz,1030000,1000000/hz);
        assert(runSpi());
        show(hz==60?"60 Hz drag":"120 Hz drag");
        assert(t.down==1 && t.up==1 && !t.cancel && t.moves>=hz-1 && t.worstLag<=1000);
        if(!profile)assert(t.sleeps <= (hz==60 ? 590U : 385U));
    }
    for(unsigned at:{3100U,8300U,25500U}) {
        reset(Tap,120,85000,8333,at);
        assert(runSpi());
        show(at==3100?"IRQ in read":at==8300?"first idle IRQ":"IRQ after guard");
        if(!profile)assert(t.down==1 && t.up==1 && !t.cancel && t.first-at<2*t.period);
    }
    for(unsigned read:{2U,3U}) {
        reset(Late,120,90000,8333,(read+1)*8333);
        t.edge=t.period;
        t.delayOn=read;
        assert(runSpi());
        show(read==2?"early late wake":"late wake");
        if(!profile) {
            assert(!t.delayOn);
            assert(t.down==1 && t.up==1 && t.first-t.tap<2*t.period);
        }
    }

    reset(Tap,60,400000,8333,3100);
    assert(gRuntimeRate.request(120) && runSpi());
    show("IRQ + rate change");
    if(!profile)assert(t.down==1 && t.up==1 && t.handoff && t.handoff>=t.last);
    if(!profile)for(unsigned when:{1u,2u}) {
        // Simulate shutdown while queuing the final lift or during its retry.
        reset(Tap,60,400000,8333,3100);
        t.stopOnUp=when;
        assert(gRuntimeRate.request(120) && runSpi());
        assert(t.down==1 && t.up==1 && !t.handoff && gRuntimeRate.pending());
        assert(t.retries==when-1 && t.retry==(when==1));
    }
    if(!profile)for(bool stuck:{false,true}) {
        reset(Loss,120,80000,16667);
        t.stuck=stuck;
        assert(gRuntimeRate.request(60) && runSpi());
        show(stuck?"loss + HID blocked":"loss + IRQ");
        assert(gRuntimeRate.hz()==60 && gTouch.recoveries==1 && t.handoff==t.last);
        assert(t.down==1 && t.cancel==1 && t.held==stuck && t.retry==stuck && !t.acks);
        assert(t.reads>4 && t.retries==(stuck?gTouch.polls-1:3u));
    }
    if(!profile) {
        // Every rejected release asserts the latch again before returning.
        reset(Loss,120,80000,16667);
        t.storm=t.stuck=true;
        assert(gRuntimeRate.request(60) && runSpi());
        show("loss + IRQ storm");
        assert(gRuntimeRate.hz()==60 && gTouch.recoveries==1 && t.handoff==t.last);
        assert(t.held && t.retry && t.down==1 && t.cancel==1 && !t.acks);
        assert(t.reads>4 && t.retries==gTouch.polls-2);
    }
    // The display rate alone does not imply a continuous 120 Hz IRQ stream.
    reset(Mixed,120,100000,16667,41667);
    t.edge=t.period;
    assert(runSpi());
    show("60 to 120 tap");
    if(!profile)assert(t.down==1 && t.up==1 && !t.held && t.first-t.tap<2*t.period);

    reset(Reverse,60,680000,16667);
    assert(runSpi());
    show("mixed edge drag");
    std::printf("  received=%u missed=%u ID/coordinate errors=%u\n",t.received,t.missing,t.errors);
    assert(t.received==48 && !t.missing && !t.errors && !t.held && t.down==1 && t.up==1);
    for(auto mode:{Duplicate,ClosedDuplicate,Corrupt}) {
        reset(mode,60,90000,0,9000);
        assert(runSpi());
        show(mode==Corrupt?"corrupt":mode==Duplicate?"duplicate":"lid + duplicate");
        assert(!t.held && !t.retry && !gTouch.recoveries);
        if(mode==ClosedDuplicate)assert(t.retries==1 && t.down==2 && t.cancel==1 && t.up==1);
        else assert(t.down==1 && t.up==1 && t.cancel==0);
    }
    for(unsigned i=0;i<5;++i)g_layout.slots[i].tip.offset=i;
    for(auto mode:{Quiet,Foreign,Interleaved}) {
        reset(mode,0,100000);
        poll(&hid);
        show(mode==Quiet?"I2C idle":mode==Foreign?"I2C other ID":"I2C mixed IDs");
        if(mode==Quiet)assert(!t.reads && t.sleeps==25);
        if(mode==Foreign && !profile)assert(t.sleeps && gTouch.otherId==t.reads && t.reads<26);
        if(mode==Interleaved)assert(t.down==1 && t.up==1 && t.last==1200 && !t.cancel);
    }
    i2cPressure(profile);
    i2cShutdown(profile);
}
