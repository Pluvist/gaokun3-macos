// SPDX-License-Identifier: BSD-2-Clause-Patent
// Production LivePanel methods and gaokun_live_present are extracted by the
// companion Python driver. Only host doubles below may synthesize completions.
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#ifdef NDEBUG
#error "This regression requires active assertions"
#endif

[[noreturn]] static int unexpected(...) { std::abort(); }

namespace nm::live {
using Segment = void (*)();
constexpr unsigned width=2560, height=1600, pixels=width*height, page=16384;
constexpr unsigned pitch=width*8, bgraPitch=width*4, inputBytes=pitch*height, bgraBytes=bgraPitch*height;
template<class F> bool grid(unsigned, F f) { return f(0,0,0); }
bool matches(...) { return unexpected(); }
bool sourcePages(...) { return unexpected(); }
bool samePages(...) { return unexpected(); }
}
namespace packed {
constexpr unsigned bytes=nm::live::pixels*2;
constexpr unsigned gpu(unsigned slot) { return 100+slot; }
unsigned pixel(unsigned value) { return value & 0xffff; }
}
namespace dpu_ubwc_rot {
enum class Error { None };
enum class Orientation { ClockwiseMac };
using SurfaceDesc = unsigned;
unsigned fullUbwcGpuVa(unsigned slot) { return 200+slot; }
unsigned fullUbwcSurface(...) { return unexpected(); }
}

// Keep elapsed time separate from explicit, ordered CP completion and the
// private marker. A timeout alone cannot change completedFence or the front.
struct Hardware {
    uint64_t now=123456, due=UINT64_MAX, delay=25001, pinned=0;
    unsigned tail=41, seen=41, submitted=0, marker=0, front=40, frontSlot=1;
    unsigned issues=0, polls=0, retires=0, checks=0, presents=0, restores=0, walks=0;
    bool locked=false, busy=false, valid=true, resident=true, mapped=true, guard=true, signal=true;
    bool rejectRetire=false, badFence=false, reportTail=false, staleMarker=false;
    bool expectedCompletion(unsigned seq) const {
        return reportTail ? seen==tail && tail>seq : seen==seq;
    }
} hw;
namespace NmPort { uint64_t monotonicUs() { return hw.now; } }
namespace gkproof {
constexpr unsigned frameBase=1;
unsigned frameEnd() { return 2; }
unsigned afterUnlock(uint64_t a,uint64_t b,unsigned budget) {
    return b-a<budget ? budget-unsigned(b-a) : 0;
}
struct WaitProgress { bool running(uint64_t) { return true; } };
bool retake(...) { return unexpected(); }
}
bool gaokun_live_take() {
    assert(!hw.locked);
    if(hw.busy)return false;
    hw.locked=true;
    return true;
}
bool gaokun_live_valid() { assert(hw.locked); return hw.valid; }
void gaokun_live_drop() { assert(hw.locked); hw.locked=false; }
void gaokun_live_resume() { assert(gaokun_live_take()); }
bool gaokun_can_await_flush() { return true; }
unsigned gaokun_flush_epoch() { return 0; }
bool gaokun_wait_slice(...) { assert(!hw.locked); return false; } // bounded fallback
void gaokun_release_scan(unsigned) {}
uint64_t kvtophys(uintptr_t addr) {
    assert(!hw.locked);
    ++hw.walks;
    return hw.resident ? nm::live::page + (addr % (1u<<28)) : 0;
}

enum { NativeAdrenoRingFenceTimeout, NativeAdrenoRingFenceComplete };
struct Ring {
    unsigned lastSubmitted() { return hw.tail; }
    unsigned completedFence() { return hw.seen; }
    unsigned wait(unsigned seq, int *clock, unsigned budget, unsigned *seen) {
        assert(hw.locked && hw.pinned && seq==hw.submitted && (!!budget==!!clock));
        if(!budget)++hw.polls;
        if(!hw.signal || hw.due>hw.now+budget) {
            hw.now+=budget;
            return NativeAdrenoRingFenceTimeout;
        }
        if(hw.now<hw.due)hw.now=hw.due;
        // A later producer can already be complete on the same ring. Its
        // cursor says nothing about the private marker of the delayed slot.
        if(hw.reportTail)assert(!budget && hw.tail>seq);
        hw.marker=hw.staleMarker ? hw.front : seq;
        hw.seen=*seen=hw.badFence ? hw.tail+1 : (hw.reportTail ? hw.tail : seq);
        return NativeAdrenoRingFenceComplete;
    }
    bool poisoned() { return unexpected(); }
    bool fenceValue(unsigned *) { return unexpected(); }
};
struct VM {
    int retireJobAfterCompletion(uint64_t handle) {
        assert(hw.locked && handle==hw.pinned && hw.expectedCompletion(hw.submitted));
        if(hw.rejectRetire)return 1;
        hw.pinned=0;
        ++hw.retires;
        return 0;
    }
    template<class F> bool compositorSource(unsigned,unsigned,unsigned,F,uint64_t &va,
                                            uint64_t &handle,bool &coherent) {
        assert(hw.locked);
        va=55; handle=hw.tail+1000; coherent=false;
        return hw.mapped;
    }
    bool panelWc(...) { return unexpected(); }
    bool panelMapping(...) { return unexpected(); }
    bool handleIsolated(...) { return unexpected(); }
};
constexpr int kIOReturnSuccess=0;
struct Submit { int ensureTable(...) { assert(hw.locked); return kIOReturnSuccess; } };
struct Events { unsigned stopping=0; bool fault=false; };
bool faulted(Events &events) { return events.fault; }
struct Platform { Events events; };
struct Desktop { Platform *platform; Ring *ring; VM vm; Submit submit; };
Desktop *published;

// PE/COFF caps static alignment at 8 KiB. Keep the presenter's 16 KiB check.
static uint64_t storage[nm::live::pixels+nm::live::page/sizeof(uint64_t)]{};
static const auto source=storage+((nm::live::page-uintptr_t(storage)%nm::live::page)
                                   %nm::live::page)/sizeof(uint64_t);
// The presenter writes two pixels per store. Mach-O need only align a
// uint32_t array to four bytes, even when this fixture is shared by UBWC.
alignas(8) static uint32_t output[nm::live::pixels]{};
static uint8_t lut[1]{};
struct Job {
    bool armed=true, paired=true, coherent=false, pack565=false, input8=false;
    unsigned scanTarget=0, slot=0, seq=0, a2d=0, base=0;
    uint64_t pages[nm::live::inputBytes/nm::live::page]{};
    struct { void *mapping() { std::abort(); } } ro;
    unsigned targetAt(unsigned) { return unexpected(); }
    unsigned issue(VM &,Ring &,unsigned fence,uint64_t va,uint64_t handle) {
        assert(hw.locked && !hw.pinned && armed && fence==hw.tail && va==55);
        assert(slot!=hw.frontSlot && (scanTarget==packed::gpu(slot) ||
                                     scanTarget==dpu_ubwc_rot::fullUbwcGpuVa(1-slot)));
        hw.pinned=handle;
        hw.submitted=seq=++hw.tail;
        hw.due=hw.now+hw.delay;
        ++hw.issues;
        armed=false;
        return 0;
    }
    template<class F> unsigned issueWith(VM &vm,Ring &ring,unsigned fence,uint64_t va,uint64_t h,F) {
        return issue(vm,ring,fence,va,h); // no packet encoding on host
    }
    uint32_t *acquire(bool parallel) {
        assert(!parallel && !hw.locked && !hw.pinned && !armed && hw.expectedCompletion(seq));
        ++hw.checks;
        return hw.guard && hw.marker==seq ? output : nullptr;
    }
};
struct Scan {
    bool online=false, pending=false;
    unsigned error=0,copies=0;
    bool active() { return online; }
    bool held() { return pending; }
    bool pollPending() { return pending; }
    dpu_ubwc_rot::Error lastError() { return dpu_ubwc_rot::Error::None; }
    unsigned acquire(unsigned slot) { assert(online && slot!=hw.frontSlot); return packed::gpu(slot); }
    bool acquireFlagIova(unsigned slot) { assert(online && slot!=hw.frontSlot); return true; }
    bool present(unsigned slot,bool checked,bool) {
        assert(checked && online && !hw.locked && !hw.pinned && slot!=hw.frontSlot);
        assert(hw.marker==hw.submitted && hw.guard);
        hw.frontSlot=slot;
        hw.front=hw.marker;
        ++hw.presents;
        return true;
    }
    void fail(unsigned n) { error=n; }
    bool restore(bool=false) { ++hw.restores; online=false; hw.front=0; return true; }
    bool available() { return unexpected(); }
    bool seed(...) { return unexpected(); }
    void quarantine() { unexpected(); }
    template<bool> bool preflight(...) { return unexpected(); }
    bool enter(...) { return unexpected(); }
};

// Off-path interfaces fail loudly. This fixture selects the seeded, non-descriptor
// scan modes and never runs trial, blit, coherence, timing or descriptor operations.
namespace gkpanel { unsigned bgra(uint64_t v,const uint8_t *) { return unsigned(v); } }
namespace nm::blit {
constexpr unsigned scan(unsigned slot) { return packed::gpu(slot); }
struct Proof { unsigned wrong=0,backWrong=0,swapped=0,forward=0,reverse=0; void add(...) { unexpected(); } };
unsigned direct(...) { return unexpected(); }
unsigned nearest(...) { return unexpected(); }
unsigned match(...) { return unexpected(); }
unsigned encodeUbwc4(...) { return unexpected(); }
}
namespace gkcache { void queuedRotation(...) { unexpected(); } }
namespace ubwc4 { unsigned bgraToUbwcAbgr(...) { return unexpected(); } }
namespace ubwc_trial {
struct Result { unsigned rc; bool unsafe=false; };
constexpr unsigned samples=1,crop=0;
void prepare(...) { unexpected(); }
unsigned sampleX(...) { return unexpected(); }
unsigned sampleY(...) { return unexpected(); }
unsigned encode(...) { return unexpected(); }
unsigned verify(...) { return unexpected(); }
Result show(...) { std::abort(); }
}
unsigned gaokun_scan_waiter=0, ubwc4HalfProgram=0;
unsigned gaokun_runtime_hz() { return unexpected(); }
void gaokun_revoke_coherence() { unexpected(); }
bool gaokun_defer_surface_flush() { return false; }
bool gaokun_wait_rotation(...) { return unexpected(); }
void gaokun_rotation_wake(...) { unexpected(); }
bool gaokun_descriptor_source() { return unexpected(); }
bool gaokun_descriptor_isolated() { return unexpected(); }
bool gaokun_wc_pages(...) { return unexpected(); }
bool gaokun_sw_pages(...) { return unexpected(); }
struct TrialBus { TrialBus(...) { unexpected(); } };
struct LivePanel {
    Job job;
    int clock=0;
    bool flow=false,ubwcScanRequested=false,ubwcFailed=false,ubwcFlagsInit[2]{true,true};
    unsigned ubwcNextSlot=0,trialState=0,resumed=0,trialMdss=0;
    Scan scan,ubwcScan;
    struct {
        bool mayWait() { return true; }
        bool open() { return true; }
        void pause() { unexpected(); }
        void barrier() { unexpected(); }
    } bus;
    struct { bool rotateInDpu=false; void snapshotOldMeta() {} } fullUbwcBus;
    struct { unsigned ib[256]{}; } trialCmd;
    struct { unsigned active() { return 0; } } scanFence;
    struct { bool completed(...) { return unexpected(); } } recovery;
    void endTrial(ubwc_trial::Result) { unexpected(); }
    bool catchUp(...) { return unexpected(); }
    bool openFullUbwcMdss() { return true; }
    bool initUbwcFlags(...) { return unexpected(); }
    void sampleUbwcBuf(...) { unexpected(); }
#include "members.inc"
};
LivePanel *livePanel;
#include "entry.inc"

struct Case {
    Platform platform;
    Ring ring;
    Desktop desktop{&platform,&ring,{},{}};
    LivePanel panel;
    explicit Case(bool ubwc,bool active=true) {
        hw=Hardware{};
        published=&desktop;
        livePanel=&panel;
        panel.frames=8;
        panel.delivered[0]=panel.delivered[1]=4;
        panel.split=panel.asyncFlip=true;
        panel.flipRequested=panel.scan.online=active && !ubwc;
        panel.ubwcScanRequested=panel.ubwcScan.online=active && ubwc;
        output[0]=0xaabbccdd;
        output[packed::bytes/4]=0x13572468;
    }
    int present(unsigned fence,void (*maintain)(void *)=nullptr,const void *src=source) {
        int rc=gaokun_live_present(output,sizeof(output),6400,src,nm::live::inputBytes,
                                   nm::live::pitch,lut,fence,maintain,nullptr,nullptr,nullptr);
        // A delayed scanout DMA needs a poll even if this was the final frame.
        // No scratch, terminal fault or completed frame may leak a poll lease.
        const bool delayed = panel.asyncFlip && panel.lateFence && panel.stop==5 &&
                             panel.job.scanTarget && !panel.stopping;
        assert(!hw.locked && panel.held==(delayed ? LivePanel::Posted : LivePanel::Idle));
        return rc;
    }
    void retained() {
        assert(hw.front==40 && hw.frontSlot==1 && hw.presents==0 && hw.restores==0);
        assert(panel.frames==8 && panel.job.slot==0 && !panel.ubwcFailed && !panel.scan.error);
        assert(output[0]==0xaabbccdd && output[packed::bytes/4]==0x13572468);
    }
    void miss() {
        const auto start=hw.now;
        assert(present(41)==-1);
        assert(hw.now==start+LivePanel::waitBudget && hw.issues==1);
        assert(panel.stop==5 && panel.lateFence==42 && panel.lateCount==1);
        assert(panel.held==LivePanel::Posted);
        assert(!panel.job.armed && panel.pendingHandle==1041 && hw.pinned==1041);
        assert(hw.retires==0 && hw.checks==0 && panel.job.scanTarget);
        retained();
    }
    void nextProducer() {
        ++hw.now; // the delayed fence is now observable at +25,001 us
        hw.tail=43;
        hw.delay=7;
    }
    void resumed() {
        assert(panel.lateCount==1 && panel.lateRetired==1 && panel.lateResumed==1);
        assert(!panel.stop && !panel.lateFence && !panel.pendingHandle && panel.job.armed);
        assert(!hw.pinned);
    }
    void fresh() {
        assert(present(43)==1);
        resumed();
        assert(hw.front==44 && hw.frontSlot==0 && hw.presents==1 && hw.restores==0);
        assert(hw.issues==2 && hw.retires==2 && hw.checks==2);
        assert(panel.frames==9 && panel.delivered[0]==5 && panel.job.slot==1);
    }
};

static void pending(bool ubwc) {
    Case c(ubwc);
    c.miss();
    const auto walks=hw.walks, polls=hw.polls;
    const auto now=hw.now;
    assert(c.present(41)==-1);
    assert(hw.now==now && hw.polls==polls+1 && hw.walks==walks);
    assert(hw.pinned==1041 && hw.retires==0 && hw.checks==0 && !c.panel.lateResumed);
    c.retained();
    c.nextProducer();
    hw.busy=true;
    assert(c.present(43)==-1);
    assert(hw.polls==polls+1 && hw.walks==walks && hw.pinned==1041);
    c.retained();
    hw.busy=false;
    hw.signal=false;
    hw.now+=1000000;
    assert(c.present(43)==-1 && hw.polls==polls+2 && hw.walks==walks);
    assert(hw.pinned==1041 && !hw.checks && !hw.retires && c.panel.stop==5);
    c.retained();
    hw.signal=true;
    c.fresh();
    hw.tail=45;
    assert(c.present(45)==1 && hw.front==46 && hw.presents==2);
    assert(hw.issues==3 && hw.checks==3 && hw.retires==3);
    c.resumed(); // no re-entry for the same recovery ticket
}

static void unavailable(bool ubwc) {
    Case c(ubwc);
    c.miss();
    c.nextProducer();
    // Invalid entry arguments return 0 before leasing or polling. They
    // differ from a well-formed request with an unavailable import below.
    const auto polls=hw.polls;
    assert(c.present(0)==0 && c.present(43,nullptr,nullptr)==0);
    // With otherwise valid geometry a four-byte offset still fails
    // before the presenter can acquire the outstanding scanout.
    alignas(8) static uint32_t shifted[nm::live::pixels+1]{};
    assert(uintptr_t(output)%8==0 && uintptr_t(shifted+1)%8==4);
    assert(gaokun_live_present(shifted+1,sizeof(output),6400,source,nm::live::inputBytes,
                               nm::live::pitch,lut,43,nullptr,nullptr,nullptr,nullptr)==0);
    assert(hw.polls==polls && hw.pinned==1041 && !c.panel.lateResumed);
    c.retained();
    hw.resident=false;
    assert(c.present(43)==-1 && c.panel.missPa==1);
    c.resumed();
    c.retained();
    hw.resident=true;
    hw.mapped=false;
    assert(c.present(43)==-1 && c.panel.missVm==1);
    hw.mapped=true;
    assert(c.present(41)==-1 && c.panel.changed==1);
    assert(hw.issues==1 && hw.retires==1 && hw.checks==1);
    c.resumed();
    c.retained();
    c.fresh();
}

static void invalidRenderer(bool ubwc) {
    Case c(ubwc);
    c.miss();
    c.nextProducer();
    const auto polls=hw.polls, walks=hw.walks;
    hw.valid=false;
    assert(c.present(43)==-1);
    hw.valid=true;
    c.platform.events.fault=true;
    assert(c.present(43)==-1);
    c.platform.events.fault=false;
    c.platform.events.stopping=1;
    assert(c.present(43)==-1);
    assert(hw.polls==polls && hw.walks==walks && hw.pinned==1041);
    assert(!hw.retires && !hw.checks && !c.panel.lateResumed && c.panel.stop==5);
    c.retained();
}

static void advanced(bool ubwc,bool stale) {
    Case c(ubwc);
    c.miss();
    c.nextProducer();
    hw.reportTail=true;
    hw.staleMarker=stale;
    hw.resident=false;
    const auto walks=hw.walks;
    assert(c.present(43)==-1);
    c.retained();
    if(!stale)assert(c.panel.lateResumed==1 && c.panel.lateRetired==1);
    assert(hw.seen==43 && hw.submitted==42 && hw.retires==1 && hw.checks==1);
    assert(!hw.pinned && !c.panel.pendingHandle && c.panel.lateRetired==1);
    if(stale) {
        assert(hw.guard && hw.marker==40 && hw.walks==walks);
        assert(c.panel.stop==8 && c.panel.lateFence==42 && !c.panel.job.armed);
        assert(c.present(43)==-1 && !c.panel.lateResumed && hw.checks==1 && hw.retires==1);
        c.retained();
        return;
    }
    assert(hw.marker==42 && hw.walks==walks+1 && c.panel.missPa==1);
    c.resumed();
    hw.reportTail=false;
    hw.resident=true;
    c.fresh();
}

static void repeated(bool ubwc) {
    Case c(ubwc);
    auto &p=c.panel;
    // Each burst begins with a good front. The call that reclaims the first
    // delayed job immediately times out again on the very same back slot.
    for(unsigned burst=0;burst<64;++burst) {
        const unsigned front=40+6*burst, back=burst%2, misses=2*burst+2;
        auto preserved=[&] {
            assert(hw.front==front && hw.frontSlot==(back^1u) && hw.presents==burst);
            assert(!hw.restores && !p.ubwcFailed && !p.scan.error && p.frames==8+burst);
            assert(p.job.slot==back && (!ubwc || p.ubwcNextSlot==back));
            assert(output[0]==0xaabbccdd && output[packed::bytes/4]==0x13572468);
        };
        hw.delay=LivePanel::waitBudget+1;
        for(unsigned attempt=0;attempt<2;++attempt) {
            unsigned producer=front+1+2*attempt, prior=2*burst+attempt;
            hw.tail=producer;
            assert(c.present(producer)==-1);
            assert(p.stop==5 && p.lateFence==producer+1 && !p.job.armed);
            assert(p.pendingHandle==producer+1000 && hw.pinned==p.pendingHandle);
            assert(p.lateCount==prior+1 && p.lateRetired==prior && p.lateResumed==prior);
            assert(hw.issues==3*burst+attempt+1 && hw.retires==hw.issues-1 && hw.checks==hw.retires);
            preserved();
            const auto walks=hw.walks;
            assert(c.present(producer)==-1 && hw.walks==walks && hw.pinned==producer+1000);
            preserved();
            ++hw.now;
        }
        hw.tail=front+5;
        hw.mapped=false;
        assert(c.present(hw.tail)==-1);
        assert(p.lateResumed==misses && p.lateRetired==misses);
        assert(!p.pendingHandle && !p.stop && !p.lateFence && p.job.armed && !hw.pinned);
        assert(p.missVm==burst+1 && hw.retires==3*burst+2 && hw.checks==hw.retires);
        preserved();
        hw.mapped=true;
        hw.delay=7;
        assert(c.present(hw.tail)==1);
        assert(hw.front==front+6 && hw.frontSlot==back && hw.presents==burst+1 && !hw.restores);
        assert(hw.issues==3*(burst+1) && hw.retires==hw.issues && hw.checks==hw.issues);
        assert(p.frames==9+burst && p.job.slot==(back^1u) && p.delivered[back]==5+burst/2);
        assert(p.lateCount==misses && p.lateRetired==misses && p.lateResumed==misses);
    }
}

static void scratch() {
    Case c(false,false);
    hw.resident=false;
    assert(c.present(41)==0 && c.panel.missPa==1);
    // A retry followed by renderer contention must set discard even when
    // there is no live scanout to supply the outer discard condition.
    assert(c.present(41,[](void *) {
        assert(!hw.locked);
        hw.resident=true;
        hw.busy=true;
    })==-1);
    assert(c.panel.paRetry==1 && c.panel.paRecovered==1 && c.panel.raceSrc==1);
    assert(hw.issues==0 && !hw.pinned);
    c.retained();
}

static void ordinary(bool ubwc) {
    Case c(ubwc);
    hw.delay=LivePanel::waitBudget;
    assert(c.present(41)==1);
    assert(!c.panel.lateCount && !c.panel.lateResumed && !c.panel.stop);
    assert(hw.front==42 && hw.presents==1 && hw.retires==1 && hw.checks==1);
}

static void rejected(bool ubwc,unsigned reason) {
    Case c(ubwc);
    c.miss();
    c.nextProducer();
    hw.badFence=reason==7;
    hw.rejectRetire=reason==6;
    hw.guard=reason!=8;
    const auto walks=hw.walks;
    assert(c.present(43)==-1 && c.panel.stop==reason);
    assert(!c.panel.lateResumed && !c.panel.job.armed && c.panel.lateFence==42);
    assert(hw.walks==walks && hw.issues==1);
    assert(hw.retires==(reason==8) && hw.checks==(reason==8));
    assert(hw.pinned==(reason==8 ? 0u : 1041u));
    assert(c.present(43)==-1 && hw.walks==walks);
    c.retained();
}

int main() {
    scratch();
    std::puts("Scratch: fallback and explicit source-race discard PASS");
    for(unsigned mode=0; mode<2; ++mode) {
        ordinary(mode);
        pending(mode);
        unavailable(mode);
        invalidRenderer(mode);
        rejected(mode,6);
        rejected(mode,7);
        rejected(mode,8);
        advanced(mode,false);
        advanced(mode,true);
        repeated(mode);
        std::printf("%s: deadline, no signal, busy, invalid args, missing source, single recovery, "
                    "renderer/retire/fence/guard rejection, advanced cursor, stale marker, "
                    "64 bursts (128 misses, 64 fresh frames) PASS\n",
                    mode ? "UBWC" : "RGB565");
    }
}
