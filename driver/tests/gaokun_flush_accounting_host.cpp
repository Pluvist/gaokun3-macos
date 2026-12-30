// SPDX-License-Identifier: BSD-2-Clause-Patent
// Deterministic IRQ replay. Mock XNU services and the DMA word, keep the
// real display watch, completion log, wait registration and fence ordering.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <future>
#include <thread>
#include "GaokunCache.h"

namespace {
using event_t = uint32_t *;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_AWAKENED, THREAD_TIMED_OUT };
constexpr unsigned NSEC_PER_USEC=1000;
bool preemption_enabled() { return true; }
bool ml_get_interrupts_enabled() { return true; }
bool ml_at_interrupt_context() { return false; }
int current_thread() { return 1; }
struct IOSimpleLock { bool held; };
IOSimpleLock *IOSimpleLockAlloc() { static IOSimpleLock lock{}; return &lock; }
void IOSimpleLockFree(IOSimpleLock *) {}
int IOSimpleLockLockDisableInterrupt(IOSimpleLock *l) {
    assert(!l->held);
    l->held=true;
    return 1;
}
void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *l,int irq) {
    assert(l->held && irq==1);
    l->held=false;
}
uint64_t ticks;
uint64_t mach_absolute_time() { return ticks; }
volatile uint32_t dma;
uint32_t submitted=1;
unsigned queued,cleared,blocked,wakes,panels,slice;
std::function<void()> onQueue;
void (*onBlock)();
void thread_wakeup(event_t);
int assert_wait_timeout(event_t,int how,unsigned us,unsigned scale) {
    assert(how==THREAD_UNINT && scale==NSEC_PER_USEC);
    ++queued;
    slice=us;
    if(onQueue)onQueue();
    return THREAD_WAITING;
}
void clear_wait(int thread,int rc) {
    assert(thread==current_thread() && rc==THREAD_AWAKENED);
    ++cleared;
}
int thread_block(void *) {
    ++blocked;
    const auto before=wakes;
    if(onBlock)onBlock();
    return wakes!=before ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
}

#include "GaokunWait.inc"

uint32_t gaokun_scan_waiter, gk_display_tick[2];
bool gaokun_display_gate_available() { return false; }
bool native_adreno_fences_detail(uint32_t *issued,uint32_t *done,uint32_t *) {
    *issued=submitted;
    *done=dma;
    return true;
}

namespace {
uint32_t expectedEpoch;
void checkRecord(uint32_t target,uint32_t expected,uint64_t when) {
    uint32_t rec=0;
    uint64_t t=0;
    assert(gaokun_flush_lookup_fence(target,&rec,&t));
    assert(rec==expected && t==when);
}
void checkPublished() {
    assert(gaokun_flush_epoch()==expectedEpoch);
    assert(gaokun_flush_last_ticks()==ticks);
    checkRecord(dma,dma,ticks);
}
void thread_wakeup(event_t e) {
    assert(e==&flushEpoch && sleeping==1 && !wakePending);
    checkPublished();
    ++wakes;
}
void irq(uint32_t fence) {
    dma=fence;
    ticks+=10;
    expectedEpoch=gaokun_flush_epoch()+1u;
    signalFlush();
    assert(gaokun_flush_epoch()==expectedEpoch && gaokun_flush_last_ticks()==ticks);
}

// Delay a real signalFlush between epoch publication and its sleeper check.
// The waiter has already sampled this epoch, so only wakePending tells it
// that the notification went to an empty queue. No clock-based scheduling.
bool delayedPanelIrq() {
    struct Pause { std::promise<void> published, resume; } pause;
    native_adreno_register_display_wake([](void *ctx) {
        auto &p=*static_cast<Pause *>(ctx);
        checkPublished();
        p.published.set_value();
        p.resume.get_future().wait();
    },&pause);
    submitted=6;
    native_adreno_arm_display_watch(0,0,submitted,false);
    const unsigned beforeBlocks=blocked, beforeClears=cleared, beforeWakes=wakes;
    const unsigned beforeRaces=raceCount;
    std::thread sender([] { irq(6); });
    pause.published.get_future().wait();
    const uint32_t sampled=gaokun_flush_epoch();
    onQueue=[&] {
        // Registration has announced the sleeper but has not queued it yet.
        assert(sleeping==1 && wakePending==1);
        pause.resume.set_value();
        sender.join();
    };
    unsigned spare=1000;
    const bool ok=gaokun_wait_slice(nullptr,sampled,1000,&spare);
    onQueue=nullptr;
    native_adreno_register_display_wake(nullptr,nullptr);
    assert(ok && gaokun_flush_epoch()==sampled && !sleeping && !wakePending);
    assert(wakes==beforeWakes+1);
    if(blocked!=beforeBlocks || cleared!=beforeClears+1 || spare!=1000 ||
       raceCount!=beforeRaces+1) {
        std::fprintf(stderr,"FAIL delayed IRQ: blocks=%u clears=%u spare=%u races=%u\n",
                     blocked-beforeBlocks,cleared-beforeClears,spare,raceCount-beforeRaces);
        return false;
    }
    return true;
}

// The submit path prepends distinct IBs to the resolved manifest. The last
// write therefore lives at job index 167, beyond the manifest's index 159.
bool fullJobRetirement() {
    using namespace gkcache;
    constexpr unsigned ibs=flexEntries-flexLimit;
    static_assert(ibs==8 && fitsJob(ibs,ibs,flexLimit,64));
    static_assert(!fitsJob(ibs+1,ibs+1,flexLimit,64));
    Manifest m{};
    m.flags=3;
    m.sequence=1;
    m.count=flexLimit;
    for(unsigned i=0;i<m.count;++i) {
        const unsigned slot=ibs+i;
        const bool write=slot==63 || slot==64 || slot==127 || slot==128 || slot==167;
        m.entries[i]={i+1u,0,write ? 0x80000001u : 0x40000001u};
    }
    Plan plan{};
    auto resolve=[](uint64_t h,uint64_t &mapped,uint64_t &bytes,unsigned &allowed) {
        mapped=(h<<32)|1u; // Same reference filter bit and low 32 bits.
        bytes=4096;
        allowed=3;
        return true;
    };
    assert(plan.resolve(m,resolve)==Complete && plan.count==flexLimit);
    uint64_t handles[flexEntries]{}, mask[jobWriteWords]{};
    for(unsigned i=0;i<ibs;++i)handles[i]=i+1;
    for(unsigned i=0;i<plan.count;++i) {
        handles[ibs+i]=plan.handles[i];
        if(plan.isWrite(i))setJobWrite(mask,ibs+i);
    }
    ReferenceSet refs(handles,flexEntries);
    const RetireScope retire{handles,mask,flexEntries,0,true,true,true};
    for(unsigned i=0;i<plan.count;++i) {
        const auto h=handles[ibs+i];
        const bool write=(m.entries[i].pagesAndFlags&0x80000000u)!=0;
        assert(!mayOmit(refs,h,4096,0,gkproof::bytes));
        if(retire.wroteHandle(h)!=write ||
           mayOmitRetireReadOnly(true,true,retire,h,4096,gkproof::bytes,0)==write) {
            std::fprintf(stderr,"FAIL full job: slot=%u expectedWrite=%u\n",ibs+i,unsigned(write));
            return false;
        }
    }
    assert(mayOmit(refs,(uint64_t(flexLimit+1)<<32)|1u,4096,0,gkproof::bytes));
    m.entries[flexLimit-1].handle=m.entries[0].handle;
    assert(plan.resolve(m,resolve)==Invalid && !plan.count && !plan.isWrite(flexLimit-1));
    return true;
}
}

int main() {
    unsigned spare=1037;
    flushEpoch=UINT32_MAX;
    irq(12); // No page published yet.
    assert(!gaokun_flush_epoch() && !gaokun_flush_lookup_fence(12,nullptr,nullptr));
    gaokun_flush_set_fence_word(&dma);
    irq(0);
    assert(!flushCompletionLog.writeIdx);
    const auto prior=gaokun_flush_epoch();
    irq(UINT32_MAX-1);
    assert(gaokun_wait_slice(nullptr,prior,1000,&spare));
    assert(!queued && !blocked && !wakes && spare==1037);

    native_adreno_register_display_wake([](void *) { checkPublished(); ++panels; },nullptr);
    native_adreno_arm_display_watch(0,0,submitted,false);
    onBlock=[] {
        irq(1); // Wrap and coalesce. Both callbacks must see the log already.
        assert(panels==1 && wakes==1);
        irq(1); // Repeated IRQ keeps the first timestamp.
        irq(4); // New progress must still be recorded without another wake.
    };
    assert(gaokun_wait_slice(nullptr,gaokun_flush_epoch(),5000,&spare));
    assert(queued==1 && blocked==1 && !cleared && wakes==1 && panels==1);
    assert(!sleeping && spare==1037 && slice==1000 && flushCompletionLog.writeIdx==3);
    checkRecord(UINT32_MAX-1,UINT32_MAX-1,30);
    checkRecord(UINT32_MAX,1,40);
    checkRecord(1,1,40);
    checkRecord(2,4,60);
    assert(!gaokun_flush_lookup_fence(5,nullptr,nullptr));
    struct Job { bool active; uint32_t fence; };
    Job jobs[]={{true,4},{true,1},{true,UINT32_MAX-1}};
    assert(gkcache::oldestActiveJob(jobs,true,1)==&jobs[2]);
    jobs[2].active=false;
    assert(gkcache::oldestActiveJob(jobs,true,1)==&jobs[1]);
    if(!fullJobRetirement())return 1;

    onBlock=nullptr;
    onQueue=[] { irq(5); }; // Re-arm after coalescing, then race registration.
    assert(gaokun_wait_slice(nullptr,gaokun_flush_epoch(),50,&spare));
    assert(queued==2 && blocked==1 && cleared==1 && wakes==2 && !sleeping && spare==1037);
    onQueue=nullptr;
    assert(gaokun_wait_slice(nullptr,gaokun_flush_epoch(),5000,&spare));
    assert(spare==37 && slice==1000);
    assert(gaokun_wait_slice(nullptr,gaokun_flush_epoch(),5000,&spare));
    assert(!spare && slice==37 && !sleeping);
    assert(!gaokun_wait_slice(nullptr,gaokun_flush_epoch(),1,&spare));
    if(!delayedPanelIrq())return 1;
    gaokun_flush_set_fence_word(nullptr);
    irq(7);
    assert(!gaokun_flush_lookup_fence(7,nullptr,nullptr) && wakes==3);
    std::puts("PASS flush accounting, full job, panel publication, delayed IRQ, wake coalescing and timeout budget");
}
