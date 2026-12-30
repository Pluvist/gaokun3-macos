// SPDX-License-Identifier: BSD-2-Clause-Patent
// Real stable retirement, IRQ log and accounting. Host clock, CP word, VM and XNU.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include "GaokunCache.h"
using event_t = uint32_t *;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_AWAKENED, THREAD_TIMED_OUT, NSEC_PER_USEC=1000 };
bool preemption_enabled() { return true; }
bool ml_get_interrupts_enabled() { return true; }
bool ml_at_interrupt_context() { return false; }
int current_thread() { return 1; }
event_t queued;
unsigned wakes,blocks;
void (*onBlock)();
void thread_wakeup(event_t e) { assert(e && e==queued); ++wakes; }
void clear_wait(int,int) { assert(false); }
int thread_block(void *) {
    assert(queued && onBlock);
    ++blocks;
    const auto before=wakes;
    onBlock();
    queued=nullptr;
    onBlock=nullptr;
    return wakes==before ? THREAD_TIMED_OUT : THREAD_AWAKENED;
}
int assert_wait_timeout(event_t e,int how,unsigned us,unsigned scale) {
    assert(e && !queued && onBlock && how==THREAD_UNINT && us==1000 && scale==NSEC_PER_USEC);
    queued=e;
    return THREAD_WAITING;
}
uint64_t ticks;
uint64_t mach_absolute_time() { return ticks; }
void absolutetime_to_nanoseconds(uint64_t t,uint64_t *ns) { *ns=t; }
#include "GaokunWait.inc"

using namespace gaokun::appusage;
using IOReturn = int;
enum { kIOReturnSuccess, kIOReturnNotReady, kIOReturnIOError };
enum NativeAdrenoRingFence {
    NativeAdrenoRingFenceComplete, NativeAdrenoRingFenceTimeout, NativeAdrenoRingFencePoisoned
};
struct Ring {
    uint32_t done=0, polls=0, target=0;
    bool fault=false;
    NativeAdrenoRingFence observeFence(uint32_t f,void *,int,uint32_t *out) {
        ++polls;
        target=f;
        *out=done;
        if(fault)return NativeAdrenoRingFencePoisoned;
        return fenceAtOrBefore(f,done)?NativeAdrenoRingFenceComplete:NativeAdrenoRingFenceTimeout;
    }
};
namespace gkcache {
Counters stats{};
bool singleClient(const NativeAdrenoVm *) { return false; }
}
class NativeAdrenoVm {
public:
    uint32_t released[64]{}, count=0, fail=0;
    bool cacheScopedReady() const { return false; }
    int retireJobAfterCompletion(uint64_t h) {
        assert(count<64 && h && h<=UINT32_MAX);
        released[count++]=uint32_t(h);
        return h==fail;
    }
    int acquireImported(const uint64_t *,size_t,bool,gkcache::PinLookup,
                        const gkcache::RetireScope &) { return 0; }
};
struct NativeAdrenoSubmit {
    struct Job {
        bool active=false, scoped=false;
        uint32_t fence=0;
        NativeAdrenoVm *vm=nullptr;
        uint64_t handles[1]{}, writeMask[1]{}, vm_next=0, submit_ns=0, accounting_gen=0;
        size_t count=0;
        ClientSlot *accounting=nullptr;
    } jobs_[32]{};
    Ring *ring_;
    NativeAdrenoVm *vm_;
    bool attached_=true, poisoned_=false;
    struct { unsigned references_retired=0, completed=0; } stats_{};
    RingTimeline timeline_{};
    int poison() { poisoned_=true; return kIOReturnIOError; }
    int release(Job &);
    int retireUpTo(uint32_t);
    int retireCompleted();
};
unsigned lookups;
uint32_t late;
volatile uint32_t dma;
void irq(uint32_t f) { dma=f; ticks+=100; signalFlush(); }
bool countedLookup(uint32_t target,uint32_t *f,uint64_t *t) {
    ++lookups;
    const bool ok=gaokun_flush_lookup_fence(target,f,t);
    if(late && lookups==1) { irq(late); ticks+=400; } // distinguish IRQ time from retirement
    return ok;
}
#define gaokun_flush_lookup_fence countedLookup
#include "retire.inc"
#undef gaokun_flush_lookup_fence

struct Fixture {
    Ring ring{};
    NativeAdrenoVm vm{};
    NativeAdrenoSubmit q{};
    ClientSlot clients[32]{};
    Fixture() {
        q.ring_=&ring;
        q.vm_=&vm;
        flushCompletionLog={};
        gaokun_flush_set_fence_word(&dma);
        lookups=late=0;
        ticks=1000;
    }
    NativeAdrenoSubmit::Job &enqueue(unsigned i,uint32_t fence) {
        auto &j=q.jobs_[(i*19+7)%32]; // deliberately out of FIFO order
        assert(!j.active);
        j.active=true;
        j.vm=&vm;
        j.count=1;
        j.fence=j.handles[0]=fence;
        j.submit_ns=100+i;
        j.accounting=&clients[i];
        j.accounting_gen=clients[i].gen=2;
        return j;
    }
    void check(unsigned n,uint32_t base) const {
        assert(q.stats_.completed==n && q.stats_.references_retired==n && vm.count==n);
        for(unsigned i=0;i<n;++i)assert(vm.released[i]==base+i);
    }
};

// Compare the real retirement path to an independent per-job lookup of every
// credit, including uneven groups and a missing tail. The IRQ log wraps first.
void burst(unsigned step) {
    Fixture f;
    for(unsigned n=1;n<=80;++n)irq(n);
    for(unsigned i=0;i<32;++i)f.enqueue(i,81+i);
    for(unsigned n=step;n && n<=32;n+=step) {
        irq(80+n);
        irq(80+n); // duplicate must preserve first ticks
    }
    f.ring.done=112;
    ticks+=5000;
    ClientSlot oracle[32]{};
    RetireEntry entries[32]{};
    for(unsigned i=0;i<32;++i) {
        auto &e=entries[i];
        e.slot=&oracle[i];
        e.gen=oracle[i].gen=2;
        e.submitNs=100+i;
        e.fence=81+i;
        e.hasStamp=gaokun_flush_lookup_fence(e.fence,&e.stampFence,&e.stampNs);
    }
    RingTimeline expected{};
    expected.retireBatch(entries,32,ticks);
    assert(!f.q.retireCompleted() && f.ring.polls==1 && f.ring.target==81);
    f.check(32,81);
    assert(f.q.timeline_.lastRetiredEndNs==expected.lastRetiredEndNs);
    for(unsigned i=0;i<32;++i)
        assert(f.clients[i].ledger.readAccumulatedGpuNs()==oracle[i].ledger.readAccumulatedGpuNs());
    const unsigned want=BASELINE || !step ? 32 : 32/step+32%step;
    assert(lookups==want);
    assert(!f.q.retireCompleted() && f.ring.polls==1 && lookups==want);
    if(step==1 || step==4 || step==32 || !step)
        std::printf("irq_group=%u cp_reads=%u log_scans=%u released=%u\n",
                    step,f.ring.polls,lookups,f.vm.count);
}

// Real XNU wait protocol over mocked scheduler calls. Share one IRQ across
// distinct ledger generations, then finish another batch without a wake.
bool splitWake() {
    Fixture f;
    // Put the first group in the final log slot. The second IRQ will publish
    // into slot zero after the first successful lookup, while we retire.
    constexpr uint32_t base=kCompletionLogSize-1;
    for(uint32_t i=1;i<=base;++i) { dma=i; ticks=i; signalFlush(); }
    ticks=1000;
    LedgerPool pool{};
    uint64_t ga=0,old=0,gb=0;
    auto *a=pool.acquire(1,"first",ga);
    auto *closed=pool.acquire(2,"closed",old);
    pool.markClosing(closed,old);
    pool.release(closed,old);
    auto *b=pool.acquire(3,"reused",gb);
    assert(a && b && b==closed && gb!=old && gb!=ga);
    for(unsigned i=0;i<32;++i) {
        auto &j=f.enqueue(i,base+i+1);
        j.accounting=i%2 ? b : a;
        j.accounting_gen=i%2 ? gb : ga;
    }
    unsigned spare=1500;
    auto epoch=gaokun_flush_epoch();
    assert(!f.q.retireCompleted() && !f.vm.count);
    onBlock=[] { irq(base+8); irq(base+8); dma=base+16; };
    assert(gaokun_wait_slice(nullptr,epoch,1500,&spare));
    assert(!queued && !sleeping && blocks==1 && wakes==1 && spare==1500);
    // The first successful lookup covers 8 jobs. Job 16 signals before the
    // next job is examined. The cached stamp must end exactly at job 8.
    late=f.ring.done=dma;
    assert(!f.q.retireCompleted() && lookups==(BASELINE?16u:2u));
    f.check(16,base+1);
    assert(flushCompletionLog.writeIdx==kCompletionLogSize+1);
    assert(f.q.timeline_.lastRetiredEndNs==1300 && ticks==1700);
    const auto credit=[&](uint64_t expected) {
        const auto x=a->ledger.readAccumulatedGpuNs(), y=b->ledger.readAccumulatedGpuNs();
        if(x==expected && y==expected)return true;
        std::fprintf(stderr,"ledger mismatch expected_each=%llu first=%llu reused=%llu\n",
                     (unsigned long long)expected,(unsigned long long)x,(unsigned long long)y);
        return false;
    };
    // [100,1100] and [1100,1300] split evenly, independent of retireBatch.
    if(!credit(600))return false;
    epoch=gaokun_flush_epoch();
    onBlock=[] { dma=base+32; ticks+=1000000; };
    assert(gaokun_wait_slice(nullptr,epoch,1500,&spare));
    assert(!queued && !sleeping && blocks==2 && wakes==1 && spare==500);
    f.ring.done=dma;
    assert(!f.q.retireCompleted() && lookups==(BASELINE?32u:18u));
    f.check(32,base+1);
    irq(base+32); // delayed notification after all jobs were already released
    assert(!f.q.retireCompleted() && f.ring.polls==3 && wakes==1);
    f.check(32,base+1);
    if(!credit(500800))return false;
    for(auto *slot : {a,b}) {
        assert(slot->ledger.drainPendingCoalitionNs()==500800);
        assert(!slot->ledger.drainPendingCoalitionNs());
    }
    std::puts("PASS split wake, timeout, ledger reuse, credits=500800+500800 ns");
    return true;
}
int main() {
    for(unsigned step=0;step<=32;++step)burst(step);
    if(!splitWake())return 1;
    {
        Fixture f;
        for(unsigned i=0;i<32;++i)f.enqueue(i,1+i);
        irq(16);
        assert(!f.q.retireCompleted() && !f.vm.count && !lookups); // IRQ alone cannot retire
        f.ring.done=16;
        assert(!f.q.retireCompleted() && !f.q.retireCompleted());
        f.check(16,1);
        for(unsigned i=0;i<16;++i)f.enqueue(i,33+i);
        f.ring.done=48;
        irq(48);
        assert(!f.q.retireCompleted() && f.ring.target==17 && f.ring.polls==4);
        f.check(48,1);
    }
    {
        Fixture f;
        for(unsigned i=0;i<8;++i)f.enqueue(i,1+i);
        late=f.ring.done=8; // IRQ arrives immediately after lookup miss
        assert(!f.q.retireCompleted() && lookups==(BASELINE?8u:2u));
        f.check(8,1);
    }
    {
        Fixture f;
        for(unsigned i=0;i<8;++i)f.enqueue(i,1+i);
        f.ring.done=4;
        irq(8); // newer than the locked observation: no reuse into this batch
        assert(!f.q.retireCompleted() && lookups==4);
        f.check(4,1);
        f.ring.done=8;
        assert(!f.q.retireCompleted() && lookups==(BASELINE?8u:5u));
        f.check(8,1);
    }
    {
        Fixture f;
        for(unsigned i=0;i<4;++i)f.enqueue(i,1+i);
        ticks=1;
        irq(4); // stamp 101 predates jobs 3 and 4
        ticks=1000;
        f.ring.done=4;
        assert(!f.q.retireCompleted() && lookups==(BASELINE?4u:3u));
        assert(f.q.timeline_.lastRetiredEndNs==1000);
        f.check(4,1);
    }
    {
        Fixture f;
        const uint32_t ids[]={UINT32_MAX-4,UINT32_MAX-1,1,3};
        for(unsigned i=0;i<4;++i)f.enqueue(i,ids[i]);
        irq(1);
        irq(3);
        f.ring.done=3;
        assert(!f.q.retireCompleted() && lookups==(BASELINE?4u:2u));
        assert(f.vm.count==4 && f.ring.target==ids[0]);
        for(unsigned i=0;i<4;++i)assert(f.vm.released[i]==ids[i]);
    }
    {
        Fixture f;
        for(unsigned i=0;i<4;++i)f.enqueue(i,1+i);
        irq(4);
        f.ring.done=4;
        f.vm.fail=3;
        assert(f.q.retireCompleted()==kIOReturnIOError && f.q.poisoned_);
        assert(f.q.stats_.completed==2 && f.vm.count==3 && f.vm.released[2]==3);
        assert(f.clients[1].ledger.readAccumulatedGpuNs() && !f.clients[2].ledger.readAccumulatedGpuNs());
        assert(f.q.retireCompleted()==kIOReturnNotReady && f.vm.count==3);
    }
    {
        Fixture f;
        f.enqueue(0,1);
        f.ring.fault=true;
        assert(f.q.retireCompleted()==kIOReturnIOError && !f.vm.count && !lookups);
    }
    std::puts("PASS FIFO, per-client credits, delayed IRQ, slot reuse and faults");
}
