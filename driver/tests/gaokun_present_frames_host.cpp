// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run via gaokun_present_frames_host.py. Deterministic reentry at gate drops.
#include "GaokunCache.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>

namespace gkproof { uint64_t activeEnd=isolatedEnd; }
constexpr unsigned kIOReturnSuccess=0, ArmSmmu4KRead=1, NativeAdrenoRingFenceComplete=1;
constexpr int NativeAdrenoRingFenceTimeout=0;
using IOReturn=int;
constexpr unsigned page=16384, inputBytes=gkproof::bytes, bgraBytes=inputBytes/2;
#include "pages.inc"

bool locked;
void IOLockLock(int) {assert(!locked); locked=true;}
bool IOLockTryLock(int i) {if(locked)return false; IOLockLock(i); return true;}
void IOLockUnlock(int) {assert(locked); locked=false;}
uint64_t tick=1000000;
uint32_t gaokun_scan_waiter, gk_display_submit;
bool gaokun_descriptor_isolated() {return true;}
bool gaokun_descriptor_source() {return true;}
uint32_t gaokun_flush_epoch() {return 0;}
extern "C" bool gaokun_defer_surface_flush() {return false;}
extern "C" bool gaokun_can_await_flush() {return true;}
extern "C" void gaokun_rotation_wake(uint32_t *) {std::abort();}
extern "C" bool gaokun_wait_rotation(uint32_t *,uint32_t,uint32_t) {std::abort();}
extern "C" bool gaokun_wait_ordered(uint32_t *,uint32_t,unsigned,unsigned *) {std::abort();}
extern "C" void gaokun_display_gate_released() {}
uint64_t kvtophys(uint64_t) {std::abort();} // Only prepared descriptors are supplied.
namespace compute { constexpr uint32_t kCanaryRingHeader=1; }

struct Span {uint64_t offset,physical,bytes;};
struct NativeAdrenoMemory {
    Span runs[2];
    unsigned pins=0;
    bool imported() const {return true;}
    bool quarantined() const {return false;}
    bool readOnly() const {return false;}
    unsigned deviceReferences() const {return 1+pins;}
    size_t bytes() const {return inputBytes;}
    const Span *spans() const {return runs;}
    unsigned spanCount() const {return 2;}
};
struct Vm {
    struct Mapping {
        NativeAdrenoMemory *memory;
        uint64_t handle,iova,panelUs=0;
        unsigned permissions=3,shareability=2,spans=2,mapped_spans=2,jobs=0;
        bool coherent=true,writeback=false,panelSoftware=false,kernelManaged=false;
    } mappings_[2]{};
    bool attached_=true,poisoned_=false;
    size_t high_=2;
    uint64_t next=1;
    bool poisoned() const {return poisoned_;}
    uint64_t nextHandle() const {return next;}
    Mapping *find(uint64_t h) {
        assert(locked);
        for(auto &m:mappings_)if(m.handle==h)return &m;
        return nullptr;
    }
    bool mappingIsolated(size_t i) const {return i<high_ && mappings_[i].memory;}
    bool handleIsolated(uint64_t h) {return find(h)!=nullptr;}
    bool writeCombinedTrusted() const {return true;}
    unsigned retired=0;
    int retireJobAfterCompletion(uint64_t h);
    int holdJob(uint64_t h) {
        auto *m=find(h);
        assert(m && !m->jobs && !m->memory->pins);
        ++m->jobs; ++m->memory->pins;
        return 0;
    }
#include "GaokunLiveVm.inc"
};
struct Ring {
    uint32_t tail=10,done=10,cursor=10;
    unsigned incomplete=0;
    uint32_t completedFence() const {assert(locked);return cursor;}
    bool poisoned() const {return false;}
    uint32_t lastSubmitted() const {assert(locked);return tail;}
    int fenceValue(uint32_t *out) {assert(locked);*out=done;return 0;}
    int wait(uint32_t f,void *,unsigned,uint32_t *out) {
        assert(locked && cursor<=done && done<=tail);
        *out=done;
        if(done<f) {
            ++incomplete;
            return NativeAdrenoRingFenceTimeout;
        }
        cursor=done;
        return NativeAdrenoRingFenceComplete;
    }
    bool outstanding() const {return tail!=done;}
    int submitFramed(const uint32_t *,unsigned n,uint32_t *seq) {
        assert(locked && tail==done && n==4); *seq=++tail; return 0;
    }
} ring;
struct Submit {
    bool poisoned() const {return false;}
    int ensureTable(Vm *,int *,bool) {assert(locked);return 0;}
};
struct {unsigned published; int lock; Ring *ring; Vm *vm; Submit *submit;} g{1,0,&ring,nullptr,nullptr};
void (*duringWait)();

namespace gaokun {
#include "query.inc"
struct NmPort {static uint64_t monotonicUs() {return tick;}};
unsigned gaokun_runtime_hz() {return 60;}
bool gaokun_wc_pages(const NativeAdrenoMemory *) {return false;}
bool gaokun_sw_pages(const NativeAdrenoMemory *) {return true;}
struct Events {unsigned stopping=0;};
bool faulted(Events &) {return false;}
struct Platform {Events events;} platform;
struct Desktop {Vm vm; Ring *ring=&::ring; Submit submit; Platform *platform=&gaokun::platform;};
Desktop desktop,*published=&desktop;
struct Job {
    uint64_t pages[inputBytes/page]{},scanTarget=1,base=0;
    unsigned slot=0,seq=0;
    bool armed=true,pack565=true,paired=true,coherent=false,input8=false;
    struct {int publishForDevice(unsigned,unsigned,bool) {return 0;}} ro;
#include "issue.inc"
};
extern "C" void gaokun_release_scan(uint32_t);
struct Panel {
    Job job;
    int clock=0;
    unsigned stop=0,stopping=0,delivered[2]={4,4},frames=8,scanOnline=1;
    bool guardStream=true,postResize=true,guard120=false,postFenceRequested=true,flow=true;
    bool split=true,orderedScan=true,ubwcScanRequested=true,descriptorRequested=true;
    bool softwareView=true,nativeView=true;
    unsigned scanWaits=0,scanMisses=0,caughtUp=0,expiredBefore=0,expiredSeen=0;
    unsigned descriptorBad=0,descriptorRace=0,descriptorSlow=0,descriptorFast=2;
    unsigned swGrants=0,swUsed=0,swLost=0,wcUsed=0,wcLost=0,retries=0,rescued=0;
    unsigned syncSrc=0,fastSrc=0,paRetry=0,paZero=0,paRange=0,paAlign=0,paRecovered=0;
    unsigned busy=0,missPa=0,missVm=0,unmatched=0,raceSrc=0,changed=0;
    unsigned guarded=0,blocked=0,aborts=0,resumed=0,overlapped=0;
    uint64_t pendingHandle=0,submittedAt=0;
    unsigned yields=0,advanced=0,joined=0,lastOutsideUs=0;
    unsigned lateFence=0,lateCount=0,lateRetired=0,trialState=0;
    bool timed=false;
    bool ubwcFailed=false;
    struct {
        unsigned flips=2,ubwcErrors=0;
        bool active() const {return true;}
        bool held() const {return false;}
        void restore(bool) {std::abort();}
    } ubwcScan;
    gkproof::ScanFence scanFence{};
    gkproof::Recovery recovery{};
    void halt(unsigned) {std::abort();}
#include "wait.inc"
#include "catchup.inc"
    bool rotate(uint32_t fence,void *memory,Segment segment,void (*maintain)(void *),
                void *ctx,bool &discard,void (*reenter)()) {
        auto &s=desktop;
        auto &p=*s.platform;
        const unsigned accepted=frames,sourceBytes=job.input8?bgraBytes:inputBytes;
        const unsigned sourceCount=sourceBytes/page;
        constexpr bool useFullUbwc=true,overlap=true;
        const void *src=nullptr;
        auto grid=[](unsigned,int){std::abort();};
        int remember=0;
#include "source.inc"
        assert(locked && descriptorMatched && h && !pendingHandle);
        auto result=job.issueWith(s.vm,*s.ring,fence,va,h,[]{return 1u;});
        assert(!result && job.seq==fence+1);
#include "queued.inc"
        const auto prior=s.vm.retired;
        duringWait=reenter;
        uint64_t relock=0;
        result=waitOutside(s,h,relock);
        assert(!result && locked && !duringWait && !pendingHandle && s.vm.retired==prior+1);
#include "complete.inc"
        gaokun_live_drop();
        job.armed=true;
        ++frames;
        job.slot^=1;
        return true;
    }
} panel,*livePanel=&panel;
#include "capture.inc"
#include "unmap.inc"
int frontResult(bool ok,bool discard) {
    const bool drop=livePanel->split && livePanel->get(livePanel->stop);
#include "front.inc"
}
}
#define GK_BOOT_ARG(key,p,size) ((*(p)=1),true)
namespace gkcache {
#include "methods.inc"
}

int Vm::retireJobAfterCompletion(uint64_t h) {
    auto *held=find(h);
    assert(held && held->jobs==1 && held->memory->pins==1);
    assert(h==gaokun::panel.pendingHandle && ring.completedFence()>=gaokun::panel.job.seq);
    --held->jobs;
    --held->memory->pins;
    ++retired;
    return 0;
}

// Ring execution is simulated. waitOutside, finish and the unmap join are
// real, so neither a wake nor an unrelated producer can retire this job.
extern "C" bool gaokun_wait_slice(uint32_t *key,uint32_t,unsigned room,unsigned *spare) {
    const auto &p=gaokun::panel;
    assert(!locked && !key && room && *spare>=room && p.pendingHandle && !p.job.armed);
    assert(ring.done<p.job.seq && ring.cursor==ring.done);
    ++tick;
    if(duringWait) {
        auto callback=duringWait;
        duringWait=nullptr;
        callback();
        // Return a spurious wake if the callback only queued another producer.
    } else ring.done=p.job.seq;
    return true;
}

namespace {
using gaokun::panel;
auto &vm=gaokun::desktop.vm;
auto &slots=vm.mappings_;
NativeAdrenoMemory memory[2]{};
unsigned submitted=0,rotated=0,discarded=0,grants=0;
struct Client {
    Vm *vm_=&vm;
    Ring *ring_=&ring;
    uint64_t panelFence_=0,lastManifestSequence_=0;
    gkcache::Manifest access_request_{};
    gkcache::Plan resolved_{};
    uint32_t query(gkproof::Request q) {
#include "consume.inc"
        return reply;
    }
} client;
void replace(unsigned i,bool wb) {
    assert(locked && !memory[i].pins);
    slots[i]={&memory[i],vm.next++,gkproof::frameBase+i*gkproof::bytes};
    slots[i].coherent=wb;
}
void reset(bool wb) {
    assert(!locked && !gkcache::rotationPending() && !panel.scanFence.active() && !panel.pendingHandle);
    IOLockLock(0);
    for(unsigned i=0;i<2;++i) {
        const uint64_t pa=0x100000000ULL+i*0x10000000ULL;
        memory[i].runs[0]={0,pa,inputBytes-page};
        memory[i].runs[1]={inputBytes-page,pa+inputBytes,page};
        replace(i,wb);
    }
    IOLockUnlock(0);
}
uint32_t produce(unsigned i,bool expectGrant,bool stale=false) {
    assert(!locked);
    tick+=16667;
    IOLockLock(0);
    assert(gkcache::beforeSubmit());
    auto &m=client.access_request_;
    m.sequence=++client.lastManifestSequence_;
    m.flags=3; m.count=1;
    m.entries[0]={i+1,0,0x80000000u|uint32_t(inputBytes/4096)};
    assert(client.resolved_.resolve(m,[](uint64_t token,uint64_t &h,uint64_t &bytes,unsigned &flags) {
        if(token<1 || token>2)return false;
        h=slots[token-1].handle; bytes=inputBytes; flags=3; return true;
    })==gkcache::Complete);
    ++submitted;
    const auto f=gk_display_submit=++ring.tail;
    client.panelFence_=f;
    const auto va=slots[i].iova;
    const auto reply=client.query({stale?f-2:f,va});
    if(bool(reply)!=expectGrant)
        std::fprintf(stderr,"submit %u fence %u expected grant=%u got=%u recovery=%u run=%u age=%llu\n",
                     submitted,f,unsigned(expectGrant),unsigned(bool(reply)),panel.recovery.remaining,
                     gkcache::stream.run,(unsigned long long)(tick-gkcache::stream.changed));
    assert(reply==(expectGrant?gkproof::granted:0u) && !client.panelFence_);
    if(stale)assert(!client.query({f,va})); // A negative query is also one-shot.
    if(reply) {
        ++grants;
        assert(gkcache::handoff.active()==f && gkcache::handoff.handle==slots[i].handle &&
               gkcache::handoff.va==va);
    } else assert(!gkcache::rotationPending());
    IOLockUnlock(0);
    return f;
}
uint64_t segment(void *md,uint64_t pos,uint64_t *length) {
    assert(!locked && (pos==0 || pos==inputBytes-page));
    auto &span=static_cast<NativeAdrenoMemory *>(md)->runs[pos!=0];
    *length=span.bytes;
    return span.physical;
}
enum Change {None,Remap,LastPage,JoinedReuse};
struct Maintenance {unsigned slot; Change change; unsigned calls;};
void maintain(void *ctx) {
    auto &m=*static_cast<Maintenance *>(ctx);
    assert(!locked && ++m.calls==1);
    IOLockLock(0);
    if(m.change==Remap)replace(m.slot,false); // Same VA, descriptor and physical pages.
    if(m.change==LastPage) {
        // A second import replaces the mapping during maintenance. The
        // display descriptor stays pinned and still names the old tail.
        replace(m.slot,false);
        memory[m.slot].runs[1].physical+=page;
    }
    IOLockUnlock(0);
}
void display(unsigned i,uint32_t f,Change change=None,void (*reenter)()=nullptr) {
    uint32_t issued=0,done=0,detail[3]{};
    const bool granted=gkcache::rotationPending();
    const bool ready=ring.done==f;
    assert(gaokun::gaokun_display_query(0,&issued,&done,detail) && issued==f && done==ring.done);
    assert(panel.scanFence.active()==(granted || ready?0:f));
    if(!ready) {
        assert(done<f);
        ring.done=f;
        assert(gaokun::gaokun_display_query(f,&issued,&done,detail) && done==f);
    }
    const auto oldSeq=panel.job.seq,oldSlot=panel.job.slot;
    const auto stamp=slots[i].panelUs,handle=slots[i].handle;
    bool discard=false;
    Maintenance context{i,change,0};
    const auto wb=slots[i].coherent;
    auto pinned=memory[i];
    const bool ok=panel.rotate(f,&pinned,segment,maintain,&context,discard,reenter);
    const bool accepted=change==None || change==JoinedReuse;
    assert(gaokun::frontResult(ok,discard)==(accepted?1:-1));
    gaokun::gaokun_release_scan(f); // Matching display guard, possibly after reentry.
    assert(!locked && !panel.scanFence.active() && panel.job.armed && !panel.pendingHandle);
    assert(!memory[0].pins && !memory[1].pins && context.calls==unsigned(!wb));
    if(accepted) {
        assert(ok && !discard && panel.job.seq==f+1 && panel.job.slot!=oldSlot);
        if(change==JoinedReuse) {
            assert(slots[i].handle!=handle && !slots[i].panelUs);
            assert(slots[i].iova==gkproof::frameBase+i*gkproof::bytes);
        } else assert(slots[i].handle==handle && slots[i].panelUs==tick && slots[i].panelUs>stamp);
        ++rotated;
    } else {
        // A live UBWC front must remain unchanged. No new job or proof.
        assert(!ok && panel.job.seq==oldSeq && panel.job.slot==oldSlot && ring.tail==f);
        assert(slots[i].handle!=handle && !slots[i].panelUs && !panel.ubwcFailed);
        if(change==Remap)assert(discard);
        else assert(memory[i].runs[1].physical!=pinned.runs[1].physical);
        ++discarded;
    }
}
void warm() {
    // First observations publish a mapping proof. Steady state comes later.
    for(unsigned n=0;n<14;++n)display(n%2,produce(n%2,n>=11));
}
uint32_t nested;
void sameSource() {
    assert(panel.pendingHandle==slots[0].handle && memory[0].pins==1);
    nested=produce(0,false);
}
void sameSourceAlreadyDone() {
    sameSource();
    // Both the rotation and the next render complete during one lock drop.
    // One DMA read can cover both. Each still needs its own display turn.
    ring.done=nested;
}
void otherSource() {
    assert(panel.pendingHandle==slots[0].handle && memory[0].pins==1);
    nested=produce(1,true);
}
void recycleAfterJoin() {
    // The unmap joins the old rotation, then another producer uses the
    // same physical pages, slot and VA before waitOutside reacquires.
    assert(!locked && panel.pendingHandle==slots[0].handle && memory[0].pins==1);
    IOLockLock(0);
    const auto prior=vm.retired;
    ring.done=panel.job.seq;
    gaokun::gaokun_live_before_unmap(&vm,slots[0].handle);
    assert(!panel.pendingHandle && !memory[0].pins && vm.retired==prior+1);
    replace(0,false);
    IOLockUnlock(0);
    nested=produce(0,false);
}
} // namespace

int main() {
    g.vm=&vm;
    g.submit=&gaokun::desktop.submit;
    reset(true);
    warm();
    display(0,produce(0,true),None,otherSource);
    assert(panel.overlapped==1 && gkcache::handoff.active()==nested && ring.done<nested);
    display(1,nested);
    display(0,produce(0,true),None,sameSource);
    assert(panel.blocked==1 && !gkcache::rotationPending() && ring.done<nested);
    display(0,nested); // Pending read vetoed the grant, not the next completed scan.
    display(1,produce(1,false,true));
    display(1,produce(1,false));
    reset(false);
    warm();
    display(0,produce(0,true),Remap);
    assert(panel.descriptorRace==1 && gkcache::rotationPending());
    tick+=gkproof::Handoff::budget;
    display(0,produce(0,false)); // Identical pages, new mapping, first clean frame.
    assert(panel.recovery.remaining==gkproof::Recovery::proofs && panel.aborts==0);
    display(1,produce(1,false),LastPage);
    assert(panel.missVm==1 && !gkcache::rotationPending());
    display(1,produce(1,false)); // Rebuild every page, including the changed tail.
    // At 60 Hz the eighth post-expiry interval ends the cooldown. Four
    // completions later the stream must learn the replacement handle too.
    for(unsigned n=0;n<24;++n) {
        display(n%2,produce(n%2,n>=18));
        if(n==4)assert(panel.recovery.remaining==4);
        if(n==5)assert(panel.recovery.remaining==3);
        if(n==8)assert(panel.resumed==1 && !panel.recovery.remaining);
        if(n==9)assert(!gkcache::stream.hasTarget(slots[0].handle));
        if(n==10)assert(gkcache::stream.hasTarget(slots[0].handle) && !gkcache::stream.run);
        if(n==17)assert(tick-gkcache::stream.changed<gkproof::Recovery::cooldown);
    }
    assert(panel.resumed==1 && !panel.recovery.remaining && !panel.aborts);
    display(0,produce(0,true),JoinedReuse,recycleAfterJoin);
    assert(panel.joined==1 && !slots[0].panelUs && ring.done<nested);
    display(0,nested);
    assert(slots[0].panelUs && slots[0].panelSoftware && panel.job.seq==nested+1);
    const auto blocked=panel.blocked;
    display(0,produce(0,false),None,sameSourceAlreadyDone);
    assert(panel.blocked==blocked+1 && ring.cursor==nested && panel.job.seq+1==nested);
    display(0,nested);
    assert(panel.job.seq==nested+1 && ring.cursor==nested+1);
    assert(vm.retired==rotated && panel.yields==rotated && panel.advanced==4);
    assert(ring.incomplete==rotated+2 && !panel.lateCount);
    assert(!gkcache::rotationPending() && rotated+discarded==submitted);
    assert(gkcache::handoffStats[gkproof::Handoff::Expired]==1 &&
           gkcache::handoffStats[gkproof::Handoff::Different]==0 &&
           gkcache::handoffStats[gkproof::Handoff::Queued]==grants-1);
    std::printf("PASS submitted=%u rotated=%u rejected=%u grants=%u overlap=%u blocked=%u resumed=%u"
                " joined=%u retired=%u incomplete=%u\n",submitted,rotated,discarded,grants,
                panel.overlapped,panel.blocked,panel.resumed,panel.joined,vm.retired,ring.incomplete);
}
