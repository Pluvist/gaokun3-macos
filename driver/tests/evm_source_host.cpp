// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 -Wall -Wextra -Werror tests/evm_source_host.cpp -o evm
#include "../gpu/native/GaokunCache.h"
#include <cassert>
#include <cstdio>
#ifdef EVM_LIVE
#include <mutex>
#include <thread>
#endif

namespace {
constexpr unsigned ArmSmmu4KRead=1;
constexpr size_t page=16384, pages=gkproof::bytes/page, small=1024;
constexpr size_t a=small, b=small+1;
constexpr uint64_t base=gkproof::frameBase;
#ifdef EVM_LIVE
constexpr size_t inputBytes=gkproof::bytes,bgraBytes=inputBytes/2;
#include "evm_pages.inc"
#endif
unsigned probes,comparisons;
struct Span { size_t offset; uint64_t physical; size_t bytes; };
struct NativeAdrenoMemory {
    bool owned=false, quarantine=false;
    size_t size=page;
    const Span *runs=nullptr;
    bool quarantined() const { ++probes; return quarantine; }
    bool imported() const { return !owned; }
    bool readOnly() const { return false; }
    unsigned deviceReferences() const { return 1; }
    size_t bytes() const { return size; }
    const Span *spans() const { return runs; }
    size_t spanCount() const { return runs ? pages : 0; }
};
struct Vm {
    struct Mapping {
        NativeAdrenoMemory *memory=nullptr;
        uint64_t handle=0, iova=0, panelUs=0;
        unsigned permissions=3, shareability=2, spans=pages, mapped_spans=pages, jobs=0;
        bool coherent=false, writeback=false, panelSoftware=false, kernelManaged=false;
    } mappings_[b+1]{};
    size_t high_=b+1;
    bool attached_=true, poisoned_=false, indexed=true;
    uint32_t aliased[(b+32)/32]{};
    bool mappingIsolated(size_t slot) const {
        assert(slot<high_);
        return indexed && mappings_[slot].memory && !gkcache::aliasBit(aliased,slot);
    }
    Mapping *find(uint64_t h) {
        for(size_t i=0;i<high_;++i)if(mappings_[i].handle==h)return &mappings_[i];
        return nullptr;
    }
    bool writeCombinedTrusted() const { return true; }
#define GK3_PACKED_TEST 1
#ifdef EVM_LIVE
#include "evm_vm.inc"
#else
#include "../gpu/native/GaokunLiveVm.inc"
#endif
#undef GK3_PACKED_TEST
};

// One discontiguous span per CPU page. Count memory visits independently
// of the page comparisons, which must still run on every successful probe.
struct Frame {
    Span runs[pages]{};
    uint64_t expected[pages]{};
    NativeAdrenoMemory mem{false,false,gkproof::bytes,runs};
    explicit Frame(uint64_t start) {
        for(size_t i=0;i<pages;++i) {
            expected[i]=start+2*i*page;
            runs[i]={i*page,expected[i],page};
        }
    }
    bool matches(const Span *spans,size_t count) const {
        ++comparisons;
#ifdef EVM_LIVE
        return samePages(expected,spans,count);
#else
        if(!spans || count!=pages)return false;
        for(size_t i=0;i<count;++i) {
            if(spans[i].offset!=i*page || spans[i].bytes!=page ||
               spans[i].physical!=expected[i])return false;
        }
        return true;
#endif
    }
};
Vm vm;
Frame front(0x100000000ULL),back(0x110000000ULL);
NativeAdrenoMemory windows[small];

void lookup(const Frame &frame,size_t slot=SIZE_MAX,uint64_t first=base,
            uint64_t end=gkproof::frameEnd(),size_t bytes=gkproof::bytes) {
    uint64_t va=123,h=456;
    bool coherent=true;
    probes=comparisons=0;
    const bool ok=vm.compositorSource(first,end,bytes,
        [&](const Span *spans,size_t n){return frame.matches(spans,n);},va,h,coherent);
    assert(ok==(slot!=SIZE_MAX));
    if(ok) {
        const auto &m=vm.mappings_[slot];
        assert(h==m.handle && va==m.iova && coherent==m.coherent && comparisons);
    } else assert(va==123 && h==456 && coherent);
}

void repeat() {
    for(size_t i=0;i<small;++i)vm.mappings_[i]={&windows[i],i+1,base+i*page};
    vm.mappings_[a]={&front.mem,2001,base+small*page};
    vm.mappings_[b]={&back.mem,2002,base+small*page+gkproof::bytes};
    vm.mappings_[b].coherent=true;
    lookup(front,a);
    const unsigned cold=probes;
    lookup(back,b);
    unsigned visits=0;
    for(unsigned i=0;i<120;++i) {
        const auto &frame=i%2?back:front;
        const auto slot=i%2?b:a;
        lookup(frame,slot);
        visits+=probes;
        lookup(frame,slot); // post-maintenance revalidation
        visits+=probes;
#ifdef EVM_BASELINE
        assert(comparisons==1+i%2);
#else
        assert(comparisons==1);
#endif
    }
    std::printf("EVM cold=%u, 240 warm lookups=%u memory visits\n",cold,visits);
#ifdef EVM_BASELINE
    assert(cold==small+1 && visits==120*(2*small+3));
#else
    assert(cold==small+1 && visits<=360);
#endif
}

void invalidation() {
    auto &m=vm.mappings_[b];
    // A newly inserted earlier alias wins in slot order. Also exercise
    // the conservative path with an unavailable/overflowed alias index.
    const auto old=vm.mappings_[0];
    vm.mappings_[0]={&back.mem,3001,base+4*gkproof::bytes};
    gkcache::setAliasBit(vm.aliased,0);
    gkcache::setAliasBit(vm.aliased,b);
    lookup(back,0);
    vm.mappings_[0]=old;
    gkcache::clearAliasBit(vm.aliased,0);
    gkcache::clearAliasBit(vm.aliased,b);
    lookup(back,b);
    vm.indexed=false;
    vm.mappings_[0]={&back.mem,3002,base+4*gkproof::bytes};
    lookup(back,0);
    vm.mappings_[0]=old;
    lookup(back,b);
    vm.indexed=true;
    // Reuse of the same slot must return the current identity and policy.
    vm.high_=b;
    lookup(back);
    vm.high_=b+1;
    m={};
    lookup(back);
    m={&back.mem,4001,base+6*gkproof::bytes};
    lookup(back,b);
    back.runs[pages-1].physical+=page;
    lookup(back);
    assert(comparisons==2); // no duplicate full walk on a hint miss
    back.runs[pages-1].physical-=page;
    m.permissions=2; lookup(back); m.permissions=3;
    m.handle=0; lookup(back); m.handle=4002;
    m.memory=nullptr; lookup(back); m.memory=&back.mem;
    back.mem.quarantine=true; lookup(back); back.mem.quarantine=false;
    back.mem.owned=true; lookup(back); back.mem.owned=false;
    back.mem.size-=page; lookup(back); back.mem.size+=page;
    lookup(back,SIZE_MAX,m.iova+1);
    lookup(back,SIZE_MAX,base,m.iova+gkproof::bytes-1);
    lookup(back,b,m.iova,m.iova+gkproof::bytes);
    lookup(back,SIZE_MAX,base,base);
    lookup(back,SIZE_MAX,base,base+page);
    lookup(back,SIZE_MAX,base,gkproof::frameEnd(),0);
    vm.attached_=false; lookup(back); vm.attached_=true;
    vm.poisoned_=true; lookup(back); vm.poisoned_=false;
    lookup(back,b);
}

#ifdef EVM_LIVE
// A smaller BGRA frame can match a prefix of two different full-size
// imports. Losing isolation must restore slot order even on a warm hit.
void partialAlias() {
    auto check=[&](size_t bytes,size_t slot) {
        uint64_t va=0,h=0;
        bool coherent=false;
        assert(vm.compositorSource(base,gkproof::frameEnd(),bytes,
            [&](const Span *spans,size_t n){return samePages(back.expected,spans,n,bytes);},
            va,h,coherent));
        assert(h==vm.mappings_[slot].handle && va==vm.mappings_[slot].iova);
    };
    check(bgraBytes,b);
    for(size_t i=0;i<bgraBytes/page;++i)front.runs[i].physical=back.expected[i];
    gkcache::setAliasBit(vm.aliased,a);
    gkcache::setAliasBit(vm.aliased,b);
    check(bgraBytes,a);
    check(inputBytes,b);
    for(size_t i=0;i<bgraBytes/page;++i)front.runs[i].physical=front.expected[i];
    gkcache::clearAliasBit(vm.aliased,a);
    gkcache::clearAliasBit(vm.aliased,b);
    check(bgraBytes,b);
}

// The presenter only publishes panelUs after a completed rotation. Exercise
// its actual gate with a coherent import, including stale completion after
// unmap and a late cancellation from before the producer counter wrapped.
struct NmPort { static uint64_t monotonicUs() {return 1234;} };
bool gaokun_descriptor_isolated() {return vm.indexed;}
bool gaokun_wc_pages(const NativeAdrenoMemory *) {return false;}
bool gaokun_sw_pages(const NativeAdrenoMemory *) {return false;}
void complete(uint64_t h,uint64_t va,unsigned result,uint64_t pendingHandle=0) {
    struct {Vm &vm;} s{vm};
    struct {bool input8=false;} job;
    struct {bool completed(uint64_t) {return false;}} recovery;
    constexpr bool postFenceRequested=true,descriptorMatched=true,overlap=true;
    constexpr bool descriptorWc=false,descriptorSw=false,flow=false;
    unsigned stop=0,resumed=0;
    auto get=[](unsigned n){return n;};
    auto bump=[](unsigned &n){++n;};
#include "evm_completion.inc"
}
void remapDuringWait() {
    std::mutex gate;
    gkproof::ScanFence scan;
    constexpr auto producer=UINT32_MAX-1;
    uint64_t h=0,va=0;
    bool coherent=false;
    auto match=[](const Span *spans,size_t n){return back.matches(spans,n);};
    std::unique_lock<std::mutex> guard(gate);
    vm.mappings_[b].coherent=true;
    assert(scan.reserve(producer,UINT64_MAX-10));
    assert(vm.compositorSource(base,gkproof::frameEnd(),inputBytes,match,va,h,coherent));
    assert(coherent && !vm.mappings_[b].panelUs);
    // Waiting for the ring drops the driver gate. Only scalar identities
    // cross this boundary. Another client now recycles the exact VA/slot.
    std::thread client([&] {
        std::lock_guard<std::mutex> lock(gate);
        vm.mappings_[b]={};
        vm.high_=b;
        lookup(back);
        vm.mappings_[b]={&back.mem,UINT64_MAX-1,va};
        vm.mappings_[b].coherent=true;
        vm.high_=b+1;
        assert(!scan.remaining(3) && scan.release(producer));
        assert(!scan.reserve(UINT32_MAX,4) && !scan.reserve(0,4) && scan.reserve(1,4));
    });
    guard.unlock();
    client.join();
    guard.lock();
    assert(!scan.release(producer) && scan.active()==1);
    uint64_t current=0,nextVa=0;
    assert(vm.compositorSource(base,gkproof::frameEnd(),inputBytes,match,nextVa,current,coherent));
    assert(va==nextVa && coherent && current==UINT64_MAX-1 && h!=current);
    complete(h,va,0); // previous import finished after slot reuse
    complete(current,va,20); // failed issue
    complete(current,va,0,current); // still pending
    assert(!vm.mappings_[b].panelUs && scan.active()==1);
    assert(scan.release(1));
    complete(current,va,0);
    uint64_t stamp=0;
    assert(vm.panelMapping(current,va,inputBytes,&stamp,false) && stamp==1234);
    assert(!vm.panelMapping(h,va,inputBytes,&stamp,false));
}
#endif
} // namespace

int main() {
    repeat();
    invalidation();
#ifdef EVM_LIVE
    partialAlias();
    remapDuringWait();
#endif
    std::puts("PASS evm_source_host");
}
