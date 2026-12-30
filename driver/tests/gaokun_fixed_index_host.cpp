// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run with gaokun_fixed_index_host.py. Only VM storage and ownership are modeled.
#include "GaokunCache.h"
#ifdef COUNTED
static struct {
    size_t prepared, scans, visits, builds, compares, searches, steps;
} stats;
#endif
#include "fast.inc"
#include "index.inc"
#include "span.inc"
using Span = NativeAdrenoPhysicalSpan;
struct ArmSmmu4KRange {
    uint64_t iova, physical, bytes;
    unsigned permissions, writeback, shareability;
};
struct NativeAdrenoMemory {
    const Span *data;
    size_t n;
    bool external;
    const Span *spans() const {return data;}
    size_t spanCount() const {return n;}
    bool imported() const {return external;}
};
class NativeAdrenoVm {
public:
    struct Mapping { const NativeAdrenoMemory *memory; uint64_t iova; size_t mapped_spans; };
    static constexpr size_t cacheOrderCount = CAPACITY;
    uint32_t *cacheOrder_;
    size_t import_spans_[16]{}, high_=0, count=0;
    Mapping mappings_[8]{};
    ArmSmmu4KRange ranges_[16]{};
    size_t spanCount() const {return count;}
    size_t rangeAt(uint64_t va) const {
        size_t i=0;
        while (i<count && ranges_[i].iova<va) ++i;
        return i;
    }
    size_t handleAt(uint64_t va) const {
        for (size_t i=0; i<high_; ++i)
            if (mappings_[i].memory && mappings_[i].iova==va) return i+1;
        return 0; // fixed CP and scanout have no handle
    }
    const Mapping *find(size_t h) const {return h ? mappings_+h-1 : nullptr;}
    uint32_t baseline(const NativeAdrenoMemory *, const Mapping *, uint32_t *) const;
    uint32_t cacheBlocker(const NativeAdrenoMemory *, const Mapping *, uint32_t *) const;
};
#include "blockers.inc"

#ifndef STACK_ONLY
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>
enum { ArmSmmu4KRead=1, ArmSmmu4KWrite=2, ArmSmmu4KExecute=4, ArmSmmu4KPrivileged=8 };
#include "geometry.inc"
#define CHECK(x) do { if (!(x)) {std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); std::exit(1);} } while (0)
constexpr uint64_t chunk=16384, cpBase=0x180000000ULL, upper=0x200000000ULL;
constexpr size_t frame=gkproof::bytes/chunk;
static_assert(frame==2000 && CAPACITY==65536);
constexpr uint32_t guard=0xcab005e;

// A linear RGBA16F frame, contiguous or split over two physical banks.
// The bank addresses and fragmentation are illustrative, not device traces.
static std::vector<Span> surface(size_t n, uint64_t low) {
    std::vector<Span> v(n);
    for (size_t i=0; i<n; ++i) {
        const size_t start=i*frame/n, end=(i+1)*frame/n;
        const uint64_t bank=i<n/2 ? low : upper;
        v[i]={start*chunk,bank+2*start*chunk,(end-start)*chunk};
    }
    return v;
}

struct Fixture {
    std::vector<uint32_t> scratch=std::vector<uint32_t>(CAPACITY+2, guard);
    NativeAdrenoVm vm{scratch.data()+1};
    Fixture(bool display, bool ifpc=false) {
        const Layout layout{0, cpBase, ifpc};
        if (display) {
            linear(vm.ranges_);
            vm.count=2;
        }
        for (auto r:layout.cp) vm.ranges_[vm.count++]=r;
        for (size_t i=1; i<vm.count; ++i)
            CHECK(vm.ranges_[i-1].iova+vm.ranges_[i-1].bytes<=vm.ranges_[i].iova);
    }

    void check(const char *name, const std::vector<Span> &v, uint32_t want,
               size_t scans, size_t visits, size_t searches, bool owned=false,
               uint32_t marks=0) {
        const NativeAdrenoMemory mem{v.data(),v.size(),!owned};
        uint32_t bits=0;
        auto call=[&](bool candidate) {
            auto p=marks ? &bits : nullptr;
            return candidate ? vm.cacheBlocker(&mem,nullptr,p) : vm.baseline(&mem,nullptr,p);
        };
        std::fill(scratch.begin(),scratch.end(),guard);
#ifdef COUNTED
        stats={};
#endif
        CHECK(call(false)==want && bits==marks);
        CHECK(scratch.front()==guard && scratch[v.size()+1]==guard && scratch.back()==guard);
#ifdef COUNTED
        const auto old=stats;
        CHECK(old.builds==1 && old.searches);
        stats={};
#endif
        bits=0;
        std::fill(scratch.begin(),scratch.end(),guard);
        CHECK(call(true)==want && bits==marks);
        CHECK(scratch.front()==guard && scratch[v.size()+1]==guard && scratch.back()==guard);
#ifdef COUNTED
        std::printf("%-17s %4zu %4zu %6zu %zu %6zu/%-6zu %2zu/%zu %2zu/%zu\n", name,
            stats.prepared,stats.scans,stats.visits,stats.builds,old.compares,stats.compares,
            old.searches,stats.searches,old.steps,stats.steps);
        CHECK(stats.prepared==v.size() && stats.scans==scans && stats.visits==visits);
        CHECK(stats.builds==size_t(searches!=0) && stats.searches==searches);
        CHECK(stats.compares==(searches ? old.compares : 0));
#else
        (void)scans; (void)visits; (void)searches;
#ifdef NO_TIMING
        (void)name;
#else
        using Clock=std::chrono::steady_clock;
        const int repeats=int(100000/v.size());
        auto batch=[&](bool candidate) {
            const auto start=Clock::now();
            bits=0;
            uint32_t sum=0;
            for (int i=0; i<repeats; ++i) sum+=call(candidate);
            const auto us=std::chrono::duration<double,std::micro>(Clock::now()-start).count();
            CHECK(sum==want*uint32_t(repeats) && bits==marks);
            return us/repeats;
        };
        double old[9], fresh[9];
        for (int i=0; i<9; ++i) {
            if (i%2) fresh[i]=batch(true);
            old[i]=batch(false);
            if (!(i%2)) fresh[i]=batch(true);
        }
        std::sort(old,old+9); std::sort(fresh,fresh+9);
        std::printf("%-17s %4zu %10.4f %10.4f\n",name,v.size(),old[4],fresh[4]);
#endif
#endif
    }
};

// A user mapping precedes both the new import and the six fixed ranges in
// IOVA order. The first hit ends preflight, but cannot end the mark pass.
// Replay publication and retirement with real alias accounting on both VMs.
static void lateFixed(bool fixed, bool candidate) {
    Fixture f(true);
    auto &vm=f.vm;
    Span spans[8]{};
    for (size_t i=0; i<8; ++i)
        spans[i]={i*chunk, (i%2 ? upper : 0x90000000ULL)+2*i*chunk, chunk};
    // Last input span is interior. Either hit CP scratch on query five
    // or end exactly at SQE without intersecting anything fixed.
    spans[7].physical=cpBase+(fixed ? scratchVa : sqeVa-chunk)-ringVa;
    const NativeAdrenoMemory peer{spans,1,false}, mem{spans,8,true};
    auto publish=[&](size_t at, size_t slot, uint64_t va, const NativeAdrenoMemory &m) {
        CHECK(at<=vm.count && vm.count+m.n<=16);
        auto *r=vm.ranges_;
        std::move_backward(r+at,r+vm.count,r+vm.count+m.n);
        for (size_t i=0; i<m.n; ++i) {
            const auto &s=m.data[i];
            r[at+i]={va+s.offset,s.physical,s.bytes,ArmSmmu4KRead,0,2};
        }
        vm.mappings_[slot]={&m,va,m.n};
        vm.high_=slot+1;
        vm.count+=m.n;
        if (m.imported()) vm.import_spans_[4]+=m.n;
    };
    auto fn=candidate ? &NativeAdrenoVm::cacheBlocker : &NativeAdrenoVm::baseline;
    publish(0,1,0x20000000,peer);
    CHECK((vm.*fn)(&mem,nullptr,nullptr)==2);
    publish(1,6,0x30000000,mem);
    uint32_t blockers[8]{}, bits=0;
    unsigned count=0, overflow=0;
#ifdef COUNTED
    stats={};
#endif
    const auto rechecked=(vm.*fn)(&mem,&vm.mappings_[6],&bits);
    if (fixed) CHECK(rechecked==UINT32_MAX);
    else CHECK(rechecked==2);
    CHECK(bits==2);
#ifdef COUNTED
    CHECK(stats.builds==1);
    if (candidate) {
        CHECK(stats.prepared==8 && stats.scans==4 && stats.visits==32);
        CHECK(stats.searches==(fixed ? 1u : 2u));
    } else CHECK(stats.searches==(fixed ? 6u : 7u));
#endif
    gkcache::recordAlias(blockers,&bits,count,overflow,6,rechecked);
    CHECK(count==1 && overflow==unsigned(fixed) && bits==0x42);
    unsigned callbacks=0;
    auto retireFirst=[&](size_t slot) {
        const auto m=vm.mappings_[slot];
        CHECK(m.iova==vm.ranges_[0].iova);
        std::move(vm.ranges_+m.mapped_spans,vm.ranges_+vm.count,vm.ranges_);
        vm.count-=m.mapped_spans;
        if (m.memory->imported()) vm.import_spans_[4]-=m.mapped_spans;
        vm.mappings_[slot]={};
        gkcache::retireAliases(blockers,&bits,count,overflow,slot,vm.mappings_,vm.high_,8,
            [&](const auto &other, uint32_t *marks) {
                ++callbacks;
                return (vm.*fn)(other.memory,&other,marks);
            });
    };
    retireFirst(1);
    CHECK(vm.rangeAt(0x30000000)==0 && callbacks==unsigned(!fixed));
    CHECK(count==unsigned(fixed) && overflow==unsigned(fixed));
    CHECK(bits==(fixed ? 0x40u : 0u) && blockers[6]==(fixed ? UINT32_MAX : 0u));
    retireFirst(6);
    CHECK(!count && !overflow && !bits && !blockers[6] && !vm.import_spans_[4]);
    CHECK(vm.count==6 && vm.ranges_[0].iova==rgb::gpu(0) && vm.ranges_[5].iova==sqeVa);
    CHECK(f.scratch.front()==guard && f.scratch[9]==guard && f.scratch.back()==guard);
}

int main() {
#ifdef COUNTED
    std::puts("case              prep scan visits B   heap_less   searches steps (old/new)");
#elif !defined(NO_TIMING)
    std::puts("case                 n     old_us     new_us (median of 9 alternating batches)");
#endif
    Fixture process(false), desktop(true), power(true,true);
    desktop.check("linear-frame",surface(1,upper),0,0,0,0);
    desktop.check("three-runs",surface(3,0x90000000),0,0,0,0);
    desktop.check("four-runs",surface(4,0x90000000),0,4,16,2);
    desktop.check("six-outside",surface(frame,upper),0,0,0,0);
    auto cpOnly=surface(frame,0x100000000ULL);
    process.check("CP-four",cpOnly,0,4,4*frame,0);
    desktop.check("RGB-outside",cpOnly,0,4,4*frame,0);
    auto both=surface(frame,0x90000000);
    desktop.check("RGB-CP-six",both,0,4,4*frame,2);
    // The gap ends exactly at plane(0) or begins at plane(2). Touch either
    // side of the join and the respective fixed plane must force fallback.
    auto edge=both;
    edge[7].physical=rgb::plane(0)-chunk;
    edge[8].physical=rgb::plane(2);
    desktop.check("RGB-adjacent",edge,0,4,4*frame,2);
    edge[7].physical=rgb::plane(1)-chunk;
    desktop.check("RGB-first-tail",edge,UINT32_MAX,1,8,0);
    edge[7].physical=rgb::plane(1);
    desktop.check("RGB-second-head",edge,UINT32_MAX,2,frame+8,0);
    // CP scratch is probe five when both linear planes are in the envelope.
    // A later check on the same VM has only four interior probes.
    auto hit=both;
    hit[11].physical=cpBase+scratchVa-ringVa;
    desktop.check("fifth-fixed-hit",hit,UINT32_MAX,4,4*frame,1);
    desktop.check("CP-after-hit",cpOnly,0,4,4*frame,0);
    // A single 4 KiB GPU leaf distinguishes the optional fence extension.
    hit=both;
    hit[11]={hit[11].offset,cpBase+pwrupVa-ringVa,4096};
    hit.insert(hit.begin()+12,{hit[11].offset+4096,both[11].physical+4096,chunk-4096});
    desktop.check("IFPC-off",hit,0,4,4*hit.size(),2);
    power.check("IFPC-on",hit,UINT32_MAX,4,3*hit.size()+12,0);

    // For an owned BO the fixed ranges do not consume any probes. An
    // imported peer ends on the fourth probe, the next one starts on five.
    Fixture owned(true);
    Span a[]={{0,upper+chunk,chunk},{chunk,upper+3*chunk,chunk},
              {2*chunk,upper+5*chunk,chunk},{3*chunk,both[10].physical,chunk}};
    const Span b{0,both[frame-2].physical,chunk};
    const NativeAdrenoMemory first{a,4,true}, second{&b,1,true};
    owned.vm.mappings_[1]={&first,0x20000000,4};
    owned.vm.mappings_[6]={&second,0x30000000,1};
    owned.vm.high_=7;
    owned.vm.import_spans_[4]=5;
    owned.check("owned-first",both,2,4,3*frame+11,0,true);
    owned.check("owned-mark",both,2,4,3*frame+11,1,true,0x42);
    for (bool candidate : {false,true})
        for (bool fixed : {false,true}) lateFixed(fixed,candidate);
    std::puts("PASS fixed CP, RGB565 pair, sparse imports, owned peer marks and late fixed fallback");
}
#endif
