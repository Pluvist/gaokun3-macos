// SPDX-License-Identifier: BSD-2-Clause-Patent
// Off-device storage and successful transaction stubs. vm.inc supplies the
// staged VM methods including map, preflight, cacheBlocker, installCp and unmap.
#include "GaokunCache.h"
static size_t validated;
#include "instrumented_fastpath.h"
#include "NativeAdrenoVmAlias.h"
#include "span.inc"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #c); std::exit(1); } } while (0)
using Span = NativeAdrenoPhysicalSpan;
using IOReturn = int;
using ArmSmmu4KStatus = int;
enum { kIOReturnSuccess, kIOReturnBadArgument, kIOReturnNotReady, kIOReturnNoResources,
       kIOReturnBusy, ArmSmmu4KIoError, ArmSmmu4KStateMismatch };
enum { ArmSmmu4KRead=1, ArmSmmu4KWrite=2, ArmSmmu4KExecute=4, ArmSmmu4KPrivileged=8, ArmSmmu4KTlbPageLimit=512 };
constexpr size_t page=4096, limit=CACHE_CAPACITY, NativeAdrenoVmMaxObjects=8;
static_assert(limit == 65536);
constexpr uint64_t base=0x100000000ULL, va=0x20000000, fixedPa=0x300000000ULL;
static size_t transactions, beforeUnmap;
static bool batchExclusive;
namespace gkcache { Counters stats{}; }
static void gaokun_live_before_unmap(const void *,uint64_t) {++beforeUnmap;}
struct NativeAdrenoMemory {
    std::vector<Span> data;
    size_t length;
    bool imported_=true, quarantined_=false;
    static inline uint64_t pool;
    explicit NativeAdrenoMemory(size_t count) : data(count), length(count*page) {
        for (size_t i=0; i<count; ++i) data[i]={i*page,base+i*2*page,page};
    }
    static uint64_t poolPhysical() {return pool;}
    static size_t poolBytes() {return page;}
    size_t bytes() const {return length;}
    size_t spanCount() const {return data.size();}
    const Span *spans() const {return data.data();}
    bool backed() const {return true;}
    bool pooled() const {return false;}
    bool quarantined() const {return quarantined_;}
    bool imported() const {return imported_;}
    void quarantine() {quarantined_=true;}
    IOReturn holdForDevice() {return 0;}
    IOReturn publishForDevice(size_t,size_t,bool,bool) {return 0;}
    IOReturn acquireDeviceWrites(size_t,size_t) {return 0;}
    IOReturn retireAfterQuiescence() {return 0;}
};
struct ArmSmmu4KRange {uint64_t iova,physical,bytes; unsigned permissions,writeback,shareability;};
struct ArmSmmu4KLiveArena {
    uint64_t iova=0,bytes=1ULL<<34;
    struct {unsigned output_bits=36;} config;
    uint32_t *alias_scratch=nullptr;
    size_t alias_scratch_entries=0;
};
struct Tables {
    size_t visits=0;
    uint64_t pa=0;
    bool overlaps(uint64_t p,uint64_t n) {
        ++visits;
        return pa && pa<p+n && p<pa+page;
    }
};
struct ArmSmmu4KLiveRegion {ArmSmmu4KLiveArena *arena;};
struct ArmSmmu4KLiveResult {};
struct PhaseClock {void lap(int,int) {} void done(int,size_t) {} uint64_t elapsed() {return 0;}};
static uint64_t native_adreno_vm_kind_us[5][3];
static uint32_t native_adreno_coherent_skips[4];
static volatile uint32_t native_adreno_trace_stage;
static uint32_t native_adreno_readonly_imports_owned,native_adreno_written_imports_owned;
static const NativeAdrenoMemory *gaokun_coherent_output;
static bool coherentMapping(bool) {return false;}
static bool gaokun_normal_dram(const NativeAdrenoMemory *) {return false;}
template<class... A> int ArmSmmu4KLiveMapContextBatchExclusive(A...) {
    ++transactions; batchExclusive=true; return 0;
}
template<class... A> int ArmSmmu4KLiveUpdateContextBatch(A...) {
    ++transactions; batchExclusive=false; return 0;
}
class NativeAdrenoVm {
public:
    struct Mapping {
        NativeAdrenoMemory *memory=nullptr;
        uint64_t handle=0,iova=0;
        size_t spans=0,mapped_spans=0;
        unsigned permissions=0,writeback=0,shareability=0,jobs=0;
        bool coherent=false,panelSoftware=false,kernelManaged=false;
        uint64_t panelUs=0;
        uint32_t gpuWriteJobs=0;
        bool aliasTainted=false;
    };
    static constexpr size_t cacheOrderCount=limit;
    std::vector<ArmSmmu4KRange> store=std::vector<ArmSmmu4KRange>(2*limit+16);
    ArmSmmu4KRange *ranges_=store.data();
    std::vector<uint32_t> scratch=std::vector<uint32_t>(limit,UINT32_MAX);
    uint32_t *cacheOrder_=scratch.data(),blocks[8]{},bits[1]{};
    unsigned cacheOverflow_=0,cacheAliases_=0;
    Mapping slots[8]{},*mappings_=slots;
    size_t free_hint_=0,high_=0,capacity_=store.size(),lower_count_=0,upper_count_=0,objects_=0;
    size_t import_spans_[16]{},class_spans_[16]{};
    uint64_t next_handle_=1;
    bool attached_=true,poisoned_=false,distrust_write_combined_=false;
    ArmSmmu4KLiveArena arena[2]{};
    Tables tables[2]{};
    struct Region {Tables *tables; ArmSmmu4KLiveArena *arena;};
    Region regions_[2]={{tables,arena},{tables+1,nullptr}};
    struct {size_t completed_spans; bool complete;} result_{};
    struct {int bank;} streams_[1]{};
    int io_=0,context_=0,visibility_[2]{},budget_=1;
    struct {void insert(uint64_t,uint32_t) {} void erase(uint64_t) {}} index_;
    uint32_t *cacheBlockers() {return blocks;}
    uint32_t *cacheAliased() {return bits;}
    const uint32_t *cacheAliased() const {return bits;}
    const Mapping *find(uint64_t h) const {
        for(const auto &m:slots) if (m.memory && m.handle==h) return &m;
        return nullptr;
    }
    Mapping *find(uint64_t h) {
        return const_cast<Mapping *>(static_cast<const NativeAdrenoVm *>(this)->find(h));
    }
    int observeCheap() {return 0;}
    int observe() {return 0;}
    int fail(int status) {return status;}
    ArmSmmu4KLiveRegion region(unsigned u) {return {regions_[u].arena};}
    #include "vm_count.inc"
    size_t rangeAt(uint64_t) const;
    uint64_t handleAt(uint64_t) const;
    void insert(size_t,unsigned);
    void erase(size_t,size_t,unsigned);
    bool cacheScopedReady() const;
    bool mappingIsolated(size_t) const;
    bool handleIsolated(uint64_t) const;
    bool exclusivePages(const NativeAdrenoMemory *,unsigned) const;
    int preflight(const NativeAdrenoMemory *,unsigned,uint64_t,unsigned,unsigned,unsigned,bool) const;
    uint32_t cacheBlocker(const NativeAdrenoMemory *,const Mapping * = nullptr,uint32_t * = nullptr) const;
    void markAliasedTainted();
    int map(NativeAdrenoMemory *,unsigned,uint64_t,unsigned,unsigned,unsigned,uint64_t *);
    int unmap(uint64_t);
    int installCp(const ArmSmmu4KRange *,size_t);
    int removeCp();
    int attempt(NativeAdrenoMemory &m,uint64_t at=va,unsigned upper=0,unsigned wb=0) {
        uint64_t handle=99;
        validated=transactions=tables[0].visits=tables[1].visits=0;
        const int rc=map(&m,upper,at,1,wb,2,&handle);
        CHECK((rc==0)==(handle!=0) && (rc==0)==result_.complete);
        CHECK(transactions==size_t(!rc));
        return rc;
    }
};
#include "vm.inc"

static void empty() {
    for (size_t count : {size_t(1),limit-1,limit,limit+1}) for (bool pool : {false,true}) {
        NativeAdrenoVm vm;
        NativeAdrenoMemory mem(count);
        NativeAdrenoMemory::pool=pool?base:0;
        CHECK(vm.exclusivePages(&mem,4)==!pool);
        CHECK(vm.attempt(mem)==0);
        const bool overflow=count>limit;
        CHECK(vm.blocks[0]==(overflow?UINT32_MAX:0) && vm.cacheOverflow_==unsigned(overflow));
        CHECK(batchExclusive==(!pool || !overflow));
        CHECK(vm.tables[0].visits==count*(1+(pool && overflow)));
        CHECK(validated==(overflow?0:count));
        CHECK(std::all_of(vm.scratch.begin(),vm.scratch.end(),[](uint32_t n){return n==UINT32_MAX;}));
        if (count==limit) std::printf("empty pool=%d preflight=%zu repeated=%zu\n",pool,vm.tables[0].visits,validated);
    }
    NativeAdrenoMemory::pool=0;
}
static void invalid() {
    NativeAdrenoVm vm;
    NativeAdrenoMemory mem(limit);
    auto &tail=mem.data.back();
    const auto valid=tail;
    for (bool pool : {false,true}) {
        NativeAdrenoMemory::pool=pool?base:0;
        for (const Span bad : {Span{valid.offset,valid.physical,0}, Span{valid.offset,0,page},
            Span{valid.offset,UINT64_MAX-page+1,page}, Span{valid.offset,1ULL<<36,page},
            Span{valid.offset,valid.physical+1,page}, Span{valid.offset+page,valid.physical,page},
            Span{valid.offset,(1ULL<<36)-page,2*page}}) {
            tail=bad;
            CHECK(vm.attempt(mem)==kIOReturnBadArgument && !validated && !vm.spanCount());
            CHECK(vm.tables[0].visits==limit-1);
        }
        tail=valid;
        vm.tables[0].pa=tail.physical;
        CHECK(vm.attempt(mem)==kIOReturnBadArgument && vm.tables[0].visits==limit && !validated);
        vm.tables[0].pa=0;
        mem.length+=page;
        CHECK(vm.attempt(mem)==kIOReturnBadArgument && !validated);
        tail={(limit-1)*page,(1ULL<<36)-page,2*page};
        CHECK(vm.attempt(mem)==kIOReturnBadArgument && vm.tables[0].visits==limit-1);
        tail=valid;
        mem.length-=page;
        CHECK(vm.attempt(mem,va+1)==kIOReturnBadArgument && !vm.tables[0].visits);
        vm.next_handle_=UINT64_MAX;
        CHECK(vm.attempt(mem)==kIOReturnNoResources && !validated && !vm.spanCount());
        vm.next_handle_=1;
    }
    NativeAdrenoMemory::pool=0;
    NativeAdrenoMemory zero(0);
    CHECK(vm.attempt(zero)==kIOReturnBadArgument);
    tail.physical=UINT64_MAX-page+1;
    CHECK(vm.cacheBlocker(&mem)==UINT32_MAX && validated==limit);
    validated=0;
    mem.data[1].bytes=0;
    CHECK(vm.cacheBlocker(&mem)==UINT32_MAX && validated==2);
    mem.data[1].bytes=page;
    validated=0;
    tail=valid;
    CHECK(vm.cacheBlocker(&mem)==0 && validated==limit);
    CHECK(vm.cacheBlocker(&mem,&vm.slots[0])==UINT32_MAX);
    tail.physical=(1ULL<<36)-page;
    CHECK(vm.attempt(mem)==0);
}
static void peers() {
    // The CP ranges exist even at objects_ == 0. The host tests both a
    // disjoint first import and a hit on a range without a BO owner.
    for (bool hit : {false,true}) {
        NativeAdrenoVm vm;
        ArmSmmu4KRange cp[4]{};
        for(size_t i=0;i<4;++i) cp[i]={0xc0000000+i*page,fixedPa+i*page,page,1,0,2};
        CHECK(!vm.installCp(cp,4) && !vm.objects_ && vm.spanCount()==4);
        NativeAdrenoMemory mem(limit);
        if (hit) mem.data.back().physical=fixedPa;
        CHECK(!vm.attempt(mem) && !validated && vm.tables[0].visits==limit);
        CHECK(vm.blocks[0]==(hit?UINT32_MAX:0) && vm.cacheOverflow_==unsigned(hit));
        CHECK(vm.slots[0].aliasTainted==hit);
    }
    NativeAdrenoVm vm;
    vm.regions_[1].arena=vm.arena+1;
    vm.arena[1].iova=1ULL<<40;
    NativeAdrenoMemory a(1),b(1);
    vm.tables[1].pa=base;
    CHECK(vm.attempt(a)==kIOReturnBadArgument && vm.tables[1].visits==1 && !validated);
    vm.tables[1].pa=0;
    CHECK(!vm.attempt(a,vm.arena[1].iova,1) && vm.upper_count_==1 && !vm.lower_count_);
    CHECK(vm.attempt(b,va,0,1)==kIOReturnBadArgument && vm.tables[0].visits==2);
    CHECK(!vm.attempt(b) && vm.blocks[1]==1 && vm.bits[0]==3 && !vm.cacheOverflow_);
    CHECK(vm.slots[0].aliasTainted && vm.slots[1].aliasTainted);
    CHECK(vm.attempt(b)==kIOReturnBusy);
    b.data[0].bytes=0;
    CHECK(vm.cacheBlocker(&b,&vm.slots[1],vm.bits)==UINT32_MAX);
    NativeAdrenoVm owned;
    a.imported_=false;
    CHECK(!owned.attempt(a) && validated==1);
    NativeAdrenoVm disabled;
    disabled.cacheOrder_=nullptr;
    NativeAdrenoMemory::pool=base;
    a.imported_=true;
    CHECK(!disabled.attempt(a) && !validated && !batchExclusive);
    NativeAdrenoMemory::pool=0;
}
static void fixedFallback() {
    // Layout::cp has two privileged ranges and two ordinary ranges. Both
    // fixed overlap and scratch overflow yield UINT32_MAX. The second
    // preflight must still distinguish the two classes at the LAST span.
    constexpr unsigned r=ArmSmmu4KRead,w=r|ArmSmmu4KWrite,p=ArmSmmu4KPrivileged;
    constexpr unsigned perms[]={r|p,w|p,w,r|ArmSmmu4KExecute};
    ArmSmmu4KRange cp[4]{};
    for(size_t i=0;i<4;++i) cp[i]={0xc0000000+i*page,fixedPa+i*page,page,perms[i],0,2};
    for (size_t n : {limit,limit+1}) {
        NativeAdrenoVm vm;
        uint32_t order[2]={UINT32_MAX,UINT32_MAX};
        vm.arena[0].alias_scratch=order;
        vm.arena[0].alias_scratch_entries=2;
        CHECK(!vm.installCp(cp,4) && vm.class_spans_[4]==2 && vm.class_spans_[12]==2);
        NativeAdrenoMemory many(n);
        NativeAdrenoMemory::pool=base;
        many.data.back().physical=cp[1].physical;
        CHECK(!vm.exclusivePages(&many,4));
        CHECK(vm.attempt(many)==kIOReturnBadArgument);
        CHECK(!vm.objects_ && vm.spanCount()==4 && vm.next_handle_==1 && !vm.cacheOverflow_);
        CHECK(!validated && vm.tables[0].visits==2*n && order[0]==0 && order[1]==1);
        many.data.back().physical=cp[2].physical;
        CHECK(!vm.attempt(many) && !batchExclusive && !validated && vm.tables[0].visits==2*n);
        CHECK(vm.blocks[0]==UINT32_MAX && vm.cacheOverflow_==1 && !vm.cacheScopedReady());
        CHECK(!vm.unmap(vm.slots[0].handle) && vm.spanCount()==4 && vm.cacheScopedReady());
        std::printf("CP spans=%zu privileged=refused ordinary=full fallback preflight=%zu\n",n,vm.tables[0].visits);
    }
    NativeAdrenoMemory::pool=0;
}
static void retirement() {
    // Every CP range sits in a different interior gap. A first and a second
    // peer alias two distinct pages of the large import. The VM is exactly
    // full, so inserting the import also exercises the in-place range move.
    NativeAdrenoVm vm;
    vm.capacity_=limit+6;
    ArmSmmu4KRange cp[4]{};
    for (size_t i=0;i<4;++i)
        cp[i]={0xc0000000+i*page,base+(2*i+1)*page,page,1,0,2};
    CHECK(!vm.installCp(cp,4));
    NativeAdrenoMemory a(1),b(1),many(limit);
    a.data[0].physical=many.data[17].physical;
    b.data[0].physical=many.data[limit-2].physical;
    CHECK(!vm.attempt(a,va-2*page));
    CHECK(!vm.attempt(b,va-page));
    const auto first=vm.slots[0].handle,second=vm.slots[1].handle;
    CHECK(vm.handleIsolated(first) && vm.handleIsolated(second));
    CHECK(!vm.attempt(many) && vm.spanCount()==vm.capacity_);
    const auto third=vm.slots[2].handle;
    CHECK(vm.blocks[2]==1 && vm.bits[0]==7 && vm.cacheAliases_==1 && !vm.cacheOverflow_);
    CHECK(vm.attempt(a,va-page*3)==kIOReturnNoResources && !validated && !vm.tables[0].visits);
    vm.slots[0].jobs=1;
    CHECK(vm.unmap(first)==kIOReturnBusy && beforeUnmap==1 && !transactions);
    CHECK(vm.blocks[2]==1 && vm.bits[0]==7 && vm.spanCount()==vm.capacity_);
    vm.slots[0].jobs=0;
    CHECK(!vm.unmap(first) && transactions==1 && !vm.find(first));
    CHECK(vm.blocks[2]==2 && vm.bits[0]==6 && vm.cacheAliases_==1 && !vm.cacheOverflow_);
    CHECK(!vm.handleIsolated(second) && !vm.handleIsolated(third));
    CHECK(!vm.unmap(second) && !vm.cacheAliases_ && !vm.bits[0]);
    CHECK(vm.handleIsolated(third) && vm.slots[2].aliasTainted);
    CHECK(!vm.unmap(third) && !vm.objects_ && !vm.high_ && vm.spanCount()==4);
    CHECK(!vm.import_spans_[4] && vm.class_spans_[4]==4);
    for (size_t i=0;i<4;++i)
        CHECK(vm.ranges_[i].iova==cp[i].iova && vm.ranges_[i].physical==cp[i].physical);
    // Reuse the slot and IOVA after all BOs are gone. Only the last span
    // now hits CP, which has no handle and must force VM-wide fallback.
    many.data.back().physical=cp[3].physical;
    CHECK(!vm.attempt(many) && !validated && vm.tables[0].visits==limit);
    CHECK(vm.blocks[0]==UINT32_MAX && vm.cacheOverflow_==1 && !vm.cacheScopedReady());
    CHECK(vm.slots[0].aliasTainted && vm.slots[0].handle>third && !vm.find(first));
    CHECK(vm.removeCp()==kIOReturnBadArgument);
    CHECK(!vm.unmap(vm.slots[0].handle) && vm.cacheScopedReady() && vm.spanCount()==4);
    CHECK(!vm.cacheAliases_ && !vm.bits[0] && !vm.blocks[0]);
    // Synthetic final transition only: a production process VM detaches.
    CHECK(!vm.removeCp() && !vm.spanCount() && !vm.class_spans_[4]);
    CHECK(!vm.attempt(many) && validated==limit);
    CHECK(vm.handleIsolated(vm.slots[0].handle) && !vm.slots[0].aliasTainted);
    std::printf("retirement: alias bits 7 -> 6 -> 0, fixed CP retained, overflow -> clear, repeated=%zu\n",validated);
}
int main() {
    empty();
    invalid();
    peers();
    fixedFallback();
    retirement();
    std::puts("PASS map, preflight, alias marking, fixed CP, upper, overflow, recheck");
}
