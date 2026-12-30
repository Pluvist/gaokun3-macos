// SPDX-License-Identifier: BSD-2-Clause-Patent
// Exercise the generated A650 C++ entry points with a one-slot client and a fake descriptor.
#include <cassert>
#include <cstdio>
#include <cstring>
#include "GaokunParallel.h"
#include "GaokunBoImportUnlock.h"
using IOReturn=int;
constexpr IOReturn kIOReturnSuccess=0,kIOReturnNotReady=1,kIOReturnBadArgument=22,kIOReturnBusy=3,
      kIOReturnNoResources=4,kIOReturnUnsupported=5,kIOReturnInternalError=6,kIOReturnNoMemory=7;
namespace gkpreflight { struct Ticket; }
#include "memory.inc"
#include "clientcount.inc"
static int unlock,perproc,cache,native;
static bool active,locked;
static int PE_parse_boot_argn(const char *name,unsigned *v,size_t n) {
    assert(n==sizeof(*v));
    int val=!strcmp(name,"gk-import-unlock")?unlock:!strcmp(name,"gk-par-perproc")?perproc:
        !strcmp(name,"gaokun-parallel-cache")?cache:!strcmp(name,"gaokun-nm")?native:-1;
    if(val<0)return 0;
    *v=val;return 1;
}
#define GK_BOOT_ARG PE_parse_boot_argn
using IOLock=int;
using thread_t=void *;
constexpr int THREAD_UNINT=0,KERN_SUCCESS=0,kGaokunPriFrameWorker=0;
static int lockId;
static IOLock *IOLockAlloc(){return &lockId;}
static void IOLockLock(IOLock*){assert(!locked);locked=true;}
static void IOLockUnlock(IOLock*){assert(locked);locked=false;}
static bool IOLockTryLock(IOLock *l){IOLockLock(l);return true;}
static void IOLockWakeup(IOLock*,void*,bool){}
static void IOLockSleep(IOLock*,void*,int){assert(false);}
static bool gaokun_perproc_active(){return active;}
static bool preemption_enabled(){return true;}
static bool ml_get_interrupts_enabled(){return true;}
static bool ml_at_interrupt_context(){return false;}
static void worker(){}
static int kernel_thread_start_priority(void(*)(),void*,int,thread_t*){return KERN_SUCCESS;}
static void thread_deallocate(thread_t){}
#include "parallel.inc"


#include "GaokunVmFastpath.h"
#include <cstdlib>

using task_t=void *;
using IODirection=unsigned;
using IOOptionBits=unsigned;
using IOByteCount=size_t;
using addr64_t=uint64_t;
constexpr unsigned kIODirectionInOut=1,kIODirectionOut=2,kIOMemoryPersistent=4,kIOMemoryMapperNone=8;
constexpr size_t page=4096,chunk=512*1024,limit=256*1024*1024;
constexpr uint64_t basePA=0x10000000;
static bool readOnly,badSegment,closeDuringPrepare,draining,failComplete;
static unsigned quarantines;
extern "C" volatile uint32_t native_adreno_import_stage;
static unsigned descriptors,completions,allocations;
static task_t current_task(){return &lockId;}
static void gaokun_display_gate_released(){assert(!locked);}
static struct {IOLock *lock;unsigned output_bits;} g{&lockId,40};
static gkimp::Mode gImportUnlockMode;
static volatile uint32_t gaokun_import_unlock_stats[gkimp::Count];

// Two holes deliberately straddle the first slice boundary. No user pages are allocated.
static uint64_t physicalAt(size_t offset){
    return basePA+offset+(offset>=chunk-page?2*page:0)+(offset>=chunk+page?4*page:0);
}
class IOMemoryDescriptor {
public:
    size_t bytes;
    unsigned options;
    bool wired;
    static IOMemoryDescriptor *withAddressRange(uint64_t address,size_t n,unsigned options,task_t t){
        assert(locked==(unlock==0) && address==page && t==current_task() && descriptors==quarantines);
        ++descriptors;
        return new IOMemoryDescriptor{n,options,false};
    }
    int prepare(){
        if(readOnly && (options&kIODirectionInOut))return 2;  // KERN_PROTECTION_FAILURE
        if(closeDuringPrepare)draining=true;
        wired=true;
        return 0;
    }
    size_t getLength() const {return bytes;}
    uint64_t getPhysicalSegment(size_t off,size_t *length,unsigned mapper){
        assert(wired && off<bytes && mapper==kIOMemoryMapperNone);
        size_t end=off<chunk-page?chunk-page:off<chunk+page?chunk+page:bytes;
        *length=end-off;
        return physicalAt(off)+(badSegment && off==chunk-page?1:0);
    }
    int complete(){
        assert(wired);++completions;
        // Simulate a different import updating the shared diagnostic before noteImport().
        if(badSegment)__atomic_store_n(&native_adreno_import_stage,19,__ATOMIC_RELEASE);
        if(failComplete){++quarantines;return kIOReturnBusy;}
        wired=false;return 0;
    }
    void release(){assert(!wired && descriptors==quarantines+1);--descriptors;delete this;}
};
class IOBufferMemoryDescriptor : public IOMemoryDescriptor {};
static NativeAdrenoPhysicalSpan *allocateSpans(size_t n){
    assert(n<=limit/page && allocations==quarantines);++allocations;
    return new NativeAdrenoPhysicalSpan[n];
}
#define IONewData(type,n) allocateSpans(n)
#define IODeleteData(ptr,type,n) do {assert(allocations==quarantines+1);--allocations;delete[] ptr;} while(false)
static struct {bool write_combined;} unusedMemoryPool;
static void poolGive(size_t,size_t){assert(false);}
static size_t hostBytes(size_t n){return n;}
static volatile uint32_t native_adreno_trace_stage;
IOReturn NativeAdrenoQueryCpu4K(NativeAdrenoCpuState*){return 0;}
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan*,size_t,bool){assert(false);return 1;}
IOReturn NativeAdrenoMaintainOwnedPages(void*,size_t,NativeAdrenoCacheOperation){assert(false);return 1;}
static NativeAdrenoCacheOperation expected;
static size_t cursor,stop;
static unsigned ranges;
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t pa,size_t n,NativeAdrenoCacheOperation op){
    assert(op==expected && n && !(n&(page-1)) && n<=stop-cursor);
    assert(pa==physicalAt(cursor) && pa+n-1==physicalAt(cursor+n-1));
    cursor+=n;++ranges;
    return 0;
}
// Production Memory.cpp and GaokunParallel.cpp use file-private pools in separate TUs.
#define pool unusedMemoryPool
#include "lifecycle.inc"
#undef pool

constexpr unsigned NativeAdrenoAbiMaxBoBytesShift=28,NativeAdrenoAbiMetadataBytes=8;
struct NativeAdrenoAbiBoImport {uint64_t address,bytes;};
struct NativeAdrenoAbiBoAllocReply {uint64_t handle;};
static volatile uint64_t native_adreno_import_diag[10],native_adreno_import_live[3+8*4];
static unsigned gImportNext;
static int proc_selfpid(){return 1;}
struct NativeAdrenoUserClient {
    #include "entry.inc"
    Entry entries_[1]{};
    size_t free_hint_=0,entry_count_=1,live_=0;
    bool open_=true;
    uint64_t next_handle_=37;
    unsigned output_bits_=40;
    struct Index {
        uint64_t stored=0;
        void insert(uint64_t h,uint32_t i){assert(locked && !i && !stored);stored=h;}
        void erase(uint64_t h){assert(locked && h==stored);stored=0;}
    } index_;
    Entry *free();
    void publish(Entry &);
    void clear(Entry &);
    IOReturn importBo(const NativeAdrenoAbiBoImport*,void*,NativeAdrenoAbiBoAllocReply*);
    IOReturn adoptImportedBo(const NativeAdrenoAbiBoImport*,NativeAdrenoMemory*,IOReturn,uint32_t,
                             NativeAdrenoAbiBoAllocReply*,bool*);
};
#include "userclient.inc"
struct Connection {
    NativeAdrenoUserClient *core_;
    bool live_=true;
    bool &draining_=draining;
    IOReturn import(NativeAdrenoAbiBoImport request,NativeAdrenoAbiBoAllocReply &reply){
        #include "dispatch.inc"
        if(failComplete){
            unsigned owners=0;
            for(auto &s:importSlots)if(s.busy){
                assert(s.memory.imported() && s.memory.quarantined() && s.memory.spans());
                ++owners;
            }
            assert(owners==quarantines);
        }
        return status;
    }
};

static void setup(){
    assert(!locked && !descriptors && !allocations);
    cache=1;native=0;active=true;flags=workers=0;pool={};calls[GkImport]=0;
    gImportUnlockMode={};badSegment=closeDuringPrepare=draining=false;
    completions=0;gImportNext=0;
    for(auto &v:gaokun_import_unlock_stats)v=0;
    for(auto &v:native_adreno_import_diag)v=0;
    for(auto &v:native_adreno_import_live)v=0;
    gaokun_parallel_start();
}

static int success(){
    setup();NativeAdrenoUserClient core;Connection client{&core};
    NativeAdrenoAbiBoAllocReply reply{};
    assert(client.import({page,limit},reply)==0 && !locked);
    auto &e=core.entries_[0];auto &m=e.memory;
    if(reply.handle!=37 || reply.handle!=core.index_.stored){
        fprintf(stderr,"FAIL published handle does not match reply\n");
        return 10;
    }
    assert(e.used && e.imported && !e.mapped_state && core.live_==1 && e.token==1);
    assert(native_adreno_import_live[0]==1 && native_adreno_import_live[5]==reply.handle);
    assert(m.readOnly()==readOnly && m.imported() && m.bytes()==limit && m.spanCount()==3);
    assert(m.span_capacity_==limit/page && m.prepared_ && allocations==1 && descriptors==1);
    assert(gaokun_import_unlock_stats[unlock?gkimp::Ok:gkimp::LockedFallback]==1);
    const unsigned callsExpected=perproc?1:0;
    cursor=ranges=0;stop=limit;expected=NativeAdrenoClean;
    assert(!m.publishForDevice(0,limit,false));
    assert(cursor==limit && ranges==(perproc?514u:3u) && calls[GkImport]==callsExpected);
    if(!readOnly){
        cursor=page;ranges=0;stop=limit;expected=NativeAdrenoCleanInvalidate;
        assert(!m.acquireDeviceWrites(page,limit-page));
        // Second discontinuity is exactly on the first 512 KiB boundary from this offset.
        assert(cursor==limit && ranges==(perproc?513u:3u) && calls[GkImport]==2*callsExpected);
    }
    const unsigned before=ranges;
    assert(m.publishForDevice(limit-page,2*page,false)==kIOReturnBadArgument);
    assert(m.acquireDeviceWrites(0,0)==kIOReturnBadArgument);
    assert(m.acquireDeviceWrites(SIZE_MAX-page+1,page)==kIOReturnBadArgument && ranges==before);
    assert(!m.release() && !m.backed() && !allocations && !descriptors && completions==1);
    return 0;
}

static int quarantineLimit(){
    unlock=1;readOnly=false;setup();
    NativeAdrenoUserClient core;Connection client{&core};
    core.entry_count_=0;
    failComplete=true;
    for(unsigned i=0;i<=NativeAdrenoMaxClients;++i){
        NativeAdrenoAbiBoAllocReply reply{};
        badSegment=i%2==1;
        int rc=client.import({page,2*chunk},reply);
        if(quarantines>NativeAdrenoMaxClients){
            fprintf(stderr,"FAIL repeated complete failures exceed staging capacity\n");
            return 11;
        }
        assert(rc==(badSegment?kIOReturnUnsupported:kIOReturnNoResources));
        assert(!locked && !reply.handle && !core.live_ && !core.index_.stored);
        assert(allocations==quarantines && descriptors==quarantines);
    }
    assert(quarantines==NativeAdrenoMaxClients && gaokun_import_unlock_stats[gkimp::LockedFallback]==1);
    assert(native_adreno_import_diag[3]==2);
    printf("PASS %u quarantines retained, next import uses locked fallback\n",quarantines);
    return 0;
}

int main(int argc,char **argv){
    if(argc==2 && !strcmp(argv[1],"--quarantine"))return quarantineLimit();
    for(unlock=0;unlock<2;++unlock)for(perproc=0;perproc<2;++perproc)for(int ro=0;ro<2;++ro){
        readOnly=ro;
        if(int err=success())return err;
    }
    readOnly=false;
    for(unlock=0;unlock<2;++unlock)for(unsigned i=0;i<5;++i){
        setup();NativeAdrenoUserClient core;Connection client{&core};
        NativeAdrenoAbiBoAllocReply reply{};
        if(i==0)badSegment=true;
        if(i==1)core.entry_count_=0;
        if(i==2 && !unlock)continue;
        closeDuringPrepare=i==2;
        native_adreno_trace_stage=123;
        const IOReturn status=client.import({i==3?UINT64_MAX-page+1:page,i==4?limit+page:limit},reply);
        assert(status==(i==0?kIOReturnUnsupported:i==1?kIOReturnNoResources:i==2?kIOReturnNotReady:kIOReturnBadArgument));
        assert(!reply.handle && !core.live_ && !core.index_.stored && !native_adreno_import_live[0]);
        assert(!descriptors && !allocations && !locked && !core.entries_[0].memory.backed());
        assert(completions==unsigned(i==0 || (i==1 && unlock) || i==2));
        if(unlock)assert(native_adreno_trace_stage==123);
        if(i==0)assert(native_adreno_import_diag[3]==18 && native_adreno_import_fail_offset==chunk-page);
        if(unlock)assert(gaokun_import_unlock_stats[gkimp::Unwind]==unsigned(i==1 || i==2));
    }
    printf("PASS real import/adoption, 8 fragmented 256 MiB cases, 9 failure paths\n");
}
