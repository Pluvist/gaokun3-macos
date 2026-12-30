// SPDX-License-Identifier: BSD-2-Clause-Patent
// Offline host tests for the scanout target ring and ordered presentation.
#include "../gpu/native/GaokunPresentProof.h"
#include "../gpu/native/GaokunCache.h"
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>

// The reference replay has no publisher or rotation reader.
bool gkcache::rotationReads(const void *,uint64_t) {assert(false);return false;}

namespace {

using gkproof::Stream;

constexpr uint64_t frameUs=16667u;

void testLegacyWatermarkAndUnrecognizedHandle() {
    Stream s{};
    uint64_t now=1000000u;
    uint64_t fence=10u;

    // The four-argument call is the old mode. A stable global VM watermark
    // grants only after the existing four-proof plus 125 ms policy.
    unsigned grants=0;
    for(unsigned i=0;i<16u;++i) {
        if(s.regular(now,fence,7000u,true))++grants;
        now+=frameUs;
        fence+=2u;
    }
    assert(grants==8u);

    // A new global handle still vetoes the legacy path, even when the target
    // argument is omitted or zero.
    assert(!s.regular(now,fence,7001u,true));
    assert(!s.hasTarget(7001u));
}

void testResizeTargetRingAt60Hz() {
    Stream target{};
    Stream legacy{};
    const uint64_t ring[2]={1001u,1002u};
    uint64_t now=2000000u;
    uint64_t fence=100u;
    uint64_t next=9000u;
    unsigned targetGrants=0;
    unsigned legacyGrants=0;

    // Common 60 Hz resize path. A child IOSurface is created every frame,
    // advancing nextHandle by six, while the verified scanout target reuses
    // a two-entry ring.
    for(unsigned i=0;i<120u;++i) {
        next+=6u;
        const uint64_t targetHandle=ring[i&1u];
        if(target.regular(now,fence,next,true,targetHandle)) {
            ++targetGrants;
        }
        if(legacy.regular(now,fence,next,true,0u))++legacyGrants;
        now+=frameUs;
        fence+=2u;
    }
    // The second target is learned on frame 1, then four proofs and the
    // 125 ms cooldown complete at frame 9. The target path then grants the
    // remaining 111 frames, while the legacy watermark
    // path grants nothing during child-handle churn.
    assert(targetGrants==111u);
    assert(legacyGrants==0u);
    assert(target.hasTarget(ring[0]) && target.hasTarget(ring[1]));
}

void testInvalidationAndTargetReuse() {
    Stream s{};
    uint64_t now=3000000u;
    uint64_t fence=200u;
    uint64_t next=12000u;
    const uint64_t h0=2001u, h1=2002u, unverified=2999u;

    // Establish a steady two-target stream.
    bool granted=false;
    for(unsigned i=0;i<12u;++i) {
        next+=3u;
        granted=s.regular(now,fence,next,true,(i&1u)?h1:h0);
        now+=frameUs;
        fence+=2u;
    }
    assert(granted);

    // Invalidation clears producer continuity and cannot add an unverified
    // handle to the target ring.
    assert(!s.regular(now,fence,++next,false,unverified));
    assert(s.last==0u && s.run==0u && !s.hasTarget(unverified));

    // Reusing a previously verified numeric handle still needs a fresh proof
    // window after invalidation. It must not grant on the first reuse.
    assert(!s.regular(now+frameUs,fence+2u,next+1u,true,h0));
    assert(s.last==fence+2u);
    assert(!s.regular(now+2u*frameUs,fence+4u,next+2u,true,h1));
}

void testMissingFrameAndFlipFailure() {
    const uint64_t h0=2501u, h1=2502u;
    Stream s{};
    uint64_t now=3500000u, fence=250u, next=13500u;
    bool granted=false;
    for(unsigned i=0;i<12u;++i) {
        next+=2u;
        granted=s.regular(now,fence,next,true,(i&1u)?h1:h0);
        now+=frameUs;
        fence+=2u;
    }
    assert(granted);

    // A skipped producer frame is a RingGap. It invalidates continuity even
    // though the scanout target remains in the verified ring.
    fence+=2u;
    assert(!s.regular(now,fence,++next,true,h0));
    assert(s.run==0u);

    // Model a failed asynchronous flip. The handoff expires without a
    // producer completion, and Recovery blocks the next four proofs.
    gkproof::Handoff handoff{};
    assert(handoff.begin({fence,h0},h0,now));
    assert(handoff.end(0u,0u,0u)==gkproof::Handoff::Expired);
    assert(!handoff.active());
    gkproof::Recovery recovery{};
    assert(recovery.timeout(now));
    assert(!recovery.permits(h0,h1,now+1u));
    for(unsigned i=0;i<4u;++i) {
        const bool allowed=recovery.permits(h0,h1,now+2u);
        assert(!allowed);
        assert(!s.regular(now+2u+uint64_t(i)*frameUs,
            fence+2u+2u*i,++next,allowed,(i&1u)?h1:h0));
    }
    assert(recovery.remaining==gkproof::Recovery::proofs);

    // Four completed recovery proofs release ownership only after cooldown.
    const uint64_t recovered=now+gkproof::Recovery::cooldown+1u;
    for(unsigned i=0;i<gkproof::Recovery::proofs;++i)
        assert(recovery.completed(recovered) ==
               (i+1u==gkproof::Recovery::proofs));
    assert(recovery.remaining==0u);
    assert(recovery.permits(h0,h1,recovered));
}

void testEvictionAndFailureVetoes() {
    const uint64_t handles[5]={3001u,3002u,3003u,3004u,3005u};
    Stream thrash{};
    uint64_t now=4000000u;
    uint64_t fence=300u;
    uint64_t next=15000u;

    // More than four live scanout targets continually evict the oldest ring
    // entry, so the stream never becomes steady.
    for(unsigned i=0;i<48u;++i) {
        next+=4u;
        assert(!thrash.regular(now,fence,next,true,handles[i%5u]));
        now+=frameUs;
        fence+=2u;
    }

    // RingGap invalidates an otherwise known target and requires a new proof
    // window. Ineligible frames and an out-of-range producer remain vetoes.
    Stream failures{};
    now=5000000u;
    fence=400u;
    next=18000u;
    bool granted=false;
    for(unsigned i=0;i<12u;++i) {
        next+=2u;
        granted=failures.regular(now,fence,next,true,(i&1u)?4002u:4001u);
        now+=frameUs;
        fence+=2u;
    }
    assert(granted);
    fence+=1u;
    assert(!failures.regular(now,fence,++next,true,4001u));
    assert(failures.run==0u);
    now+=frameUs;
    fence+=2u;
    assert(!failures.regular(now,fence,++next,false,4002u));
    assert(failures.last==0u && failures.run==0u);
    now+=frameUs;
    assert(!failures.regular(now,UINT64_C(0x100000000),++next,true,4999u));
    assert(!failures.hasTarget(4999u));
}

void testQualifySelectsOnlyTheVerifiedScanoutEntry() {
    struct Entry {
        uint64_t handle;
        uint32_t offsetPages;
        uint32_t pagesAndFlags;
    };
    struct Manifest {
        uint32_t flags=3u;
        uint32_t count=0;
        uint64_t sequence=0;
        Entry entries[2]{};
    };
    struct Plan {
        uint32_t count=0;
        uint64_t handles[2]{};
    };

    constexpr uint64_t va0=gkproof::frameBase;
    constexpr uint64_t va1=gkproof::frameBase+gkproof::bytes;
    constexpr uint32_t scanPages=uint32_t(gkproof::bytes/4096u);
    Manifest manifest{};
    Plan plan{};
    manifest.count=2u;
    manifest.entries[0]={1u,0u,1024u}; // read-only child IOSurface
    manifest.entries[1]={2u,0u,0x80000000u|scanPages}; // write scanout target
    plan.count=2u;

    Stream s{};
    uint64_t now=7000000u, fence=600u, next=24000u;
    unsigned grants=0;
    for(unsigned i=0;i<20u;++i) {
        const uint64_t scan=(i&1u)?7002u:7001u;
        manifest.sequence=i+1u;
        plan.handles[0]=++next; // child churn is not a target candidate
        plan.handles[1]=scan;
        uint64_t selected=0;
        const auto result=gkproof::qualify(
            {fence,(i&1u)?va1:va0},fence,fence,i+1u,manifest,plan,
            [&](uint64_t handle,uint64_t va) {
                if(handle==scan && va==((i&1u)?va1:va0)) {
                    selected=handle;
                    return true;
                }
                return false;
            });
        assert(result==gkproof::Eligible && selected==scan);
        if(s.regular(now,fence,next,true,selected))++grants;
        now+=frameUs;
        fence+=2u;
    }
    assert(grants==11u);

    // A manifest containing only the child entry remains stale. The consumer
    // therefore has no selected target to pass to target mode.
    manifest.sequence=21u;
    plan.handles[0]=++next;
    manifest.count=1u;
    plan.count=1u;
    uint64_t selected=0;
    assert(gkproof::qualify({fence,va0},fence,fence,21u,manifest,plan,
        [&](uint64_t handle,uint64_t va) {
            selected=handle;
            return va==va0;
        })==gkproof::Stale);
    assert(selected==0u);
}

void testResizeChildNewHandleDoesNotVetoScanout() {
    using namespace gkproof;
    constexpr uint64_t kScan0 = 1001u, kScan1 = 1002u;
    Stream targetStream{};
    Stream legacyStream{};

    uint64_t now = 1000000u;
    uint64_t fence = 10u;
    uint64_t nextHandle = 5000u;
    unsigned targetGrants = 0;
    unsigned legacyGrants = 0;

    // 20 frames of live resize (finder_like): WS alternates {kScan0, kScan1}
    // with producer advancing +2/frame while child IOSurface creation bumps
    // vm.nextHandle() by +6 every single frame!
    for (unsigned f = 0; f < 20u; ++f) {
        const uint64_t scan = (f & 1u) ? kScan1 : kScan0;
        nextHandle += 6u;
        const bool tOk = targetStream.regular(now, fence, nextHandle, true, scan);
        const bool lOk = legacyStream.regular(now, fence, nextHandle, true, 0u);
        if (tOk) ++targetGrants;
        if (lOk) ++legacyGrants;
        now += 35000u; // 35 ms/frame (~28 FPS resize; 4 frames = 140 ms >= 125 ms cooldown)
        fence += 2u;
    }
    // Legacy watermark never grants once during continuous child IOSurface creation.
    assert(legacyGrants == 0u);
    // Target-scoped mode learns kScan0 (f=0), kScan1 (f=1), then proves 4 steady frames
    // (f=2,3,4,5) and grants continuously on f=5..19 (15/20 frames)!
    assert(targetGrants == 15u);

    // Triple-buffered scanout {H0, H1, H2} also stabilizes and grants under +6/frame churn.
    Stream triple{};
    const uint64_t ring3[3] = {2001u, 2002u, 2003u};
    unsigned tripleGrants = 0;
    now = 2000000u; fence = 100u; nextHandle = 8000u;
    for (unsigned f = 0; f < 20u; ++f) {
        nextHandle += 6u;
        if (triple.regular(now, fence, nextHandle, true, ring3[f % 3u])) ++tripleGrants;
        now += 35000u;
        fence += 2u;
    }
    // Learns H0(f=0), H1(f=1), H2(f=2), proves 4 steady frames (f=3,4,5,6), grants f=6..19 (14).
    assert(tripleGrants == 14u);
}

void testScanoutRecreationAndThrashVeto() {
    using namespace gkproof;
    constexpr uint64_t kScan0 = 3001u, kScan1 = 3002u, kScanNew = 3099u;
    Stream s{};
    uint64_t now = 1000000u, fence = 10u, next = 4000u;

    // Warm up to steady state on {kScan0, kScan1}.
    bool granted = false;
    for (unsigned f = 0; f < 8u; ++f) {
        next += 4u;
        granted = s.regular(now, fence, next, true, (f & 1u) ? kScan1 : kScan0);
        now += 35000u;
        fence += 2u;
    }
    assert(granted);
    assert(s.hasTarget(kScan0) && s.hasTarget(kScan1) && !s.hasTarget(kScanNew));

    // Swapchain recreates scanout target to unseen kScanNew -> MUST veto immediately!
    assert(!s.regular(now, fence, ++next, true, kScanNew));
    assert(s.hasTarget(kScanNew));
    assert(s.run == 0u);
    now += 35000u; fence += 2u;

    // Must complete full 4-frame + >=125 ms re-proof before granting again!
    for (unsigned r = 0; r < 3u; ++r) {
        assert(!s.regular(now, fence, ++next, true, (r & 1u) ? kScanNew : kScan0));
        now += 35000u; fence += 2u;
    }
    assert(s.regular(now, fence, ++next, true, kScan0));

    // Rotating across 5 distinct scanout handles (> targetCap=4) NEVER grants!
    Stream thrash{};
    now = 5000000u; fence = 10u; next = 9000u;
    for (unsigned f = 0; f < 30u; ++f) {
        const uint64_t h = 4000u + (f % 5u);
        assert(!thrash.regular(now, fence, ++next, true, h));
        now += 40000u;
        fence += 2u;
    }
}

void testRingGapAndIneligibleVetoPreserved() {
    using namespace gkproof;
    constexpr uint64_t kScan0 = 5001u, kScan1 = 5002u, kUnverified = 5999u;
    Stream s{};
    uint64_t now = 1000000u, fence = 10u, next = 6000u;

    // Warm up to steady state.
    bool steady = false;
    for (unsigned f = 0; f < 8u; ++f) {
        steady = s.regular(now, fence, ++next, true, (f & 1u) ? kScan1 : kScan0);
        now += 35000u; fence += 2u;
    }
    assert(steady);

    // Foreign per-process GPU submit inserts a RingGap (+3 instead of +2) -> MUST veto!
    fence += 1u; // total delta = +3 from previous
    assert(!s.regular(now, fence, ++next, true, kScan0));
    assert(s.run == 0u);
    now += 35000u; fence += 2u;
    // Needs 4 clean gap-free frames (>=125 ms) to recover.
    for (unsigned r = 0; r < 3u; ++r) {
        assert(!s.regular(now, fence, ++next, true, (r & 1u) ? kScan0 : kScan1));
        now += 35000u; fence += 2u;
    }
    assert(s.regular(now, fence, ++next, true, kScan1));
    now += 35000u; fence += 2u;

    // Ineligible frame (e.g. failed panelMapping / recovery.permits) MUST veto and NEVER
    // add an unverified handle to targets[].
    assert(!s.regular(now, fence, ++next, false, kUnverified));
    assert(!s.hasTarget(kUnverified));
    assert(s.last == 0u && s.run == 0u);

    // Corrupt >UINT32_MAX fence MUST veto and NEVER record target.
    now += 35000u;
    assert(!s.regular(now, uint64_t(UINT32_MAX) + 1u, ++next, true, kUnverified));
    assert(!s.hasTarget(kUnverified));
}

void testQualifyIntegrationWithTargetStream() {
    using namespace gkproof;
    constexpr uint64_t kVa0 = frameBase;
    constexpr uint64_t kVa1 = frameBase + bytes;
    constexpr uint64_t kH0 = 7001u, kH1 = 7002u;

    gkcache::Manifest manifest{};
    gkcache::Plan plan{};
    manifest.flags = 3u;
    manifest.count = 2u;
    // Entry 0: child IOSurface (read-only, 4 MiB)
    manifest.entries[0] = {1u, 0u, 0x40000000u | 1024u};
    // Entry 1: scanout target (write, full 32 MiB = bytes/4096 pages)
    manifest.entries[1] = {2u, 0u, 0x80000000u | uint32_t(bytes / 4096u)};
    plan.count = 2u;
    plan.handles[0] = 9000u;

    Stream s{};
    uint64_t now = 1000000u, fence = 20u, next = 9000u;
    unsigned grants = 0;
    for (unsigned f = 0; f < 10u; ++f) {
        const uint64_t h = (f & 1u) ? kH1 : kH0;
        const uint64_t va = (f & 1u) ? kVa1 : kVa0;
        manifest.sequence = f + 1u;
        plan.handles[0] = ++next; // brand-new child IOSurface handle every frame!
        plan.handles[1] = h;
        uint64_t selected = 0;
        const Result why = qualify({fence, va}, fence, fence, f + 1u, manifest, plan,
            [&](uint64_t candH, uint64_t candVa) {
                if (candH == h && candVa == va) {
                    selected = candH;
                    return true;
                }
                return false;
            });
        assert(why == Eligible && selected == h);
        if (s.regular(now, fence, next, why == Eligible, selected)) ++grants;
        now += 35000u;
        fence += 2u;
    }
    assert(grants == 5u); // learns H0(0), H1(1), proves 2,3,4,5 -> grants 5..9 (5 frames)

    // Legacy 4-argument call (gk-post-resize=0) preserves exact global watermark behavior.
    Stream legacy{};
    now = 1000000u;
    for (unsigned i = 0; i < 4; ++i)
        assert(!legacy.regular(now + i * 35000u, 10 + 2 * i, 99u, true));
    assert(legacy.regular(now + 4 * 35000u, 18u, 99u, true));
    assert(!legacy.regular(now + 5 * 35000u, 20u, 100u, true));
}

void testFullManifestHandoff() {
    using namespace gkproof;
    constexpr uint32_t pages=uint32_t(bytes/4096u);
    constexpr uint64_t target=UINT64_C(0x100000001);
    gkcache::Manifest manifest{};
    gkcache::Plan plan{};
    manifest.flags=3;
    manifest.sequence=1;
    manifest.count=gkcache::flexLimit;
    for(unsigned i=0;i<manifest.count;++i)
        manifest.entries[i]={i+1u,0,0x40000000u|pages};
    // Only the final entry writes a whole scanout from offset zero.
    manifest.entries[1]={2,1,0x80000000u|pages};
    manifest.entries[2]={3,0,0x80000000u|(pages-1u)};
    auto &last=manifest.entries[manifest.count-1u];
    last.pagesAndFlags=0x80000000u|pages;
    auto resolve=[](uint64_t id,uint64_t &mapped,uint64_t &extent,unsigned &allowed) {
        mapped=id==gkcache::flexLimit ? target : id;
        extent=id==2 ? bytes+4096u : bytes;
        allowed=3;
        return true;
    };
    assert(plan.resolve(manifest,resolve)==gkcache::Complete);
    const Request q{UINT32_MAX-1u,frameBase};
    unsigned matches=0;
    uint64_t selected=0;
    auto check=[&](uint64_t panelFence) {
        selected=0;
        return qualify(q,panelFence,q.fence,manifest.sequence,manifest,plan,
            [&](uint64_t handle,uint64_t va) {
                ++matches;
                if(handle!=target || va!=q.va)return false;
                selected=handle;
                return true;
            });
    };
    assert(check(q.fence)==Eligible && matches==1u && selected==target);
    // The read-only child and target share their low 32 bits. A rotation
    // for the child consumes the ticket as a mismatch, never as queued.
    Handoff handoff{};
    assert(handoff.begin(q,selected,100,Handoff::maxGuardUs));
    assert(handoff.end(uint32_t(q.fence),plan.handles[0],q.va)==Handoff::Different);
    assert(!handoff.active() && !handoff.guardUs);
    assert(!handoff.handle && !handoff.va && !handoff.since);
    assert(handoff.end(uint32_t(q.fence),target,q.va)==Handoff::Empty);
    assert(check(0)==Order && matches==1u && !selected); // one-shot panel fence consumed

    // Reuse the same plan. A duplicate resolved handle in the last slot
    // invalidates it even if storage still contains the old scanout.
    ++manifest.sequence;
    last.handle=manifest.entries[0].handle;
    assert(plan.resolve(manifest,resolve)==gkcache::Invalid && !plan.count);
    assert(check(q.fence)==Access && matches==1u && !selected);
}

void testReferencePassReentry() {
    using namespace gkcache;
    struct Memory {
        unsigned pins;
        unsigned deviceReferences() const {return pins;}
        uint64_t bytes() const {return gkproof::bytes;}
        unsigned spanCount() const {return 1;}
        bool imported() const {return true;}
        bool readOnly() const {return false;}
        bool quarantined() const {return false;}
        bool writeCombined() const {return false;}
    };
    struct Mapping {
        Memory *memory;
        uint64_t handle,iova=gkproof::frameBase;
        unsigned jobs=0,shareability=2,permissions=3,spans=1,mapped_spans=1;
        bool coherent=false,writeback=false;
    };
    constexpr uint64_t target=UINT64_C(0x100000001);
    const uint64_t outer[]={1,2,3,4,5,6,7,target};
    // Cross publish/retire with both overloads used by the VM patches.
    for(unsigned mode=0;mode<4;++mode) {
        const bool publish=mode&1u,indexed=mode&2u;
        Counters c{};
        c.mode=scoped;
        c.wcFrames=2;
        c.flex=1;
        c.liveInputBytes=gkproof::bytes;
        assert(c.armIdle(true));
        Memory mem{1u+unsigned(publish)};
        Mapping m{&mem,target};
        m.jobs=unsigned(publish);
        ReferenceSet refs(outer,8);
        auto omit=[&](uint64_t h) {
            return indexed ? mayOmit(refs,h,4096,0,c.liveInputBytes) :
                             mayOmit(outer,8,h,4096,0,c.liveInputBytes);
        };
        auto skip=[&](auto check) {
            return indexed ? skipFrame(c,m,refs,publish,true,check,true) :
                             skipFrame(c,m,outer,8,publish,true,check,true);
        };
        // The second lookup builds the index. All three handles share a bit.
        assert(!omit(1) && omit(target+256) && !omit(target));
        unsigned checks=0;
        assert(!skip([&](const Memory *) {
            ++checks;
            Manifest list{};
            list.flags=3;
            list.sequence=1;
            list.count=8;
            for(unsigned i=0;i<8;++i)list.entries[i]={64u+i,0,0x40000001u};
            auto resolve=[](uint64_t id,uint64_t &h,uint64_t &size,unsigned &access) {
                h=id;size=4096;access=1;return true;
            };
            Plan plan{};
            assert(plan.resolve(list,resolve)==Complete);
            {
                ReferenceSet nested(plan.handles,plan.count);
                assert(!nested.absent(64) && !nested.absent(71) && nested.absent(target));
                assert(!omit(target));
            }
            // The same Plan storage survives a failed resolve. No stale entry
            // may authorize an omission or even reach the page checker.
            list.entries[7]=list.entries[0];
            assert(plan.resolve(list,resolve)==Invalid && !plan.count);
            ReferenceSet failed(plan.handles,plan.count);
            assert(!mayOmit(failed,target,4096,0,c.liveInputBytes));
            assert(!mayOmit(plan.handles,plan.count,target,4096,0,c.liveInputBytes));
            unsigned failedPlanChecks=0;
            auto reject=[&](const Memory *) {++failedPlanChecks;return false;};
            assert(!skipFrame(c,m,failed,publish,true,reject,true));
            assert(!skipFrame(c,m,plan.handles,plan.count,publish,true,reject,true));
            assert(failedPlanChecks==0);
            return false; // outer WC validation also fails
        }));
        assert(checks==1 && c.read(WcAttr)==1 && !c.read(WcPublish) && !c.read(WcRetire));
        assert(!omit(target) && omit(target+256));
        assert(skip([&](const Memory *) {++checks;return true;}));
        assert(checks==2 && c.read(publish?WcPublish:WcRetire)==1);
        assert(!c.read(IdlePublish) && !c.read(IdleRetire) && !c.read(WcHeld));
        assert(m.jobs==unsigned(publish) && mem.pins==1u+m.jobs);
    }
}

void testFullRingAt120Hz() {
    Stream s{};
    constexpr unsigned frames=12000u;
    auto present=[&](unsigned i,uint64_t target) {
        const uint64_t now=1000000u+uint64_t(i)*1000000u/120u;
        return s.regular(now,10u+2u*i,5000u+6u*i,true,target);
    };
    // At 120 Hz the fourth target is learned at frame 3. The four proofs
    // finish before the 125 ms cooldown, which ends exactly at frame 18.
    for(unsigned i=0;i<frames;++i)
        assert(present(i,1001u+i%Stream::targetCap)==(i>=18u));
    // A fifth target displaces the oldest even after prolonged steady use.
    assert(!present(frames,1005u));
    assert(!s.hasTarget(1001u) && s.hasTarget(1005u) && !s.run);
}

void testScanFenceCancellation() {
    gkproof::ScanFence scan{};
    uint32_t producer=41;
    auto now=[] {return 100u;};
    auto noSleep=[](unsigned) {assert(false);return false;};
    // The display can cancel outside the submit lock during the final
    // DMA read. A ready timestamp cannot resurrect the cancelled ticket.
    assert(scan.reserve(producer,now()));
    assert(!scan.follow(producer,42,now,[&](uint32_t &seen) {
        assert(scan.release(41));
        seen=42;
        return true;
    },noSleep));
    assert(producer==41 && !scan.active());

    // During a lock drop another submitter can reserve the next ticket.
    // Cleanup for the old wait must leave that reservation intact.
    auto pending=[](uint32_t &seen) {seen=41;return true;};
    assert(!scan.follow(producer,42,now,pending,[&](unsigned) {
        assert(scan.release(42) && scan.reserve(43,now()));
        return true;
    }));
    assert(producer==41 && scan.active()==43);
    assert(scan.release(43) && !scan.release(43));
}

void testSameTickWakeLimit() {
    // Repeated IRQ hints without elapsed time must stop after 32 pauses.
    // A real DMA completion on the last recheck must still succeed.
    for(unsigned complete=0;complete<2u;++complete) {
        gkproof::ScanFence scan{};
        uint32_t producer=41;
        unsigned pauses=0;
        auto poll=[&](uint32_t &seen) {
            seen=complete && pauses==32u ? 42u : 41u;
            return true;
        };
        auto pause=[&](unsigned left) {
            assert(scan.active()==42 && left==gkproof::ScanFence::budgetUs);
            assert(pauses<32u);
            ++pauses;
            return true;
        };
        const bool ok=scan.follow(producer,42,[]{return 100u;},poll,pause);
        assert(ok==bool(complete) && pauses==32u);
        assert(producer==41u+complete && !scan.active());
    }
}

void benchmark60HzCommonPath() {
    constexpr unsigned frames=1000000u;
    const uint64_t ring[2]={5001u,5002u};
    volatile unsigned targetGrants=0;
    volatile unsigned legacyGrants=0;
    Stream target{};
    Stream legacy{};
    uint64_t now=6000000u;
    uint64_t fence=500u;
    uint64_t next=21000u;

    const auto start=std::chrono::steady_clock::now();
    for(unsigned i=0;i<frames;++i) {
        next+=6u;
        if(target.regular(now,fence,next,true,ring[i&1u]))++targetGrants;
        now+=frameUs;
        fence+=2u;
    }
    const auto targetEnd=std::chrono::steady_clock::now();
    now=6000000u;
    fence=500u;
    next=21000u;
    for(unsigned i=0;i<frames;++i) {
        next+=6u;
        if(legacy.regular(now,fence,next,true,0u))++legacyGrants;
        now+=frameUs;
        fence+=2u;
    }
    const auto end=std::chrono::steady_clock::now();
    const auto targetNs=std::chrono::duration_cast<std::chrono::nanoseconds>(targetEnd-start).count();
    const auto legacyNs=std::chrono::duration_cast<std::chrono::nanoseconds>(end-targetEnd).count();
    std::printf("BENCH 60Hz frames=%u target_ns_per_frame=%llu legacy_ns_per_frame=%llu target_grants=%u legacy_grants=%u\n",
        frames,
        static_cast<unsigned long long>(targetNs/frames),
        static_cast<unsigned long long>(legacyNs/frames),
        static_cast<unsigned>(targetGrants),static_cast<unsigned>(legacyGrants));
    assert(targetGrants==frames-9u);
    assert(legacyGrants==0u);
}

} // namespace

int main() {
    static_assert(Stream::targetCap==4u,"target ring capacity changed");
    testLegacyWatermarkAndUnrecognizedHandle();
    testResizeTargetRingAt60Hz();
    testInvalidationAndTargetReuse();
    testMissingFrameAndFlipFailure();
    testEvictionAndFailureVetoes();
    testQualifySelectsOnlyTheVerifiedScanoutEntry();
    testResizeChildNewHandleDoesNotVetoScanout();
    testScanoutRecreationAndThrashVeto();
    testRingGapAndIneligibleVetoPreserved();
    testQualifyIntegrationWithTargetStream();
    testFullManifestHandoff();
    testReferencePassReentry();
    testFullRingAt120Hz();
    testScanFenceCancellation();
    testSameTickWakeLimit();
    benchmark60HzCommonPath();
    std::puts("PASS gaokun_present_proof_host");
    return 0;
}
