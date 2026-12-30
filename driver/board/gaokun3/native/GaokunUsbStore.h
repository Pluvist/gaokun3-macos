// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunUsbStore.h: Opt-in external Type-C USB 3.x/2.0 BOT Shared.raw fallback
// for Huawei MateBook E Go (SC8280XP usb0 0x0a600000 / usb1 0x0a800000).
// Never touches internal usb2-mp (0x0a400000) or internal NVMe writes.
#pragma once
#include "GaokunNvmeGpt.h"
#include "GaokunUsb.h"
#include "GaokunUsbStoreCore.h"
#include "GaokunUsbExfat.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/vm_param.h>

namespace GaokunUsbStore {

constexpr uint32_t kAppsSmmuBase = 0x15000000U;
constexpr uint32_t kAppsSmmuMapBytes = 0x2000U;
constexpr uint32_t kAppsSmmuCbBase = 0x15080000U;
constexpr uint32_t kGccBase = 0x00100000U;
constexpr uint32_t kGccMapBytes = 0xac000U;
constexpr uint32_t kDwc3MapBytes = 0x10000U;

constexpr size_t kUsbArenaBytes = 256U * 1024U;
constexpr uint32_t kUsbMaxDataBytes = 64U * 1024U;
constexpr uint32_t kUsbQueuePages = 13U;

constexpr uint32_t kXhciOpUsbCmd = 0x00U;
constexpr uint32_t kXhciOpUsbSts = 0x04U;
constexpr uint32_t kXhciOpPageSize = 0x08U;
constexpr uint32_t kXhciOpCrcr = 0x18U;
constexpr uint32_t kXhciOpDcbaap = 0x30U;
constexpr uint32_t kXhciOpConfig = 0x38U;
constexpr uint32_t kXhciCmdRs = 1U << 0;
constexpr uint32_t kXhciCmdHcrst = 1U << 1;
constexpr uint32_t kXhciStsHch = 1U << 0;
constexpr uint32_t kXhciStsCnr = 1U << 11;

constexpr uint32_t kXhciIrImod = 0x04U;
constexpr uint32_t kXhciIrErstSz = 0x08U;
constexpr uint32_t kXhciIrErstBa = 0x10U;
constexpr uint32_t kXhciIrErdp = 0x18U;

constexpr uint32_t kPortCcs = 1U << 0;
constexpr uint32_t kPortPed = 1U << 1;
constexpr uint32_t kPortPr = 1U << 4;
constexpr uint32_t kPortPp = 1U << 9;
constexpr uint32_t kPortCsc = 1U << 17;
constexpr uint32_t kPortPec = 1U << 18;
constexpr uint32_t kPortWrc = 1U << 19;
constexpr uint32_t kPortOcc = 1U << 20;
constexpr uint32_t kPortPrc = 1U << 21;
constexpr uint32_t kPortPlc = 1U << 22;
constexpr uint32_t kPortCec = 1U << 23;
constexpr uint32_t kPortWpr = 1U << 31;
constexpr uint32_t kPortChangeBits = kPortCsc | kPortPec | kPortWrc | kPortOcc | kPortPrc | kPortPlc | kPortCec;
constexpr uint32_t kPortRwMask = gkusb::portKeep;

constexpr uint32_t kTrbSize = 16U;
constexpr uint32_t kCmdRingTrbs = 64U;
constexpr uint32_t kEventRingTrbs = 128U;
constexpr uint32_t kEpRingTrbs = 64U;
constexpr uint32_t kMaxDci = 32U;
constexpr uint32_t kMaxDeferredEvents = 32U;
constexpr uint32_t kMaxHubDepth = 2U;

constexpr uint32_t kTrbNormal = 1U;
constexpr uint32_t kTrbSetup = 2U;
constexpr uint32_t kTrbData = 3U;
constexpr uint32_t kTrbStatus = 4U;
constexpr uint32_t kTrbLink = 6U;
constexpr uint32_t kTrbEnableSlot = 9U;
constexpr uint32_t kTrbDisableSlot = 10U;
constexpr uint32_t kTrbAddressDevice = 11U;
constexpr uint32_t kTrbConfigureEndpoint = 12U;
constexpr uint32_t kTrbEvaluateContext = 13U;
constexpr uint32_t kTrbResetEndpoint = 14U;
constexpr uint32_t kTrbSetTrDequeue = 16U;
constexpr uint32_t kTrbTransferEvent = 32U;
constexpr uint32_t kTrbCommandCompletion = 33U;

constexpr uint32_t kXhciCompSuccess = 1U;
constexpr uint32_t kXhciCompStall = 6U;
constexpr uint32_t kXhciCompShortPacket = 13U;

constexpr gkusb::Port kExternalPorts[] = {gkusb::c0, gkusb::c1};

inline uint32_t portscOff(uint32_t port) { return 0x400U + 0x10U * (port - 1U); }
inline uint32_t portpmscOff(uint32_t port) { return 0x404U + 0x10U * (port - 1U); }

inline uint32_t mmioRd32(uintptr_t addr) {
    const uint32_t v = *reinterpret_cast<volatile const uint32_t *>(addr);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
inline void mmioWr32(uintptr_t addr, uint32_t val) {
    __asm__ volatile("dmb oshst" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(addr) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}
inline void mmioWr64(uintptr_t addr, uint64_t val) {
    mmioWr32(addr, static_cast<uint32_t>(val));
    mmioWr32(addr + 4U, static_cast<uint32_t>(val >> 32));
}
inline void mmioWr64HighFirst(uintptr_t addr, uint64_t val) {
    mmioWr32(addr + 4U, static_cast<uint32_t>(val >> 32));
    mmioWr32(addr, static_cast<uint32_t>(val));
}
inline void dmaBarrier() { __asm__ volatile("dsb sy" ::: "memory"); }
inline bool &usbArenaCacheableStorage() {
    static bool v = false;
    return v;
}
inline bool isUsbArenaCacheable() {
    return __atomic_load_n(&usbArenaCacheableStorage(), __ATOMIC_ACQUIRE);
}
inline void setUsbArenaCacheable(bool v) {
    __atomic_store_n(&usbArenaCacheableStorage(), v, __ATOMIC_RELEASE);
}
inline void dmaCleanRange(const void *ptr, size_t bytes) {
    if (!isUsbArenaCacheable() || !ptr || !bytes) {
        dmaBarrier();
        return;
    }
    const uintptr_t start = reinterpret_cast<uintptr_t>(ptr) & ~uintptr_t(63U);
    const uintptr_t end = (reinterpret_cast<uintptr_t>(ptr) + bytes + 63U) & ~uintptr_t(63U);
    for (uintptr_t at = start; at < end; at += 64U) {
        __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
    }
    dmaBarrier();
}
inline void dmaInvalRange(const void *ptr, size_t bytes) {
    if (!isUsbArenaCacheable() || !ptr || !bytes) {
        dmaBarrier();
        return;
    }
    const uintptr_t start = reinterpret_cast<uintptr_t>(ptr) & ~uintptr_t(63U);
    const uintptr_t end = (reinterpret_cast<uintptr_t>(ptr) + bytes + 63U) & ~uintptr_t(63U);
    for (uintptr_t at = start; at < end; at += 64U) {
        __asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
    }
    dmaBarrier();
}

inline void delayUs(uint64_t us) {
    if (us >= 1000ULL) {
        IOSleep(static_cast<unsigned>(us / 1000ULL));
        us %= 1000ULL;
    }
    if (us) IODelay(static_cast<unsigned>(us));
}
inline uint64_t nowUs() {
    uint64_t ticks = 0;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(ticks));
    return (ticks / 96ULL) * 5ULL + ((ticks % 96ULL) * 5ULL) / 96ULL;
}

inline void dmaZero(void *dst, size_t n) {
    void *const base = dst;
    const size_t total = n;
    uintptr_t p = reinterpret_cast<uintptr_t>(dst);
    while (n > 0 && (p & 7U) != 0U) {
        *reinterpret_cast<volatile uint8_t *>(p++) = 0U;
        --n;
    }
    while (n >= 8U) {
        *reinterpret_cast<volatile uint64_t *>(p) = 0ULL;
        p += 8U;
        n -= 8U;
    }
    while (n > 0) {
        *reinterpret_cast<volatile uint8_t *>(p++) = 0U;
        --n;
    }
    dmaCleanRange(base, total);
}
inline void dmaToDev(void *dstDma, const void *srcHeap, size_t n) {
    void *const base = dstDma;
    const size_t total = n;
    uintptr_t d = reinterpret_cast<uintptr_t>(dstDma);
    const auto *s = static_cast<const uint8_t *>(srcHeap);
    while (n > 0 && (d & 7U) != 0U) {
        *reinterpret_cast<volatile uint8_t *>(d++) = *s++;
        --n;
    }
    while (n >= 8U) {
        uint64_t w = 0ULL;
        memcpy(&w, s, sizeof(w));
        *reinterpret_cast<volatile uint64_t *>(d) = w;
        d += 8U;
        s += 8U;
        n -= 8U;
    }
    while (n > 0) {
        *reinterpret_cast<volatile uint8_t *>(d++) = *s++;
        --n;
    }
    dmaCleanRange(base, total);
}
inline void dmaFromDev(void *dstHeap, const void *srcDma, size_t n) {
    dmaInvalRange(srcDma, n);
    auto *d = static_cast<uint8_t *>(dstHeap);
    uintptr_t s = reinterpret_cast<uintptr_t>(srcDma);
    while (n > 0 && (s & 7U) != 0U) {
        *d++ = *reinterpret_cast<volatile const uint8_t *>(s++);
        --n;
    }
    while (n >= 8U) {
        const uint64_t w = *reinterpret_cast<volatile const uint64_t *>(s);
        memcpy(d, &w, sizeof(w));
        d += 8U;
        s += 8U;
        n -= 8U;
    }
    while (n > 0) {
        *d++ = *reinterpret_cast<volatile const uint8_t *>(s++);
        --n;
    }
}
inline void dmaDevToDev(void *dstDma, const void *srcDma, size_t n) {
    dmaInvalRange(srcDma, n);
    auto *d = static_cast<volatile uint8_t *>(dstDma);
    const auto *s = static_cast<volatile const uint8_t *>(srcDma);
    for (size_t i = 0; i < n; ++i) d[i] = s[i];
    dmaCleanRange(dstDma, n);
}

inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(uint16_t(p[0]) | (uint16_t(p[1]) << 8));
}
inline uint32_t rdLe32(const uint8_t *p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
inline uint64_t rdLe64(const uint8_t *p) {
    return uint64_t(rdLe32(p)) | (uint64_t(rdLe32(p + 4U)) << 32);
}
inline void wrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}
inline void wrLe64(uint8_t *p, uint64_t v) {
    wrLe32(p, static_cast<uint32_t>(v));
    wrLe32(p + 4U, static_cast<uint32_t>(v >> 32));
}
inline uint32_t rdBe32(const uint8_t *p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}
inline uint64_t rdBe64(const uint8_t *p) {
    return (uint64_t(rdBe32(p)) << 32) | uint64_t(rdBe32(p + 4));
}
inline void wrLe32Vol(volatile uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

// Saved pre-probe APPS_SMMU state plus the 5-page arena-only Stage-1 page
// table descriptor so teardown can either prove safe release or pin DMA and
// quarantine the port on failure.
struct SmmuGrant {
    bool active = false;
    uint64_t table = 0;
    static constexpr unsigned offsets[] = {0x10,0x30,0x20,0x24,0x28,0x2c,0x38,0x3c};
    uint32_t original[8] = {};
    uint32_t oldSctlr = 0;
    uint32_t slot = 0U;
    uint32_t cb = 0U;
    uint32_t oldSmr = 0U;
    uint32_t oldS2cr = 0U;
    uint32_t oldCbar = 0U;
    uint32_t oldCba2r = 0U;
    IOBufferMemoryDescriptor *ptMem = nullptr;
};

inline bool allocUsbSmmuArenaTables(uint64_t dmaPhys, uint64_t dmaBytes,
                                    IOBufferMemoryDescriptor **outMem,
                                    uint64_t *outL1Phys) {
    *outMem = nullptr;
    *outL1Phys = 0ULL;
    const size_t ptBytes = size_t(GaokunUsbStoreCore::kArenaPtPages) * 4096U;
    const IOOptionBits tOpts = IOOptionBits(kIODirectionInOut) | kIOMemoryPhysicallyContiguous;
    IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::withOptions(tOpts, ptBytes, 4096U);
    uint64_t pa = 0ULL;
    const bool prepared = mem && mem->prepare() == kIOReturnSuccess;
    if (prepared) {
        IOByteCount segLen = 0;
        pa = mem->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
        if (segLen < ptBytes) pa = 0ULL;
    }
    if (!mem || !pa || (pa & 4095ULL) != 0ULL || pa + ptBytes > (1ULL << 36)) {
        if (mem) {
            if (prepared) mem->complete();
            mem->release();
        }
        return false;
    }
    auto *ptVirt = static_cast<uint64_t *>(mem->getBytesNoCopy());
    if (!ptVirt ||
        !GaokunUsbStoreCore::buildArenaStage1Tables(
            dmaPhys, dmaBytes, pa, ptVirt, GaokunUsbStoreCore::kArenaPtPages)) {
        mem->complete();
        mem->release();
        return false;
    }
    for (uintptr_t at = reinterpret_cast<uintptr_t>(ptVirt);
         at < reinterpret_cast<uintptr_t>(ptVirt) + ptBytes;
         at += 64U) {
        __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
    }
    dmaBarrier();
    *outMem = mem;
    *outL1Phys = pa;
    return true;
}

inline bool xhciQuiesceBeforeSmmuSwitch(uintptr_t base) {
    const uint32_t gsnpsid = mmioRd32(base + 0xc120U);
    if (gsnpsid != 0x33313130U) return false;
    const uint32_t cap = mmioRd32(base);
    const uint32_t capLen = cap & 0xffU;
    if (cap != 0x01100020U || mmioRd32(base + 4U) != 0x02000340U ||
        mmioRd32(base + 0x10U) != gkusb::c0.hcc) return false;
    const uint32_t hcc1 = mmioRd32(base + 0x10U);
    const uint32_t xecp = (hcc1 >> 16) * 4U;
    if (xecp >= 0x40U && xecp + 8U <= 0x8000U) {
        const uint32_t leg = mmioRd32(base + xecp);
        if (leg != UINT32_MAX && (leg & 0xffU) == 1U) {
            mmioWr32(base + xecp, leg | (1U << 24));
            for (unsigned t = 0; t < 200U; ++t) {
                if ((mmioRd32(base + xecp) & (1U << 16)) == 0U) break;
                delayUs(1000ULL);
            }
            if (mmioRd32(base + xecp) & (1U << 16)) return false;
        }
    }
    // Match GaokunCover::publishExternalUsbC before the first HCRST.
    const uint32_t ctl = mmioRd32(base + 0xc110U);
    const uint32_t ctl1 = mmioRd32(base + 0xc11cU);
    if (ctl == UINT32_MAX || ctl1 == UINT32_MAX) return false;
    if (((ctl >> 12) & 3U) != 1U)
        mmioWr32(base + 0xc110U, (ctl & ~(3U << 12)) | (1U << 12));
    if (!(ctl1 & gkusb::hsResumeOpmode))
        mmioWr32(base + 0xc11cU, ctl1 | gkusb::hsResumeOpmode);
    const uintptr_t op = base + capLen;
    if ((mmioRd32(op + kXhciOpUsbSts) & kXhciStsHch) == 0U) {
        mmioWr32(op + kXhciOpUsbCmd, mmioRd32(op + kXhciOpUsbCmd) & ~(kXhciCmdRs | (1U << 2)));
        const uint64_t deadline = nowUs() + 500000ULL;
        while (nowUs() < deadline && (mmioRd32(op + kXhciOpUsbSts) & kXhciStsHch) == 0U) {
            delayUs(100ULL);
        }
    }
    if ((mmioRd32(op + kXhciOpUsbSts) & kXhciStsHch) == 0U) return false;

    // Issue HCRST and require both HCRST==0 and CNR==0 before claiming DMA is idle.
    mmioWr32(op + kXhciOpUsbCmd, kXhciCmdHcrst);
    const uint64_t rstDeadline = nowUs() + 500000ULL;
    while (nowUs() < rstDeadline) {
        const uint32_t cmd = mmioRd32(op + kXhciOpUsbCmd);
        const uint32_t sts = mmioRd32(op + kXhciOpUsbSts);
        if (cmd != UINT32_MAX && sts != UINT32_MAX &&
            (cmd & kXhciCmdHcrst) == 0U && (sts & kXhciStsCnr) == 0U) {
            break;
        }
        delayUs(100ULL);
    }
    const uint32_t endCmd = mmioRd32(op + kXhciOpUsbCmd);
    const uint32_t endSts = mmioRd32(op + kXhciOpUsbSts);
    return endCmd != UINT32_MAX && endSts != UINT32_MAX &&
           (endCmd & (kXhciCmdRs | kXhciCmdHcrst)) == 0U &&
           (endSts & kXhciStsHch) != 0U &&
           (endSts & kXhciStsCnr) == 0U;
}

inline bool syncUsbBank(uintptr_t cb) {
    mmioWr32(cb + 0x610U, 0U); // TLBIASID(0), local to this bank
    mmioWr32(cb + 0x7f0U, 0U);
    for (unsigned t = 0; t < 1000U; ++t) {
        const uint32_t status = mmioRd32(cb + 0x7f4U);
        if (status == UINT32_MAX) return false;
        if (!(status & 1U)) return true;
        IODelay(10U);
    }
    return false;
}

// The controller has been halted and reset. A different owner, or a failed
// readback, is never permission to free a possibly live mapping.
inline bool restoreUsbBank(uintptr_t gr, uintptr_t bank, const SmmuGrant &g) {
    const uintptr_t route = gr + 0xc00U + 4U * g.slot;
    if (mmioRd32(gr + 0x800U + 4U * g.slot) != g.oldSmr) return false;
    const unsigned owner = mmioRd32(route);
    if (owner != g.oldS2cr && owner != g.cb) return false;
    if (g.active && (owner != g.cb ||
        mmioRd32(bank + 0x20) != uint32_t(g.table) ||
        mmioRd32(bank + 0x24) != uint32_t(g.table >> 32) ||
        mmioRd32(gr + 0x1000U + 4U * g.cb) != 0x1f300U ||
        mmioRd32(gr + 0x1800U + 4U * g.cb) != 1U)) return false;
    if (owner == g.cb) mmioWr32(route, g.oldS2cr);
    if (mmioRd32(route) != g.oldS2cr) return false;
    mmioWr32(bank, 0U);
    if ((mmioRd32(bank) & 1U) || !syncUsbBank(bank)) return false;
    for (unsigned i=0; i<8; ++i) mmioWr32(bank + g.offsets[i], g.original[i]);
    mmioWr32(bank, g.oldSctlr);
    mmioWr32(gr + 0x1000U + 4U * g.cb, g.oldCbar);
    mmioWr32(gr + 0x1800U + 4U * g.cb, g.oldCba2r);
    return mmioRd32(gr + 0x1000U + 4U * g.cb) == g.oldCbar &&
           mmioRd32(gr + 0x1800U + 4U * g.cb) == g.oldCba2r &&
           !(mmioRd32(bank) & 1U) && !(mmioRd32(bank + 0x58) & GaokunUsbStoreCore::kAppsSmmuFaultBits);
}

inline bool releaseAppsSmmuUsb(const SmmuGrant &grant) {
    gkusb::Window s, b;
    if (!grant.active || !s.open(kAppsSmmuBase, kAppsSmmuMapBytes) ||
        !b.open(kAppsSmmuCbBase + grant.cb * 4096U, 4096U)) return false;
    return restoreUsbBank(reinterpret_cast<uintptr_t>(s.ptr), reinterpret_cast<uintptr_t>(b.ptr), grant);
}

inline bool ensureAppsSmmuUsbUnlocked(const gkusb::Port &spec, uint64_t dmaPhys,
                                      uint64_t dmaBytes, SmmuGrant &g, bool &quarantine) {
    namespace C = GaokunUsbStoreCore;
    gkusb::Window s, b;
    if (!s.open(kAppsSmmuBase, kAppsSmmuMapBytes) ||
        (s.read(0) & 0xfff0ffffU) != 0x00200406U || s.read(0x48) ||
        s.read(0x20) != 0x7c017ed4U || s.read(0x24) != 0x6000007fU ||
        s.read(0x28) != 0x5111U) return false;
    const uintptr_t gr = reinterpret_cast<uintptr_t>(s.ptr);
    constexpr unsigned groups=212, banks=127;
    struct Scratch {
        uint32_t smr[groups], s2cr[groups], cbar[banks], ctl[banks], fsr[banks];
    };
    auto *v = static_cast<Scratch *>(IOMalloc(sizeof(Scratch)));
    if (!v) return false;
    struct Guard { Scratch *v; ~Guard() { IOFree(v, sizeof(Scratch)); } } guard{v};
    bzero(v, sizeof(*v));
    for (unsigned i=0; i<groups; ++i) {
        v->smr[i] = s.read(0x800 + 4*i);
        if (v->smr[i] >> 31) v->s2cr[i] = s.read(0xc00 + 4*i);
    }
    const int slot = C::usbRoute(spec.sid, groups, v->smr, v->s2cr);
    if (slot < 0) return false;
    for (unsigned i=0; i<banks; ++i) v->cbar[i] = s.read(0x1000 + 4*i);
    for (unsigned i=C::kUsbStoreCbFirst; i<=C::kUsbStoreCbLast; ++i) {
        if ((v->cbar[i] & 0x300ffU) != 0x20000U) continue;
        gkusb::Window view;
        if (!view.open(kAppsSmmuCbBase + i*4096, 4096, true)) continue;
        v->ctl[i] = view.read(0);
        v->fsr[i] = view.read(0x58);
    }
    const int chosen = C::selectFreeAppsSmmuCb(banks, groups, v->smr, v->s2cr, v->cbar, v->ctl, v->fsr);
    if (chosen < 0 || !b.open(kAppsSmmuCbBase + unsigned(chosen)*4096, 4096)) return false;
    const uintptr_t bank = reinterpret_cast<uintptr_t>(b.ptr);
    g.cb = unsigned(chosen);
    g.slot = unsigned(slot);
    g.oldSmr = v->smr[slot];
    g.oldS2cr = v->s2cr[slot];
    g.oldCbar = v->cbar[chosen];
    g.oldCba2r = s.read(0x1800 + 4*g.cb);
    g.oldSctlr = v->ctl[chosen];
    if (g.oldCba2r == UINT32_MAX) return false;
    for (unsigned i=0; i<8; ++i) g.original[i] = b.read(g.offsets[i]);
    if (!allocUsbSmmuArenaTables(dmaPhys, dmaBytes, &g.ptMem, &g.table)) return false;
    auto reject = [&](bool changed) {
        if (changed && !restoreUsbBank(gr, bank, g)) quarantine = true;
        if (!quarantine) {
            g.ptMem->complete();
            g.ptMem->release();
            g.ptMem = nullptr;
        }
        return false;
    };
    // Revalidate after memory allocation. No new SMR and no global TLB writes.
    for (unsigned i=0; i<groups; ++i) {
        if (s.read(0x800 + 4*i) != v->smr[i] ||
            ((v->smr[i] >> 31) && s.read(0xc00 + 4*i) != v->s2cr[i])) return reject(false);
    }
    for (unsigned i=0; i<banks; ++i)
        if (s.read(0x1000 + 4*i) != v->cbar[i]) return reject(false);
    if (s.read(0x48) || b.read(0) != g.oldSctlr || b.read(0x58) != v->fsr[chosen] ||
        s.read(0x1800 + 4*g.cb) != g.oldCba2r) return reject(false);

    mmioWr32(bank, 0);
    mmioWr32(gr + 0x1800 + 4*g.cb, 1U);
    mmioWr32(gr + 0x1000 + 4*g.cb, 0x1f300U);
    if (s.read(0x1000 + 4*g.cb) != 0x1f300U ||
        s.read(0x1800 + 4*g.cb) != 1U) return reject(true);
    constexpr uint32_t tcr = 28U | (1U<<8) | (1U<<10) | (3U<<12) | (1U<<23);
    const uint32_t setup[] = {(7U<<15) | 1U, tcr, uint32_t(g.table), uint32_t(g.table>>32),
                              0U, 0U, 0xffU, 0U};
    for (unsigned i=0; i<8; ++i) mmioWr32(bank + g.offsets[i], setup[i]);
    if (b.readPair(0x20) != g.table || (b.read(0x30) & tcr) != tcr ||
        b.read(0x38) != 0xffU || !syncUsbBank(bank)) return reject(true);
    mmioWr32(bank, 0x1027U);
    if (!(b.read(0) & 1U) || (b.read(0x58) & C::kAppsSmmuFaultBits) ||
        s.read(0x800 + 4*g.slot) != g.oldSmr || s.read(0xc00 + 4*g.slot) != g.oldS2cr)
        return reject(true);
    mmioWr32(gr + 0xc00 + 4*g.slot, g.cb);
    if (s.read(0xc00 + 4*g.slot) != g.cb || s.read(0x48)) return reject(true);
    g.active = true;
    printf("[GAOKUN-USB-STORE] %s SID 0x%x CB%u slot=%u arena=%u KiB\n",
           spec.name, spec.sid, g.cb, g.slot, unsigned(dmaBytes >> 10));
    return true;
}

inline bool ensureGccUsbClocked(const gkusb::Port &spec) {
    gkusb::Controller view;
    unsigned mask = 0;
    if (!view.gcc.open(kGccBase, kGccMapBytes, true)) return false;
    for (unsigned t=0; t<1000; ++t) {
        if (view.clocked(spec, mask)) return true;
        IODelay(10U);
    }
    return false;
}

inline void dwc3HostQuirks(uintptr_t base) {
    // Clear SUSPHY/ENBLSLPM/PHYSOFTRST on USB2 & USB3, assert DISRXDETINP3, ensure PRTCAP_HOST.
    const uint32_t u2 = mmioRd32(base + 0xc200U);
    const uint32_t u2Clear = (1U << 31) | (1U << 6) | (1U << 8);
    if ((u2 & u2Clear) != 0U) mmioWr32(base + 0xc200U, u2 & ~u2Clear);

    const uint32_t pipe = mmioRd32(base + 0xc2c0U);
    const uint32_t pipeClear = (1U << 31) | (1U << 17) | (1U << 18);
    const uint32_t pipeWant = (pipe & ~pipeClear) | (1U << 28);
    if (pipeWant != pipe) mmioWr32(base + 0xc2c0U, pipeWant);

    uint32_t gctl = mmioRd32(base + 0xc110U);
    if ((gctl & (1U << 11)) != 0U || ((gctl >> 12) & 3U) != 1U) {
        gctl = (gctl & ~((1U << 11) | (3U << 12))) | (1U << 12);
        mmioWr32(base + 0xc110U, gctl);
        IOSleep(10);
    }
}

struct Ring {
    uint8_t *base;
    uint32_t count;
    uint32_t index;
    uint32_t cycle;
};

struct Event {
    uint64_t parameter;
    uint32_t status;
    uint32_t control;
    uint32_t type;
    uint32_t code;
};

struct Device {
    uint32_t slot;
    uint32_t rootPort;
    uint32_t routeString;
    uint32_t speed;
    uint32_t packet0;
    uint32_t ttHubSlot;
    uint32_t ttPortNum;
    uint8_t *deviceContext;
    uint8_t *inputContext;
    Ring ep[kMaxDci];
};

struct Controller {
    uintptr_t base;
    uintptr_t op;
    uintptr_t runtime;
    uintptr_t db;
    uintptr_t ir0;
    uint32_t maxSlots;
    uint32_t maxPorts;
    uint32_t contextSize;
    uint32_t pageSize;
    uint32_t scratchpads;
    uint32_t ac64;
    bool failed;
    const char *stage;
    uint32_t rootPort, rootSpeed, vidPid, completion, scsiOp, sense, resumes;
    uint32_t activeSlot, lastDci, errorEvent;

    uint8_t *dma;
    uint64_t dmaBusBase;
    uint64_t dmaSize;
    uint64_t dmaUsed;

    volatile uint64_t *dcbaa;
    Ring cmd;
    uint8_t *event;
    uint8_t *erst;
    uint32_t eventIndex;
    uint32_t eventCycle;
    Event deferred[kMaxDeferredEvents];
    uint32_t deferredCount;
    uint64_t pollUs;
};

using GaokunUsbStoreCore::kMaxFileExtents;
using GaokunUsbStoreCore::kVgptDataLba;
using FileExtent = GaokunUsbStoreCore::PhysicalExtent;

struct Engine {
    Controller xhci;
    Device dev;
    uint8_t *cbwDma;
    uint8_t *cswDma;
    uint8_t *dataDma;
    uint8_t *ctrlScratchDma;
    uint8_t *cfgScratchHeap;
    uint32_t outDci;
    uint32_t inDci;
    uint32_t tag;
    uint32_t sectorSize;
    uint64_t sectors;
    bool useCdb16;

    bool vgptActive;
    bool vgptHasEsp;
    uint32_t fileExtentCount;
    uint64_t vgptTotalBlocks;
    uint64_t espPhysStart512;
    uint64_t espCount512;
    uint64_t espVirtStart512;
    FileExtent fileExtents[kMaxFileExtents];
    GaokunUsbStoreCore::VirtualGpt gpt;
};

inline uint64_t dmaAddr(const Controller *x, const void *ptr) {
    return x->dmaBusBase + static_cast<uint64_t>(static_cast<const uint8_t *>(ptr) - x->dma);
}

inline uint8_t *xhciAlloc(Controller *x, uint64_t size, uint64_t align) {
    // xHCI TRBs cannot describe a data buffer crossing a 64 KiB boundary.
    // Align the bus address even when the arena starts at a 4 KiB offset.
    const uint64_t off = ((x->dmaBusBase + x->dmaUsed + align - 1ULL) & ~(align - 1ULL)) - x->dmaBusBase;
    if (off > x->dmaSize || size > x->dmaSize - off) return nullptr;
    x->dmaUsed = off + size;
    dmaZero(x->dma + off, static_cast<size_t>(size));
    return x->dma + off;
}

inline void writeTrb(uint8_t *slot, uint64_t param, uint32_t status, uint32_t control) {
    auto *w = reinterpret_cast<volatile uint32_t *>(slot);
    w[0] = static_cast<uint32_t>(param);
    w[1] = static_cast<uint32_t>(param >> 32);
    w[2] = status;
    dmaCleanRange(slot, kTrbSize);
    w[3] = control;
    dmaCleanRange(slot, kTrbSize);
}

inline void ringInit(Controller *x, Ring *r, uint8_t *base, uint32_t count) {
    r->base = base;
    r->count = count;
    r->index = 0U;
    r->cycle = 1U;
    dmaZero(base, static_cast<size_t>(count) * kTrbSize);
    writeTrb(base + (count - 1U) * kTrbSize, dmaAddr(x, base), 0U, (kTrbLink << 10) | (1U << 1) | 1U);
}

inline void forgetDeferred(Controller *x, const uint8_t *slot) {
    const uint64_t pa = dmaAddr(x, slot);
    uint32_t kept = 0U;
    for (uint32_t i = 0; i < x->deferredCount; ++i) {
        const Event &e = x->deferred[i];
        if (e.parameter == pa && (e.type == kTrbTransferEvent || e.type == kTrbCommandCompletion)) continue;
        x->deferred[kept++] = e;
    }
    x->deferredCount = kept;
}

inline uint8_t *ringPush(Controller *x, Ring *r, uint64_t param, uint32_t status, uint32_t control) {
    uint8_t *slot = r->base + r->index * kTrbSize;
    writeTrb(slot, param, status, (control & ~1U) | r->cycle);
    r->index++;
    if (r->index == r->count - 1U) {
        writeTrb(r->base + (r->count - 1U) * kTrbSize, dmaAddr(x, r->base), 0U,
                 (kTrbLink << 10) | (1U << 1) | r->cycle);
        r->index = 0U;
        r->cycle ^= 1U;
    }
    forgetDeferred(x, slot);
    return slot;
}

inline bool xhciPoll(Controller *x, Event *ev) {
    const auto *trb = reinterpret_cast<volatile const uint32_t *>(x->event + x->eventIndex * kTrbSize);
    dmaInvalRange(const_cast<const void *>(static_cast<const volatile void *>(trb)), kTrbSize);
    const uint32_t control = trb[3];
    if ((control & 1U) != x->eventCycle) return false;
    __asm__ volatile("dmb oshld" ::: "memory");
    ev->parameter = uint64_t(trb[0]) | (uint64_t(trb[1]) << 32);
    ev->status = trb[2];
    ev->control = control;
    ev->type = (control >> 10) & 0x3fU;
    ev->code = (ev->status >> 24) & 0xffU;
    if (ev->code != kXhciCompSuccess && ev->code != kXhciCompShortPacket)
        x->errorEvent = (ev->type << 24) | (ev->code << 16) |
                        ((control >> 24) << 8) | ((control >> 16) & 31U);
    x->eventIndex++;
    if (x->eventIndex == kEventRingTrbs) {
        x->eventIndex = 0U;
        x->eventCycle ^= 1U;
    }
    mmioWr64(x->ir0 + kXhciIrErdp, dmaAddr(x, x->event + x->eventIndex * kTrbSize) | (1ULL << 3));
    return true;
}

inline void deferEvent(Controller *x, const Event &ev) {
    // Only these two types have waiters. Port state is read from PORTSC.
    // Other events must not evict a completion from the bounded queue.
    if (ev.type != kTrbTransferEvent && ev.type != kTrbCommandCompletion) return;
    if (x->deferredCount < kMaxDeferredEvents) {
        x->deferred[x->deferredCount++] = ev;
        return;
    }
    for (uint32_t i = 1; i < kMaxDeferredEvents; ++i) x->deferred[i - 1U] = x->deferred[i];
    x->deferred[kMaxDeferredEvents - 1U] = ev;
}

inline void drainPendingEvents(Controller *x) {
    // The controller can refill slots as ERDP advances. Return to port
    // discovery after one ring even if notifications never stop.
    Event ev = {};
    for (uint32_t n = 0; n < kEventRingTrbs && xhciPoll(x, &ev); ++n) deferEvent(x, ev);
}

inline bool takeDeferred(Controller *x, uint32_t type, uint64_t trbPa, Event *out) {
    for (uint32_t i = 0; i < x->deferredCount; ++i) {
        if (x->deferred[i].type != type || x->deferred[i].parameter != trbPa) continue;
        *out = x->deferred[i];
        for (uint32_t k = i + 1U; k < x->deferredCount; ++k) x->deferred[k - 1U] = x->deferred[k];
        x->deferredCount--;
        return true;
    }
    return false;
}

inline bool awaitEvent(Controller *x, uint32_t type, uint64_t trbPa, Event *out, uint32_t timeoutMs,
                       bool bulk = false) {
    if (x->failed) return false;
    if (takeDeferred(x, type, trbPa, out)) return true;
    const uint64_t start = nowUs();
    const uint64_t deadline = start + uint64_t(timeoutMs) * 1000ULL;
    uint64_t slice = start;
    bool deferPause = false;
    Event ev = {};
    uint32_t remaining = kEventRingTrbs;
    do {
        bool matched = false;
        if (xhciPoll(x, &ev)) {
            matched = ev.type == type && ev.parameter == trbPa;
            if (matched) *out = ev;
            else deferEvent(x, ev);
        } else {
            if (!timeoutMs) break;
            const uint64_t elapsed = nowUs() - start;
            if (elapsed < 80ULL) __asm__ volatile("yield");
            else delayUs(elapsed < 2500ULL ? 10ULL : 50ULL);
        }
        if (timeoutMs) {
            // ARM yield and sub-ms IODelay do not block the worker. Carry
            // poll time across fast completions, excluding idle queue time.
            const uint64_t now = nowUs();
            if (bulk && x->pollUs + (now - slice) >= 2500ULL &&
                (matched || (!deferPause && now + 50ULL < deadline))) {
                if (assert_wait_timeout(event_t(&x->pollUs), THREAD_UNINT, 50, kMicrosecondScale) == THREAD_WAITING) {
                    thread_block(THREAD_CONTINUE_NULL);
                } else if (matched || nowUs() + 1000ULL < deadline) {
                    IOSleep(1);
                } else {
                    // The fallback would skip the rest of this transfer's
                    // deadline. Defer it until completion, without rearming.
                    deferPause = true;
                    if (nowUs() >= deadline) break;
                    continue;
                }
                x->pollUs = 0;
                slice = nowUs();
                if (!matched && slice >= deadline) break;
            } else {
                if (bulk && matched) x->pollUs += now - slice;
                if (!matched && now >= deadline) break;
            }
        }
        if (matched) return true;
    } while (timeoutMs || --remaining != 0U);
    x->failed = true; // no ring or DMA reuse after an indeterminate transfer
    return false;
}

inline bool xhciCommand(Controller *x, uint64_t param, uint32_t control, Event *out, uint32_t timeoutMs) {
    if (x->failed) return false;
    uint8_t *slot = ringPush(x, &x->cmd, param, 0U, control);
    mmioWr32(x->db, 0U);
    if (!awaitEvent(x, kTrbCommandCompletion, dmaAddr(x, slot), out, timeoutMs)) return false;
    if (((control >> 10) & 63U) != kTrbDisableSlot) x->completion = out->code;
    return out->code == kXhciCompSuccess;
}

inline bool waitOpBits(Controller *x, uint32_t off, uint32_t mask, uint32_t want, uint32_t timeoutMs) {
    const uint64_t deadline = nowUs() + uint64_t(timeoutMs) * 1000ULL;
    do {
        if ((mmioRd32(x->op + off) & mask) == want) return true;
        delayUs(100ULL);
    } while (nowUs() < deadline);
    return false;
}

inline void xhciStop(Controller *x) {
    if (!x->base || !x->op) return;
    if ((mmioRd32(x->op + kXhciOpUsbSts) & kXhciStsHch) == 0U) {
        mmioWr32(x->op + kXhciOpUsbCmd, mmioRd32(x->op + kXhciOpUsbCmd) & ~kXhciCmdRs);
        (void)waitOpBits(x, kXhciOpUsbSts, kXhciStsHch, kXhciStsHch, 500U);
    }
    mmioWr64(x->op + kXhciOpCrcr, 0ULL);
    mmioWr64(x->op + kXhciOpDcbaap, 0ULL);
}

inline bool xhciInit(Controller *x, uintptr_t base, uint8_t *dma, uint64_t dmaBusBase, uint64_t dmaSize) {
    bzero(x, sizeof(*x));
    x->base = base;
    x->stage = "caps";
    x->dma = dma;
    x->dmaBusBase = dmaBusBase;
    x->dmaSize = dmaSize;

    const uint32_t cap = mmioRd32(base);
    const uint32_t capLen = cap & 0xffU;
    const uint32_t hcs1 = mmioRd32(base + 0x04U);
    const uint32_t hcs2 = mmioRd32(base + 0x08U);
    const uint32_t hcc1 = mmioRd32(base + 0x10U);
    x->op = base + capLen;
    x->runtime = base + (mmioRd32(base + 0x18U) & ~0x1fU);
    x->db = base + (mmioRd32(base + 0x14U) & ~0x3U);
    x->ir0 = x->runtime + 0x20U;
    x->maxSlots = hcs1 & 0xffU;
    x->maxPorts = (hcs1 >> 24) & 0xffU;
    x->contextSize = ((hcc1 >> 2) & 1U) ? 64U : 32U;
    x->ac64 = hcc1 & 1U;
    x->scratchpads = (((hcs2 >> 21) & 0x1fU) << 5) | ((hcs2 >> 27) & 0x1fU);
    if (capLen < 0x20U || !x->maxSlots || !x->maxPorts || !x->ac64 ||
        (x->runtime - base) > 0x7fc0U || (x->db - base + 4U * x->maxSlots) > 0x7ffcU ||
        (x->op - base + portscOff(x->maxPorts)) > 0x7ffcU ||
        !dma || !dmaSize || (dmaBusBase & 4095ULL) != 0ULL ||
        (dmaBusBase + dmaSize) > (1ULL << 36)) {
        return false;
    }
    x->stage = "halt";
    if ((mmioRd32(x->op + kXhciOpUsbSts) & kXhciStsHch) == 0U) {
        mmioWr32(x->op + kXhciOpUsbCmd, mmioRd32(x->op + kXhciOpUsbCmd) & ~kXhciCmdRs);
        if (!waitOpBits(x, kXhciOpUsbSts, kXhciStsHch, kXhciStsHch, 2000U)) return false;
    }
    x->stage = "reset";
    mmioWr32(x->op + kXhciOpUsbCmd, kXhciCmdHcrst);
    if (!waitOpBits(x, kXhciOpUsbCmd, kXhciCmdHcrst, 0U, 2000U)) return false;
    if (!waitOpBits(x, kXhciOpUsbSts, kXhciStsCnr, 0U, 2000U)) return false;
    if ((mmioRd32(x->op + kXhciOpPageSize) & 1U) == 0U) return false;
    x->pageSize = 4096U;
    dwc3HostQuirks(base);

    x->stage = "rings";
    x->dmaUsed = 0ULL;
    x->dcbaa = reinterpret_cast<volatile uint64_t *>(xhciAlloc(x, uint64_t(x->maxSlots + 1U) * 8ULL, 64ULL));
    uint8_t *cmdRing = xhciAlloc(x, uint64_t(kCmdRingTrbs) * kTrbSize, 64ULL);
    x->event = xhciAlloc(x, uint64_t(kEventRingTrbs) * kTrbSize, 64ULL);
    x->erst = xhciAlloc(x, 16ULL, 64ULL);
    if (!x->dcbaa || !cmdRing || !x->event || !x->erst) return false;

    if (x->scratchpads) {
        auto *arr = reinterpret_cast<volatile uint64_t *>(xhciAlloc(x, uint64_t(x->scratchpads) * 8ULL, 64ULL));
        if (!arr) return false;
        for (uint32_t n = 0; n < x->scratchpads; ++n) {
            uint8_t *pg = xhciAlloc(x, x->pageSize, x->pageSize);
            if (!pg) return false;
            arr[n] = dmaAddr(x, pg);
        }
        dmaCleanRange(const_cast<uint64_t *>(arr), static_cast<size_t>(x->scratchpads) * 8U);
        x->dcbaa[0] = dmaAddr(x, const_cast<uint64_t *>(arr));
    }

    ringInit(x, &x->cmd, cmdRing, kCmdRingTrbs);
    x->eventIndex = 0U;
    x->eventCycle = 1U;
    x->deferredCount = 0U;

    *reinterpret_cast<volatile uint64_t *>(x->erst) = dmaAddr(x, x->event);
    reinterpret_cast<volatile uint32_t *>(x->erst)[2] = kEventRingTrbs;
    reinterpret_cast<volatile uint32_t *>(x->erst)[3] = 0U;
    dmaCleanRange(x->erst, 16U);
    dmaCleanRange(const_cast<uint64_t *>(x->dcbaa), static_cast<size_t>(x->maxSlots + 1U) * 8U);

    mmioWr64(x->op + kXhciOpDcbaap, dmaAddr(x, const_cast<uint64_t *>(x->dcbaa)));
    mmioWr32(x->op + kXhciOpConfig, x->maxSlots);
    mmioWr64(x->op + kXhciOpCrcr, dmaAddr(x, x->cmd.base) | 1ULL);
    mmioWr32(x->ir0 + kXhciIrErstSz, 1U);
    mmioWr64(x->ir0 + kXhciIrErdp, dmaAddr(x, x->event));
    mmioWr64HighFirst(x->ir0 + kXhciIrErstBa, dmaAddr(x, x->erst));
    mmioWr32(x->ir0 + kXhciIrImod, 0U);

    x->stage = "run";
    mmioWr32(x->op + kXhciOpUsbCmd, mmioRd32(x->op + kXhciOpUsbCmd) | kXhciCmdRs);
    return waitOpBits(x, kXhciOpUsbSts, kXhciStsHch, 0U, 2000U);
}

inline uint32_t portSc(Controller *x, uint32_t port) { return mmioRd32(x->op + portscOff(port)); }
inline void portScWrite(Controller *x, uint32_t port, uint32_t bits) {
    mmioWr32(x->op + portscOff(port), (portSc(x, port) & kPortRwMask) | bits);
}

inline bool wakeUsb2(Controller *x, unsigned port) {
    if (x->failed) return false;
    if (port != 1U) return true; // c0/c1 each have one USB2 companion port
    const uint32_t ps = portSc(x, port);
    if (gkusb::usb2Link(ps,0)) return true;
    if (gkusb::resumeUsb2IfU3(ps, [x,port](uint32_t value) {
            mmioWr32(x->op + portscOff(port), value);
        }, [](unsigned ms) { IOSleep(ms); }, [x,port]() -> uint32_t {
            const uint32_t cmd = mmioRd32(x->op + kXhciOpUsbCmd);
            if ((cmd & (kXhciCmdRs | kXhciCmdHcrst)) != kXhciCmdRs ||
                (mmioRd32(x->op + kXhciOpUsbSts) & (kXhciStsHch | gkusb::fatal))) return UINT32_MAX;
            return portSc(x, port);
        })) {
        ++x->resumes;
        return true;
    }
    // The TRBs may be visible already. Do not ring, address, or reuse the
    // endpoint until discovery has reset a changed or inaccessible link.
    x->failed = true;
    return false;
}

inline bool ringEndpoint(Controller *x, const Device *d, unsigned dci) {
    if (!wakeUsb2(x, d->rootPort)) return false;
    x->activeSlot = d->slot;
    x->lastDci = dci;
    mmioWr32(x->db + 4U * d->slot, dci);
    return true;
}

inline bool resetRootPort(Controller *x, uint32_t port, uint32_t rstBit, uint32_t doneBit) {
    portScWrite(x, port, kPortChangeBits);
    portScWrite(x, port, rstBit);
    const uint64_t deadline = nowUs() + 1500000ULL;
    while (nowUs() < deadline) {
        const uint32_t st = portSc(x, port);
        const uint32_t ready = doneBit | kPortCcs | kPortPed;
        if ((st & (rstBit | ready)) == ready) return true;
        delayUs(1000ULL);
    }
    return false;
}

inline bool prepareRootPort(Controller *x, uint32_t port) {
    const uint32_t st = portSc(x, port);
    if ((st & kPortCcs) == 0U) return false;
    const bool ss = ((st >> 10) & 0xfU) >= 4U;
    if (ss || port >= 2U) {
        const uint32_t pmsc = mmioRd32(x->op + portpmscOff(port));
        if ((pmsc & 0xffffU) != 0U) mmioWr32(x->op + portpmscOff(port), pmsc & ~0xffffU);
    }
    const bool u0Ready = ss && ((st & kPortPed) != 0U) && (((st >> 5) & 0xfU) == 0U);
    if (!u0Ready) {
        if (!resetRootPort(x, port, kPortPr, kPortPrc) &&
            (!(ss || port >= 2U) || !resetRootPort(x, port, kPortWpr, kPortWrc))) {
            return false;
        }
    }
    portScWrite(x, port, kPortChangeBits);
    drainPendingEvents(x);
    if ((portSc(x, port) & kPortPed) == 0U) return false;
    if (ss || port >= 2U) {
        const uint32_t pmsc = mmioRd32(x->op + portpmscOff(port));
        mmioWr32(x->op + portpmscOff(port), pmsc & ~0xffffU);
    }
    if (!u0Ready) delayUs(50000ULL);
    return true;
}

inline uint8_t *inCtxSlot(Controller *x, Device *d, uint32_t dci) {
    return d->inputContext + x->contextSize * (dci + 1U);
}

inline void disableSlot(Controller *x, Device *d) {
    if (!d->slot) return;
    Event ev = {};
    if (!xhciCommand(x, 0ULL, (kTrbDisableSlot << 10) | (d->slot << 24), &ev, 500U)) {
        x->failed = true;
        return;
    }
    x->dcbaa[d->slot] = 0ULL;
    dmaCleanRange(const_cast<uint64_t *>(&x->dcbaa[d->slot]), 8U);
    d->slot = 0U;
}

inline bool addressDevice(Controller *x, Device *d, uint32_t rootPort, uint32_t route,
                          uint32_t speed, uint32_t ttSlot, uint32_t ttPort) {
    bzero(d, sizeof(*d));
    d->rootPort = rootPort;
    d->routeString = route & 0xfffffU;
    d->speed = speed & 0xfU;
    d->ttHubSlot = ttSlot;
    d->ttPortNum = ttPort;

    Event ev = {};
    x->stage = "slot";
    if (!xhciCommand(x, 0ULL, kTrbEnableSlot << 10, &ev, 1000U)) return false;
    d->slot = (ev.control >> 24) & 0xffU;
    if (!d->slot || d->slot > x->maxSlots) return false;

    d->deviceContext = xhciAlloc(x, uint64_t(x->contextSize) * 32ULL, 64ULL);
    d->inputContext = xhciAlloc(x, uint64_t(x->contextSize) * 33ULL, 64ULL);
    uint8_t *ep0 = xhciAlloc(x, uint64_t(kEpRingTrbs) * kTrbSize, 64ULL);
    if (!d->deviceContext || !d->inputContext || !ep0) {
        disableSlot(x, d);
        return false;
    }
    ringInit(x, &d->ep[1], ep0, kEpRingTrbs);
    d->packet0 = (d->speed >= 4U) ? 512U : (d->speed == 3U ? 64U : 8U);

    auto *ctrl = reinterpret_cast<volatile uint32_t *>(d->inputContext);
    ctrl[0] = 0U;
    ctrl[1] = 0x3U;

    auto *slot = reinterpret_cast<volatile uint32_t *>(inCtxSlot(x, d, 0U));
    slot[0] = d->routeString | (d->speed << 20) | (1U << 27);
    slot[1] = (rootPort & 0xffU) << 16;
    slot[2] = (ttSlot & 0xffU) | ((ttPort & 0xffU) << 8);
    slot[3] = 0U;

    auto *ep = reinterpret_cast<volatile uint32_t *>(inCtxSlot(x, d, 1U));
    const uint64_t ep0Pa = dmaAddr(x, d->ep[1].base);
    ep[0] = 0U;
    ep[1] = (3U << 1) | (4U << 3) | (d->packet0 << 16);
    ep[2] = static_cast<uint32_t>(ep0Pa) | 1U;
    ep[3] = static_cast<uint32_t>(ep0Pa >> 32);
    ep[4] = 8U;
    dmaCleanRange(d->inputContext, static_cast<size_t>(x->contextSize) * 33U);

    x->dcbaa[d->slot] = dmaAddr(x, d->deviceContext);
    dmaCleanRange(const_cast<uint64_t *>(&x->dcbaa[d->slot]), 8U);

    x->stage = "address";
    if (!wakeUsb2(x, rootPort)) return false;
    if (!xhciCommand(x, dmaAddr(x, d->inputContext),
                     (kTrbAddressDevice << 10) | (d->slot << 24), &ev, 2000U)) {
        disableSlot(x, d);
        return false;
    }
    return true;
}

inline int controlTransfer(Controller *x, Device *d, uint32_t reqType, uint32_t req,
                           uint32_t val, uint32_t idx, uint8_t *dmaBuf, uint32_t len, uint32_t timeoutMs) {
    if (x->failed) return -1;
    const uint32_t dirIn = reqType & 0x80U;
    const uint32_t trt = len ? (dirIn ? 3U : 2U) : 0U;
    const uint64_t setup = uint64_t(reqType & 0xffU) |
                           (uint64_t(req & 0xffU) << 8) |
                           (uint64_t(val & 0xffffU) << 16) |
                           (uint64_t(idx & 0xffffU) << 32) |
                           (uint64_t(len & 0xffffU) << 48);

    (void)ringPush(x, &d->ep[1], setup, 8U, (kTrbSetup << 10) | (trt << 16) | (1U << 6));
    if (len) {
        if (dirIn) dmaInvalRange(dmaBuf, len);
        else dmaCleanRange(dmaBuf, len);
        (void)ringPush(x, &d->ep[1], dmaAddr(x, dmaBuf), len,
                       (kTrbData << 10) | (dirIn ? (1U << 16) : 0U));
    }
    uint8_t *last = ringPush(x, &d->ep[1], 0ULL, 0U,
                             (kTrbStatus << 10) | (dirIn ? 0U : (1U << 16)) | (1U << 5));
    if (!ringEndpoint(x, d, 1U)) return -1;

    Event ev = {};
    if (!awaitEvent(x, kTrbTransferEvent, dmaAddr(x, last), &ev, timeoutMs)) return -1;
    x->completion = ev.code;
    if (ev.code != kXhciCompSuccess && ev.code != kXhciCompShortPacket) {
        if (ev.code == kXhciCompStall) {
            Event cmdEv = {};
            (void)xhciCommand(x, 0ULL, (kTrbResetEndpoint << 10) | (d->slot << 24) | (1U << 16), &cmdEv, 500U);
            const uint64_t deq = dmaAddr(x, d->ep[1].base + d->ep[1].index * kTrbSize) | d->ep[1].cycle;
            (void)xhciCommand(x, deq, (kTrbSetTrDequeue << 10) | (d->slot << 24) | (1U << 16), &cmdEv, 500U);
        }
        return -2 - static_cast<int>(ev.code);
    }
    return static_cast<int>(len - (ev.status & 0xffffffU));
}

inline bool updateEp0MaxPkt(Controller *x, Device *d, uint32_t pkt0) {
    if (!pkt0 || pkt0 == d->packet0) return true;
    d->packet0 = pkt0;
    dmaZero(d->inputContext, static_cast<size_t>(x->contextSize) * 33U);
    auto *ctrl = reinterpret_cast<volatile uint32_t *>(d->inputContext);
    ctrl[0] = 0U;
    ctrl[1] = 1U << 1;
    dmaDevToDev(inCtxSlot(x, d, 1U), d->deviceContext + x->contextSize, x->contextSize);
    auto *ep = reinterpret_cast<volatile uint32_t *>(inCtxSlot(x, d, 1U));
    ep[1] = (ep[1] & 0x0000ffffU) | (pkt0 << 16);
    dmaCleanRange(d->inputContext, static_cast<size_t>(x->contextSize) * 33U);
    Event ev = {};
    return xhciCommand(x, dmaAddr(x, d->inputContext),
                       (kTrbEvaluateContext << 10) | (d->slot << 24), &ev, 1000U);
}

inline bool configureHubSlot(Controller *x, Device *d, uint32_t numPorts, uint32_t ttThink) {
    dmaZero(d->inputContext, static_cast<size_t>(x->contextSize) * 33U);
    auto *ctrl = reinterpret_cast<volatile uint32_t *>(d->inputContext);
    ctrl[0] = 0U;
    ctrl[1] = 1U;
    dmaDevToDev(inCtxSlot(x, d, 0U), d->deviceContext, 32U);
    auto *slot = reinterpret_cast<volatile uint32_t *>(inCtxSlot(x, d, 0U));
    slot[0] |= 1U << 26;
    slot[1] = (slot[1] & 0x00ffffffU) | ((numPorts & 0xffU) << 24);
    if (d->speed == 3U) slot[2] = (slot[2] & ~(3U << 16)) | ((ttThink & 3U) << 16);
    dmaCleanRange(d->inputContext, static_cast<size_t>(x->contextSize) * 33U);
    Event ev = {};
    return xhciCommand(x, dmaAddr(x, d->inputContext),
                       (kTrbConfigureEndpoint << 10) | (d->slot << 24), &ev, 1500U);
}

inline bool configureBulkEps(Controller *x, Device *d, const uint32_t dci[2],
                             const uint32_t maxPkt[2], const uint32_t burst[2]) {
    static constexpr uint32_t kEpType[2] = {2U, 6U};
    dmaZero(d->inputContext, static_cast<size_t>(x->contextSize) * 33U);
    uint32_t addMask = 1U;
    uint32_t highest = 1U;
    for (uint32_t i = 0; i < 2U; ++i) {
        if (!dci[i] || dci[i] >= kMaxDci) return false;
        addMask |= 1U << dci[i];
        if (dci[i] > highest) highest = dci[i];
        uint8_t *ring = xhciAlloc(x, uint64_t(kEpRingTrbs) * kTrbSize, 64ULL);
        if (!ring) return false;
        ringInit(x, &d->ep[dci[i]], ring, kEpRingTrbs);
        const uint64_t ringPa = dmaAddr(x, ring);
        auto *ep = reinterpret_cast<volatile uint32_t *>(inCtxSlot(x, d, dci[i]));
        ep[0] = 0U;
        ep[1] = (3U << 1) | (kEpType[i] << 3) | ((burst[i] & 0xfU) << 8) | (maxPkt[i] << 16);
        ep[2] = static_cast<uint32_t>(ringPa) | 1U;
        ep[3] = static_cast<uint32_t>(ringPa >> 32);
        ep[4] = maxPkt[i];
    }
    auto *ctrl = reinterpret_cast<volatile uint32_t *>(d->inputContext);
    ctrl[0] = 0U;
    ctrl[1] = addMask;
    dmaDevToDev(inCtxSlot(x, d, 0U), d->deviceContext, 32U);
    auto *slot = reinterpret_cast<volatile uint32_t *>(inCtxSlot(x, d, 0U));
    slot[0] = (slot[0] & 0x07ffffffU) | (highest << 27);
    dmaCleanRange(d->inputContext, static_cast<size_t>(x->contextSize) * 33U);
    Event ev = {};
    return xhciCommand(x, dmaAddr(x, d->inputContext),
                       (kTrbConfigureEndpoint << 10) | (d->slot << 24), &ev, 2000U);
}

inline void recoverBulkEp(Controller *x, Device *d, uint32_t dci) {
    Event cmdEv = {};
    (void)xhciCommand(x, 0ULL, (kTrbResetEndpoint << 10) | (d->slot << 24) | (dci << 16), &cmdEv, 1000U);
    const uint64_t deq = dmaAddr(x, d->ep[dci].base + d->ep[dci].index * kTrbSize) | d->ep[dci].cycle;
    (void)xhciCommand(x, deq, (kTrbSetTrDequeue << 10) | (d->slot << 24) | (dci << 16), &cmdEv, 1000U);
    const uint32_t epAddr = (dci >> 1) | ((dci & 1U) ? 0x80U : 0x00U);
    (void)controlTransfer(x, d, 0x02U, 1U, 0U, epAddr, nullptr, 0U, 1000U);
}

inline int bulkTransfer(Controller *x, Device *d, uint32_t dci, uint8_t *dmaBuf,
                        uint32_t bytes, uint32_t timeoutMs, bool *outStalled) {
    if (outStalled) *outStalled = false;
    if (x->failed || !dci || dci >= kMaxDci || !d->ep[dci].base) return -1;
    if ((dci & 1U) != 0U) dmaInvalRange(dmaBuf, bytes);
    else dmaCleanRange(dmaBuf, bytes);
    uint8_t *slot = ringPush(x, &d->ep[dci], dmaAddr(x, dmaBuf), bytes,
                             (kTrbNormal << 10) | (1U << 5) | (1U << 2));
    if (!ringEndpoint(x, d, dci)) return -1;

    Event ev = {};
    if (!awaitEvent(x, kTrbTransferEvent, dmaAddr(x, slot), &ev, timeoutMs, true)) return -1;
    x->completion = ev.code;
    if (ev.code != kXhciCompSuccess && ev.code != kXhciCompShortPacket) {
        if (ev.code == kXhciCompStall) {
            if (outStalled) *outStalled = true;
            recoverBulkEp(x, d, dci);
        }
        return -1;
    }
    if ((ev.control >> 24) != d->slot || ((ev.control >> 16) & 31U) != dci ||
        (ev.status & 0xffffffU) > bytes) return -1;
    return static_cast<int>(bytes - (ev.status & 0xffffffU));
}

inline uint32_t parseSsBurst(const uint8_t *tail, uint32_t rem, uint32_t speed, uint32_t maxPkt) {
    if (speed < 4U || maxPkt != 1024U) return 0U;
    for (uint32_t at = 0; at + 2U <= rem;) {
        const uint8_t sz = tail[at];
        const uint8_t ty = tail[at + 1U];
        if (sz < 2U || sz > rem - at || ty == 4U || ty == 5U) break;
        if (ty == 0x30U && sz >= 6U) return tail[at + 2U] & 0xfU;
        at += sz;
    }
    return 0U;
}

inline int botCommand(Engine *m, const uint8_t *cdb, uint8_t cdbLen, uint32_t dataBytes,
                      bool isInput, uint32_t timeoutMs = 4000U) {
    if (m->xhci.failed || !cdb || cdbLen == 0U || cdbLen > 16U) return -1;
    m->xhci.scsiOp = cdb[0];
    dmaZero(m->cbwDma, 31U);
    auto *cbw = reinterpret_cast<volatile uint8_t *>(m->cbwDma);
    wrLe32Vol(cbw + 0U, 0x43425355U);
    const uint32_t tag = ++m->tag;
    wrLe32Vol(cbw + 4U, tag);
    wrLe32Vol(cbw + 8U, dataBytes);
    cbw[12] = (dataBytes && isInput) ? 0x80U : 0x00U;
    cbw[13] = 0U;
    cbw[14] = cdbLen;
    for (uint8_t i = 0; i < cdbLen; ++i) cbw[15U + i] = cdb[i];
    dmaBarrier();

    bool stalled = false;
    m->xhci.stage = "cbw";
    if (bulkTransfer(&m->xhci, &m->dev, m->outDci, m->cbwDma, 31U, 2000U, &stalled) != 31) return -1;

    int moved = 0;
    bool dataStalled = false;
    if (dataBytes > 0U) {
        m->xhci.stage = isInput ? "data-in" : "data-out";
        moved = bulkTransfer(&m->xhci, &m->dev, isInput ? m->inDci : m->outDci,
                             m->dataDma, dataBytes, timeoutMs, &dataStalled);
        if (moved < 0 && (!dataStalled || m->xhci.failed)) return -1;
    }

    m->xhci.stage = "csw";
    dmaZero(m->cswDma, 16U);
    const int cswLen = GaokunUsbStoreCore::readBulkStatus([m](bool *stalledIn) {
        return bulkTransfer(&m->xhci, &m->dev, m->inDci, m->cswDma, 13U, 2000U, stalledIn);
    });
    if (cswLen != 13) {
        m->xhci.stage = cswLen < 0 ? "csw-transfer" : "csw-short";
        return -1;
    }

    uint8_t csw[13] = {};
    dmaFromDev(csw, m->cswDma, sizeof(csw));
    if (rdLe32(csw) != 0x53425355U) {
        m->xhci.stage = "csw-signature";
        return -1;
    }
    if (rdLe32(csw + 4U) != tag) {
        m->xhci.stage = "csw-tag";
        return -1;
    }
    m->xhci.stage = "scsi";
    if (csw[12] != 0U) return (csw[12] == 1U) ? 1 : -1;
    if (dataStalled) return -1;
    return (static_cast<uint32_t>(moved) == dataBytes && rdLe32(csw + 8U) == 0U) ? 0 : -1;
}

inline bool scsiInit(Engine *m) {
    const uint8_t inq[6] = {0x12U, 0U, 0U, 0U, 36U, 0U};
    const uint8_t tur[6] = {};
    const uint8_t cap10Cdb[10] = {0x25U};
    // Let the bridge finish spin-up after SET_CONFIGURATION. Apply equally
    // to both ports, and only before publication of the root volume.
    IOSleep(GaokunUsbStoreCore::kMediaSettleMs);
    const auto deadline = nowUs() + 5000000ULL;
    // A freshly reset bridge can report NOT READY or UNIT ATTENTION when
    // its media is still spinning up. Never retry a failed BOT transport.
    auto probe = [m,deadline](const uint8_t *cdb, uint8_t len, unsigned bytes, unsigned tries) {
        for (unsigned i=0; i<tries; ++i) {
            int rc = botCommand(m, cdb, len, bytes, bytes != 0, 3000U);
            if (rc == 0) return true;
            if (rc != 1) return false;
            const uint8_t sense[6] = {0x03U, 0U, 0U, 0U, 18U, 0U};
            if (botCommand(m, sense, sizeof(sense), 18U, true, 2000U) != 0) return false;
            uint8_t raw[18];
            dmaFromDev(raw, m->dataDma, sizeof(raw));
            const auto s = GaokunUsbStoreCore::parseScsiSense(raw, sizeof(raw));
            m->xhci.scsiOp = cdb[0];
            m->xhci.sense = (uint32_t(s.senseKey) << 16) | (uint32_t(s.asc) << 8) | s.ascq;
            const unsigned waitMs = GaokunUsbStoreCore::initialRetryMs(s);
            if (!waitMs || i+1 == tries || nowUs()+1000ULL*waitMs > deadline) return false;
            IOSleep(waitMs);
        }
        return false;
    };
    if (!probe(inq, sizeof(inq), 36, 3) || !probe(tur, sizeof(tur), 0, 15) ||
        !probe(cap10Cdb, sizeof(cap10Cdb), 8, 2)) return false;

    uint8_t cap10[8] = {};
    dmaFromDev(cap10, m->dataDma, sizeof(cap10));
    const uint32_t last32 = rdBe32(cap10);
    uint32_t blockLen = rdBe32(cap10 + 4U);
    uint64_t last64 = last32;
    m->useCdb16 = false;
    if (last32 == 0xffffffffU) {
        const uint8_t cap16Cdb[16] = {0x9eU, 0x10U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 32U, 0U, 0U};
        if (botCommand(m, cap16Cdb, sizeof(cap16Cdb), 32U, true, 3000U) != 0) return false;
        uint8_t cap16[32] = {};
        dmaFromDev(cap16, m->dataDma, sizeof(cap16));
        last64 = rdBe64(cap16);
        blockLen = rdBe32(cap16 + 8U);
        m->useCdb16 = true;
    }
    m->xhci.stage = "sector";
    if (blockLen != 512U || last64 >= UINT64_MAX / 512U) return false;
    m->sectorSize = blockLen;
    m->sectors = last64 + 1ULL;
    m->xhci.stage = "ready";
    return m->sectors > 0ULL;
}

inline bool attachBotOrHub(Engine *m, const Device &cand, uint32_t depth) {
    Controller *x = &m->xhci;
    Device dev = cand;

    x->stage = "device8";
    if (controlTransfer(x, &dev, 0x80U, 6U, 0x0100U, 0U, m->ctrlScratchDma, 8U, 2000U) != 8) return false;
    uint8_t devDesc[18] = {};
    dmaFromDev(devDesc, m->ctrlScratchDma, 8U);
    const uint32_t realPkt0 = (dev.speed >= 4U) ? 512U : (devDesc[7] >= 8U ? uint32_t(devDesc[7]) : dev.packet0);
    if (!updateEp0MaxPkt(x, &dev, realPkt0)) return false;

    x->stage = "device";
    if (controlTransfer(x, &dev, 0x80U, 6U, 0x0100U, 0U, m->ctrlScratchDma, 18U, 2000U) != 18) return false;
    dmaFromDev(devDesc, m->ctrlScratchDma, 18U);
    const uint8_t devClass = devDesc[4];
    x->vidPid = (uint32_t(rdLe16(devDesc+8)) << 16) | rdLe16(devDesc+10);
    x->stage = "config";

    if (controlTransfer(x, &dev, 0x80U, 6U, 0x0200U, 0U, m->ctrlScratchDma, 9U, 2000U) != 9) return false;
    uint8_t cfgHdr[9] = {};
    dmaFromDev(cfgHdr, m->ctrlScratchDma, 9U);
    const uint32_t totalLen = uint32_t(cfgHdr[2]) | (uint32_t(cfgHdr[3]) << 8);
    if (totalLen < 9U || totalLen > 4096U) return false;
    if (controlTransfer(x, &dev, 0x80U, 6U, 0x0200U, 0U, m->dataDma, totalLen, 2000U) != static_cast<int>(totalLen)) {
        return false;
    }
    uint8_t *cfg = m->cfgScratchHeap;
    dmaFromDev(cfg, m->dataDma, totalLen);
    const uint8_t cfgVal = cfg[5];
    if (!cfgVal) return false;

    x->stage = "interface";
    bool foundBot = false;
    bool isHub = (devClass == 0x09U);
    uint8_t botIf = 0U, botAlt = 0U;
    uint32_t botDci[2] = {0U, 0U}, botPkt[2] = {0U, 0U}, botBurst[2] = {0U, 0U};
    bool inBot = false;
    uint8_t curIf = 0U, curAlt = 0U;
    uint32_t curDci[2] = {0U, 0U}, curPkt[2] = {0U, 0U}, curBurst[2] = {0U, 0U};

    for (uint32_t at = 0; at + 2U <= totalLen;) {
        const uint8_t sz = cfg[at];
        const uint8_t ty = cfg[at + 1U];
        if (sz < 2U || sz > totalLen - at) break;
        if (ty == 4U && sz >= 9U) {
            const uint8_t ifNum = cfg[at + 2U];
            const uint8_t alt = cfg[at + 3U];
            const uint8_t cls = cfg[at + 5U];
            const uint8_t sub = cfg[at + 6U];
            const uint8_t proto = cfg[at + 7U];
            if (cls == 0x09U) isHub = true;
            if (!foundBot) {
                inBot = (cls == 0x08U && sub == 0x06U && proto == 0x50U);
                curIf = ifNum;
                curAlt = alt;
                curDci[0] = curDci[1] = 0U;
                curPkt[0] = curPkt[1] = 0U;
                curBurst[0] = curBurst[1] = 0U;
            }
        } else if (ty == 5U && sz >= 7U && inBot && !foundBot && (cfg[at + 3U] & 3U) == 2U) {
            const uint8_t addr = cfg[at + 2U];
            const uint32_t epNum = addr & 0xfU;
            const uint32_t dir = addr >> 7;
            const uint32_t maxPkt = (uint32_t(cfg[at + 4U]) | (uint32_t(cfg[at + 5U]) << 8)) & 0x7ffU;
            if (epNum && maxPkt && maxPkt <= 1024U) {
                curDci[dir] = epNum * 2U + dir;
                curPkt[dir] = maxPkt;
                curBurst[dir] = parseSsBurst(cfg + at + sz, totalLen - at - sz, dev.speed, maxPkt);
                if (curDci[0] && curDci[1]) {
                    foundBot = true;
                    botIf = curIf;
                    botAlt = curAlt;
                    botDci[0] = curDci[0];
                    botDci[1] = curDci[1];
                    botPkt[0] = curPkt[0];
                    botPkt[1] = curPkt[1];
                    botBurst[0] = curBurst[0];
                    botBurst[1] = curBurst[1];
                }
            }
        }
        at += sz;
    }

    if (foundBot) {
        x->stage = "set-config";
        if (controlTransfer(x, &dev, 0x00U, 9U, cfgVal, 0U, nullptr, 0U, 2000U) < 0) return false;
        // SET_CONFIGURATION already selects alternate 0. A BOT/UAS bridge
        // need not accept a redundant SET_INTERFACE for its default BOT path.
        if (botAlt != 0U) {
            x->stage = "set-alt";
            if (controlTransfer(x, &dev, 0x01U, 11U, botAlt, botIf, nullptr, 0U, 2000U) < 0) return false;
        }
        x->stage = "bulk-eps";
        if (!configureBulkEps(x, &dev, botDci, botPkt, botBurst)) return false;
        m->dev = dev;
        m->outDci = botDci[0];
        m->inDci = botDci[1];
        return scsiInit(m);
    }

    if (!isHub || depth >= kMaxHubDepth) return false;
    if (controlTransfer(x, &dev, 0x00U, 9U, cfgVal, 0U, nullptr, 0U, 2000U) < 0) return false;
    const uint32_t hdVal = (dev.speed >= 4U) ? 0x2a00U : 0x2900U;
    int hdLen = controlTransfer(x, &dev, 0xa0U, 6U, hdVal, 0U, m->ctrlScratchDma, 16U, 2000U);
    if (hdLen < 7 && dev.speed >= 4U) {
        hdLen = controlTransfer(x, &dev, 0xa0U, 6U, 0x2900U, 0U, m->ctrlScratchDma, 16U, 2000U);
    }
    if (hdLen < 7) return false;
    uint8_t hubDesc[16] = {};
    dmaFromDev(hubDesc, m->ctrlScratchDma, 16U);
    uint32_t numPorts = hubDesc[2] > 15U ? 15U : uint32_t(hubDesc[2]);
    if (!numPorts) return false;
    const uint32_t hubChars = uint32_t(hubDesc[3]) | (uint32_t(hubDesc[4]) << 8);
    const uint32_t ttThink = (hubChars >> 5) & 3U;
    const uint32_t pwrGoodMs = uint32_t(hubDesc[5]) * 2U;

    if (dev.speed >= 4U) (void)controlTransfer(x, &dev, 0x20U, 12U, depth, 0U, nullptr, 0U, 1000U);
    if (!configureHubSlot(x, &dev, numPorts, ttThink)) return false;

    for (uint32_t hp = 1U; hp <= numPorts; ++hp) {
        (void)controlTransfer(x, &dev, 0x23U, 3U, 8U, hp, nullptr, 0U, 1000U);
    }
    delayUs(uint64_t(pwrGoodMs > 100U ? pwrGoodMs + 20U : 120U) * 1000ULL);

    for (unsigned waitIter = 0; waitIter < 8U; ++waitIter) {
        bool any = false;
        for (uint32_t hp = 1U; hp <= numPorts; ++hp) {
            if (controlTransfer(x, &dev, 0xa3U, 0U, 0U, hp, m->ctrlScratchDma, 4U, 1000U) == 4) {
                uint8_t ps[4] = {};
                dmaFromDev(ps, m->ctrlScratchDma, 4U);
                if ((ps[0] & 1U) != 0U) {
                    any = true;
                    break;
                }
            }
        }
        if (any) break;
        delayUs(50000ULL);
    }

    for (uint32_t hp = 1U; hp <= numPorts; ++hp) {
        if (controlTransfer(x, &dev, 0xa3U, 0U, 0U, hp, m->ctrlScratchDma, 4U, 1000U) != 4) continue;
        uint8_t ps[4] = {};
        dmaFromDev(ps, m->ctrlScratchDma, 4U);
        uint32_t portSts = uint32_t(ps[0]) | (uint32_t(ps[1]) << 8);
        if ((portSts & 0x0001U) == 0U) continue;
        const bool ssReady = (dev.speed >= 4U) && ((portSts & 0x0003U) == 0x0003U) && (((portSts >> 5) & 0xfU) == 0U);
        if (!ssReady) {
            (void)controlTransfer(x, &dev, 0x23U, 1U, 16U, hp, nullptr, 0U, 1000U);
            if (controlTransfer(x, &dev, 0x23U, 3U, 4U, hp, nullptr, 0U, 1000U) < 0) continue;
            bool resetDone = false;
            const uint64_t rstEnd = nowUs() + 1200000ULL;
            while (nowUs() < rstEnd) {
                delayUs(10000ULL);
                if (controlTransfer(x, &dev, 0xa3U, 0U, 0U, hp, m->ctrlScratchDma, 4U, 1000U) != 4) break;
                dmaFromDev(ps, m->ctrlScratchDma, 4U);
                portSts = uint32_t(ps[0]) | (uint32_t(ps[1]) << 8);
                const uint32_t portChg = uint32_t(ps[2]) | (uint32_t(ps[3]) << 8);
                if ((portSts & (1U << 4)) == 0U &&
                    (((portChg & (1U << 4)) != 0U) || ((portSts & 0x0003U) == 0x0003U))) {
                    resetDone = (portSts & 0x0003U) == 0x0003U;
                    break;
                }
            }
            (void)controlTransfer(x, &dev, 0x23U, 1U, 20U, hp, nullptr, 0U, 1000U);
            if (dev.speed >= 4U) (void)controlTransfer(x, &dev, 0x23U, 1U, 29U, hp, nullptr, 0U, 1000U);
            if (!resetDone) continue;
            delayUs(30000ULL);
        }
        uint32_t childSpeed = (dev.speed >= 4U) ? dev.speed
                            : ((portSts & (1U << 9)) ? 2U : ((portSts & (1U << 10)) ? 3U : 1U));
        const uint32_t childRoute = dev.routeString | ((hp > 15U ? 15U : hp) << (4U * depth));
        uint32_t childTtSlot = 0U, childTtPort = 0U;
        if (childSpeed < 3U) {
            childTtSlot = (dev.speed == 3U) ? dev.slot : dev.ttHubSlot;
            childTtPort = (dev.speed == 3U) ? hp : dev.ttPortNum;
        }
        const uint64_t savedUsed = x->dmaUsed;
        Device child = {};
        if (!addressDevice(x, &child, dev.rootPort, childRoute, childSpeed, childTtSlot, childTtPort)) {
            if (x->failed) return false;
            x->dmaUsed = savedUsed;
            continue;
        }
        if (attachBotOrHub(m, child, depth + 1U)) return true;
        disableSlot(x, &child);
        if (x->failed) return false;
        x->dmaUsed = savedUsed;
    }
    return false;
}

inline bool mscStart(Engine *m, uintptr_t mmio, uint8_t *dma, uint64_t dmaBus, uint64_t dmaSize,
                     uint8_t *cfgHeap) {
    bzero(m, sizeof(*m));
    m->cfgScratchHeap = cfgHeap;
    if (!xhciInit(&m->xhci, mmio, dma, dmaBus, dmaSize)) return false;

    m->xhci.stage = "buffers";
    m->cbwDma = xhciAlloc(&m->xhci, 64ULL, 64ULL);
    m->cswDma = xhciAlloc(&m->xhci, 64ULL, 64ULL);
    m->ctrlScratchDma = xhciAlloc(&m->xhci, 64ULL, 64ULL);
    m->dataDma = xhciAlloc(&m->xhci, kUsbMaxDataBytes, 65536ULL);
    if (!m->cbwDma || !m->cswDma || !m->ctrlScratchDma || !m->dataDma) {
        xhciStop(&m->xhci);
        return false;
    }

    Controller *x = &m->xhci;
    for (uint32_t n = 1U; n <= x->maxPorts; ++n) {
        if ((portSc(x, n) & kPortPp) == 0U) portScWrite(x, n, kPortPp);
    }
    x->stage = "connect";
    const uint64_t connectEnd = nowUs() + 2500000ULL;
    bool anyCcs = false;
    do {
        drainPendingEvents(x);
        for (uint32_t n = 1U; n <= x->maxPorts; ++n) {
            if ((portSc(x, n) & kPortCcs) != 0U) {
                anyCcs = true;
                break;
            }
        }
        if (anyCcs) break;
        delayUs(2000ULL);
    } while (nowUs() < connectEnd);

    if (!anyCcs) {
        xhciStop(x);
        return false;
    }

    // Allow the USB2 connect state to settle before asserting reset.
    delayUs(100000ULL);
    for (unsigned pass = 0; pass < 2U; ++pass) {
        for (uint32_t port = 1U; port <= x->maxPorts; ++port) {
            const uint32_t st = portSc(x, port);
            if ((st & kPortCcs) == 0U) continue;
            const bool isSs = ((st >> 10) & 0xfU) >= 4U;
            if ((pass == 0U && !isSs) || (pass == 1U && isSs)) continue;
            x->rootPort = port;
            x->stage = "port-reset";
            if (!prepareRootPort(x, port)) continue;
            const uint32_t rootSpeed = (portSc(x, port) >> 10) & 0xfU;
            x->rootSpeed = rootSpeed;
            const uint64_t savedUsed = x->dmaUsed;
            Device rootDev = {};
            if (!addressDevice(x, &rootDev, port, 0U, rootSpeed, 0U, 0U)) {
                if (x->failed) return false;
                x->dmaUsed = savedUsed;
                continue;
            }
            if (attachBotOrHub(m, rootDev, 0U)) return true;
            disableSlot(x, &rootDev);
            if (x->failed) return false;
            x->dmaUsed = savedUsed;
        }
    }
    xhciStop(x);
    return false;
}

// One summary per controller, before releasing its mappings. No physical
// addresses, serials or filesystem data. cid = USB VID/PID, not a serial.
inline void reportProbe(const Engine &m, const SmmuGrant &g, const gkusb::Port &port) {
    const auto &x = m.xhci;
    gkusb::Window cb;
    const unsigned fault = cb.open(kAppsSmmuCbBase + 4096*g.cb, 4096, true)
        ? cb.read(0x58) : UINT32_MAX;
    printf("[GKUSB] %s %s p=%u sp=%u cid=%08x u2=%08x u3=%08x sts=%x fsr=%x\n",
           port.name, x.stage ? x.stage : "init", x.rootPort, x.rootSpeed, x.vidPid,
           mmioRd32(x.base + gkusb::portsc(1)), mmioRd32(x.base + gkusb::portsc(2)),
           mmioRd32(x.base + gkusb::sts), fault);
    printf("[GKUSB] %s cc=%u err=%08x timeout=%u slot=%u ep=%u op=%02x sense=%06x resume=%u events=%u\n",
           port.name, x.completion, x.errorEvent, unsigned(x.failed), x.activeSlot, x.lastDci,
           x.scsiOp, x.sense, x.resumes, x.eventIndex);
}

inline bool mscTransferNative(Engine *m, uint64_t nativeLba, uint32_t nativeCount, bool isRead) {
    if (!nativeCount || !m->sectorSize || nativeCount > kUsbMaxDataBytes / m->sectorSize ||
        nativeLba >= m->sectors || nativeCount > m->sectors - nativeLba) {
        return false;
    }
    const uint32_t xferBytes = nativeCount * m->sectorSize;
    const bool need16 = m->useCdb16 || (nativeLba > 0xffffffffULL) ||
                        ((nativeLba + nativeCount - 1ULL) > 0xffffffffULL);
    if (need16) {
        const uint8_t cdb16[16] = {
            static_cast<uint8_t>(isRead ? 0x88U : 0x8aU), 0U,
            static_cast<uint8_t>(nativeLba >> 56), static_cast<uint8_t>(nativeLba >> 48),
            static_cast<uint8_t>(nativeLba >> 40), static_cast<uint8_t>(nativeLba >> 32),
            static_cast<uint8_t>(nativeLba >> 24), static_cast<uint8_t>(nativeLba >> 16),
            static_cast<uint8_t>(nativeLba >> 8), static_cast<uint8_t>(nativeLba),
            static_cast<uint8_t>(nativeCount >> 24), static_cast<uint8_t>(nativeCount >> 16),
            static_cast<uint8_t>(nativeCount >> 8), static_cast<uint8_t>(nativeCount),
            0U, 0U,
        };
        return botCommand(m, cdb16, sizeof(cdb16), xferBytes, isRead, 5000U) == 0;
    }
    const uint32_t lba32 = static_cast<uint32_t>(nativeLba);
    const uint8_t cdb10[10] = {
        static_cast<uint8_t>(isRead ? 0x28U : 0x2aU), 0U,
        static_cast<uint8_t>(lba32 >> 24), static_cast<uint8_t>(lba32 >> 16),
        static_cast<uint8_t>(lba32 >> 8), static_cast<uint8_t>(lba32),
        0U, static_cast<uint8_t>(nativeCount >> 8), static_cast<uint8_t>(nativeCount), 0U,
    };
    return botCommand(m, cdb10, sizeof(cdb10), xferBytes, isRead, 5000U) == 0;
}

inline bool mscRead512(Engine *m, uint64_t lba, uint32_t count, void *dst) {
    if (!dst || m->sectorSize != 512U || !mscTransferNative(m, lba, count, true)) return false;
    dmaFromDev(dst, m->dataDma, count * 512U);
    return true;
}

inline bool mscWrite512(Engine *m, uint64_t lba, uint32_t count, const void *src) {
    if (m->xhci.failed || !src || m->sectorSize != 512U || !count || count > kUsbMaxDataBytes / 512U) return false;
    dmaToDev(m->dataDma, src, count * 512U);
    return mscTransferNative(m, lba, count, false);
}

inline bool mscSync(Engine *m) {
    const uint8_t syncCdb[10] = {0x35U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    const uint8_t senseCdb[6] = {0x03U, 0U, 0U, 0U, 18U, 0U};
    auto runSync = [&]() -> int {
        return botCommand(m, syncCdb, sizeof(syncCdb), 0U, false, 3000U);
    };
    auto readSense = [&](uint8_t *buf, size_t len) -> bool {
        if (botCommand(m, senseCdb, sizeof(senseCdb), static_cast<uint32_t>(len), true, 2000U) != 0) {
            return false;
        }
        dmaFromDev(buf, m->dataDma, len);
        return true;
    };
    return GaokunUsbStoreCore::executeMscSync(runSync, readSense);
}

inline bool mapFileRun(const Engine *m, uint64_t fileRel512, uint32_t want512,
                       uint64_t *outPhys512, uint32_t *outTake512) {
    uint64_t off = fileRel512;
    for (uint32_t i = 0; i < m->fileExtentCount; ++i) {
        const FileExtent &ex = m->fileExtents[i];
        if (off < ex.count512) {
            const uint64_t avail = ex.count512 - off;
            *outPhys512 = ex.physLba512 + off;
            *outTake512 = (avail < want512) ? static_cast<uint32_t>(avail) : want512;
            return true;
        }
        off -= ex.count512;
    }
    return false;
}

inline void normalizeEspBpbSector(uint8_t *sec512) {
    if (sec512[510] == 0x55U && sec512[511] == 0xaaU &&
        memcmp(sec512 + 82U, "FAT32   ", 8U) == 0 &&
        memcmp(sec512 + 71U, "MAC27EFI", 8U) == 0) {
        wrLe32(sec512 + 67U, 0x9865fa98U);
        memcpy(sec512 + 71U, "MAC27EFI   FAT32   ", 19U);
    }
}

inline bool vgptRead512(Engine *m, uint64_t vLba, uint32_t count512, void *dst) {
    const uint64_t dataEnd = kVgptDataLba + uint64_t(GaokunNvme::kSharedImageSectors);
    const uint64_t espEnd = m->vgptHasEsp ? (m->espVirtStart512 + m->espCount512) : 0ULL;
    auto *out = static_cast<uint8_t *>(dst);
    if (vLba >= kVgptDataLba && vLba < dataEnd && count512 <= dataEnd - vLba) {
        uint64_t rel = vLba - kVgptDataLba;
        uint32_t rem = count512;
        while (rem > 0U) {
            uint64_t phys = 0ULL;
            uint32_t take = 0U;
            if (!mapFileRun(m, rel, rem, &phys, &take) || !take) return false;
            if (!mscRead512(m, phys, take, out)) return false;
            out += uint64_t(take) * 512ULL;
            rel += take;
            rem -= take;
        }
        return true;
    }
    if (m->vgptHasEsp && vLba >= m->espVirtStart512 && vLba < espEnd && count512 <= espEnd - vLba) {
        const uint64_t phys = m->espPhysStart512 + (vLba - m->espVirtStart512);
        if (!mscRead512(m, phys, count512, out)) return false;
        if (vLba == m->espVirtStart512) normalizeEspBpbSector(out);
        return true;
    }
    for (uint32_t i = 0; i < count512; ++i, out += 512U) {
        const uint64_t cur = vLba + i;
        if (GaokunUsbStoreCore::readVirtualGptSector(m->gpt, cur, out)) {
            continue;
        } else if (cur >= kVgptDataLba && cur < dataEnd) {
            uint64_t phys = 0ULL;
            uint32_t take = 0U;
            if (!mapFileRun(m, cur - kVgptDataLba, 1U, &phys, &take) || !take) return false;
            if (!mscRead512(m, phys, 1U, out)) return false;
        } else if (m->vgptHasEsp && cur >= m->espVirtStart512 && cur < espEnd) {
            if (!mscRead512(m, m->espPhysStart512 + (cur - m->espVirtStart512), 1U, out)) return false;
            if (cur == m->espVirtStart512) normalizeEspBpbSector(out);
        } else {
            bzero(out, 512U);
        }
    }
    return true;
}

inline bool vgptWrite512(Engine *m, uint64_t vLba, uint32_t count512, const void *src) {
    const uint64_t dataEnd = kVgptDataLba + uint64_t(GaokunNvme::kSharedImageSectors);
    if (vLba < kVgptDataLba || vLba >= dataEnd || count512 > dataEnd - vLba) return false;
    uint64_t rel = vLba - kVgptDataLba;
    uint32_t rem = count512;
    const auto *in = static_cast<const uint8_t *>(src);
    while (rem > 0U) {
        uint64_t phys = 0ULL;
        uint32_t take = 0U;
        if (!mapFileRun(m, rel, rem, &phys, &take) || !take) return false;
        if (!mscWrite512(m, phys, take, in)) return false;
        in += uint64_t(take) * 512ULL;
        rel += take;
        rem -= take;
    }
    return true;
}

inline void initVirtualGpt(Engine *m) {
    auto &vg = m->gpt;
    if (!GaokunUsbStoreCore::buildVirtualGpt(
            GaokunNvme::kSharedImageSectors, GkImages::storeGuid, m->espCount512, &vg)) {
        m->vgptActive = false;
        return;
    }
    m->vgptHasEsp = vg.hasEsp;
    m->espVirtStart512 = vg.espVirtStart512;
    m->vgptTotalBlocks = vg.totalBlocks;
    m->vgptActive = true;
}

inline bool tryAttachExfatSharedFile(Engine *m, GaokunNvme::Report &r, uint32_t *pages) {
    struct PhysicalReader {
        Engine *engine;
        uint32_t *data;
        const char *read(uint64_t lba, unsigned count = 1) {
            if (!count || count > 8U || lba >= engine->sectors || count > engine->sectors - lba)
                return "usb-physical-bounds";
            return mscRead512(engine, lba, count, data) ? nullptr : "usb-physical-read";
        }
    } reader{m, pages + 2048};
    if (m->sectorSize != 512U) return false;
    bzero(&r, sizeof(r));
    r.sector = 512U;
    r.blocks = m->sectors;
    GaokunNvme::TrialLayout layout{};
    const char *status = GaokunNvme::probeGptQueue(reader, r, pages, false, &layout);
    if (!status || strcmp(status, "usb-layout-ok")) return false;
    uint8_t *sec = m->cfgScratchHeap;
    if (!mscRead512(m, layout.esp.start, 1U, sec) ||
        sec[510] != 0x55U || sec[511] != 0xaaU || rdLe16(sec + 11) != 512U ||
        !rdLe32(sec + 32) || rdLe32(sec + 32) > layout.esp.blocks ||
        memcmp(sec + 82, "FAT32   ", 8) || memcmp(sec + 71, "MAC27EFI   ", 11)) return false;
    m->espPhysStart512 = layout.esp.start;
    m->espCount512 = layout.esp.blocks;
    auto read = [m](uint64_t lba, uint32_t count, uint8_t *dst) {
        return mscRead512(m, lba, count, dst);
    };
    if (!GaokunUsbStoreCore::findSharedRaw(read, sec, layout.data.start, layout.data.blocks,
            GaokunNvme::kSharedImageSectors, m->fileExtents, &m->fileExtentCount)) return false;
    initVirtualGpt(m);
    return m->vgptActive;
}

// Queue adapter matching GaokunNvme::Queue<Bus> for probeGptQueue, GkImages::read, and GaokunNvmeBlock::serve.
struct Queue {
    Engine &engine;
    GaokunNvme::Report &r;
    uint32_t *pages;

    const char *read(uint64_t lba, unsigned count = 1) {
        if (!r.sector || !count || count > 8U || lba >= r.blocks || count > r.blocks - lba)
            return "bounds";
        r.lastLba = lba;
        auto *dst = pages + 2048;
        bzero(dst, 4096U);
        const bool ok = engine.vgptActive && vgptRead512(&engine, lba, count, dst);
        if (!ok) return "usb-read-error";
        ++r.ioSeq;
        ++r.reads;
        return nullptr;
    }

    const char *batchRead(uint64_t lba, unsigned count) {
        if (!r.fast || !r.sector || !count || count > 64U || lba >= r.blocks || count > r.blocks - lba)
            return "bounds";
        r.lastLba = lba;
        const unsigned bytes = (count * 512U + 4095U) & ~4095U;
        auto *dst = pages + 5120;
        bzero(dst, bytes);
        const bool ok = engine.vgptActive && vgptRead512(&engine, lba, count, dst);
        if (!ok) return "usb-batch-read-error";
        ++r.ioSeq;
        ++r.reads;
        return nullptr;
    }

    const char *write(uint64_t lba, unsigned count, const void *src) {
        if (!src || !GaokunNvme::writeAllowed(r, lba, count) || count > (r.fast ? 16U : 8U))
            return "read-only";
        r.lastWriteLba = lba;
        const bool ok = engine.vgptActive && vgptWrite512(&engine, lba, count, src);
        if (!ok) return "usb-write-error";
        ++r.ioSeq;
        ++r.writes;
        return nullptr;
    }

    const char *flush() {
        if (!r.writeEnable) return "read-only";
        if (!mscSync(&engine)) return "usb-flush-error";
        ++r.ioSeq;
        ++r.flushes;
        return nullptr;
    }
};

}  // namespace GaokunUsbStore
