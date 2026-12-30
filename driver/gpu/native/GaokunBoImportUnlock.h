// SPDX-License-Identifier: BSD-2-Clause-Patent
// Off-lock BoImport staging policy & orchestration (R4 g.lock reduction).
//
// Runs IOMemoryDescriptor::withAddressRange(), prepare(), span allocation, and
// physical-segment walking into a caller-private NativeAdrenoMemory OUTSIDE
// g.lock, taking g.lock only for the O(1) slot adoption & handle publication
// (and unwinding staged.releaseStagedImport() outside g.lock on racing close or full table).
// Default-on; pass boot-arg gk-import-unlock=0 to restore legacy locked importBo.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace gkimp {

enum Stat : unsigned {
    Ok = 0u,
    Unwind = 1u,
    PrepFail = 2u,
    LockedFallback = 3u,
    Count = 4u,
};

constexpr uint64_t kMaxImportBytes = 1ULL << 28; // NativeAdrenoAbiMaxBoBytesShift (256 MiB)

constexpr bool validImportRequest(uint64_t address, uint64_t bytes,
                                  uint64_t maxBytes = kMaxImportBytes) {
    return address != 0ULL && bytes != 0ULL && ((address | bytes) & 4095ULL) == 0ULL &&
           bytes <= maxBytes && address <= ~0ULL - bytes;
}

inline void bump(volatile uint32_t *stats, Stat which) {
    if (stats && which < Count)
        __atomic_add_fetch(&stats[which], 1u, __ATOMIC_RELAXED);
}

struct Mode {
    // 0 = uninitialized, 1 = disabled (gk-import-unlock=0), 2 = enabled (default).
    unsigned state = 0u;

    template <class Parse>
    bool enabled(Parse parse) {
        const unsigned cached = __atomic_load_n(&state, __ATOMIC_ACQUIRE);
        if (cached)
            return cached == 2u;
        unsigned val = 1u;
        (void)parse("gk-import-unlock", &val, sizeof(val));
        const unsigned resolved = val != 0u ? 2u : 1u;
        __atomic_store_n(&state, resolved, __ATOMIC_RELEASE);
        return resolved == 2u;
    }
};

// Orchestrates off-lock BoImport without holding g.lock across VM wiring or
// span kalloc. Callbacks:
//   canStart()                        - advisory atomic live_ && !draining_ check
//   prepare(uint32_t &prepStage)      - runs staged.importTask(...) off-lock
//   lock()                            - acquires g.lock
//   adopt(prepRc, prepStage, adopted) - under g.lock: verifies live_ && !draining_
//                                       and calls core_->adoptImportedBo(...)
//   unlock()                          - releases g.lock + notifies display gate
//   needsUnwind()                     - true iff staged.backed() && !staged.quarantined()
//   releaseStaged()                   - runs staged.releaseStagedImport() off-lock
template <class Status, Status kOk, Status kNotReady, Status kBadArg,
          class CanStart, class Prepare, class Lock, class Adopt,
          class Unlock, class NeedsUnwind, class ReleaseStaged>
inline Status runOffLock(uint64_t address, uint64_t bytes, uint64_t maxBytes,
                         volatile uint32_t *stats,
                         CanStart canStart, Prepare prepare, Lock lock,
                         Adopt adopt, Unlock unlock,
                         NeedsUnwind needsUnwind, ReleaseStaged releaseStaged) {
    if (!validImportRequest(address, bytes, maxBytes)) {
        bool adopted = false;
        lock();
        const Status rc = adopt(kBadArg, 1u, adopted);
        unlock();
        bump(stats, PrepFail);
        return rc;
    }
    if (!canStart())
        return kNotReady;

    uint32_t prepStage = 0u;
    const Status prepRc = prepare(prepStage);

    bool adopted = false;
    lock();
    const Status rc = adopt(prepRc, prepStage, adopted);
    unlock();

    if (!adopted && needsUnwind()) {
        releaseStaged();
        bump(stats, Unwind);
    } else if (adopted && rc == kOk) {
        bump(stats, Ok);
    } else if (prepRc != kOk) {
        bump(stats, PrepFail);
    }
    return rc;
}

} // namespace gkimp
