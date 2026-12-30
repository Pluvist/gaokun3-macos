#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host ASan/UBSan regression for PR #99 (NativeAdrenoStatus + cross-layer fault propagation)."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools/_lib"))
from tests.test_gpu_appusage_stage import SUBMIT_STUB_HEADERS as APPUSAGE_STUBS  # noqa: E402

HARNESS = r"""
// The assertions also execute the submissions. Keep them active in release builds.
#undef NDEBUG
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "NativeAdrenoStatus.h"
#include "NativeAdrenoRing.h"
#include "NativeAdrenoSubmit.h"

static NativeAdrenoStatus gStatus;

extern "C" void gaokun_gpu_note_fault(void) { gStatus.noteFault(); }
extern "C" void gaokun_frame_trace_fence(uint32_t) {}
extern "C" void gaokun_frame_trace_submit(uint32_t) {}
extern "C" void gaokun_dcvs_notify_submit(void) {}
extern "C" uint64_t mach_absolute_time(void) { return 0ULL; }
extern "C" unsigned gaokun_ttbr_mode(void) { return 0u; }
extern "C" IOReturn gaokun_write_ttbr0(uint64_t) { return kIOReturnSuccess; }
extern "C" void gaokun_perproc_note_submit(void) {}
extern "C" bool gaokun_defer_surface_flush(void) { return false; }
extern "C" void gaokun_revoke_coherence(void) {}
extern "C" void gaokun_publish_window(bool) {}
extern "C" bool gaokun_pt_take(uint64_t *) { return false; }
extern "C" unsigned gk_display_submit = 0u;
extern "C" void gaokun_appusage_note_complete(uint64_t, uint64_t) {}

namespace gkcache {
Counters stats{};
bool singleClient(const NativeAdrenoVm *) { return true; }
bool knownOwners(Counters &, const void *) { return true; }
} // namespace gkcache

namespace {
struct FakeRingIo {
    bool failMmio = false;
    bool failWptr = false;
    unsigned failedWptrWrites = 0;
    uint32_t rptr = 0;
    uint32_t wptr = 0;
};
int ringWrite(void *c, uint32_t reg, uint32_t v) {
    auto *io = static_cast<FakeRingIo *>(c);
    if (io->failMmio) return -1;
    if (reg == 0x0807u && io->failWptr) {
        ++io->failedWptrWrites;
        return -1;
    }
    if (reg == 0x0807u) io->wptr = v;
    return 0;
}
int ringRead(void *c, uint32_t reg, uint32_t *v) {
    auto *io = static_cast<FakeRingIo *>(c);
    if (io->failMmio) return -1;
    *v = (reg == 0x0806u) ? io->rptr : 0u;
    return 0;
}
int ringBarrier(void *) { return 0; }
int ringPublish(void *, const volatile uint32_t *, size_t) { return 0; }
int ringAcquire(void *, volatile uint32_t *, size_t) { return 0; }
} // namespace

static void exerciseRing(bool failCommit) {
    alignas(64) uint32_t ringBuf[2048]{};
    alignas(64) uint32_t scratchBuf[64]{};
    FakeRingIo rio{};
    NativeAdrenoRingIo io{&rio, ringWrite, ringRead, ringBarrier, nullptr, nullptr};
    NativeAdrenoRingCache cache{nullptr, ringPublish, ringAcquire};

    NativeAdrenoRing ring;
    assert(ring.setGeneration(6) == kIOReturnSuccess);
    assert(ring.attach(&io, &cache, ringBuf, sizeof(ringBuf), 0x100000ULL,
                       scratchBuf, sizeof(scratchBuf), 0x200000ULL) == kIOReturnSuccess);

    NativeAdrenoVm vm;
    NativeAdrenoSubmit sub;
    assert(sub.attach(&vm, &ring) == kIOReturnSuccess);
    const NativeAdrenoSubmitBuffer ib{1ULL, 0x20000000ULL, 16u};
    uint32_t fence = 0;

    if (failCommit) {
        // A fresh ring fails during the WPTR write, after holding the IB.
        // The device may have accepted it. Quarantine the job until reset.
        rio.failWptr = true;
        fence = UINT32_MAX;
        assert(sub.submit(&ib, 1u, 0u, &fence) == kIOReturnIOError);
        assert(rio.failedWptrWrites == 1u && fence == 0u);
        assert(ring.poisoned() && sub.poisoned());
        assert(gStatus.faults() == 2u && gStatus.suspends() == 0u);
        assert(sub.detach() == kIOReturnBusy);
        assert(sub.submit(&ib, 1u, 0u, &fence) == kIOReturnNotReady);
        assert(rio.failedWptrWrites == 1u && ring.submissions() == 0u);
        const auto stats = sub.stats();
        assert(stats.submissions == 0u && stats.completed == 0u);
        assert(stats.poisoned_jobs == 1u && sub.outstanding() == 1u);
        assert(stats.references_held == 1u && stats.references_retired == 0u);
        assert(vm.heldCount == 1u && vm.retiredCount == 0u);
        assert(gStatus.faults() == 2u && gStatus.suspends() == 0u);
        puts("[pr99-commit] PASS: independent WPTR failure, IB retained");
        return;
    }

    // Ordinary completion: faults must remain 0
    const uint32_t nopWord = 0x70100000u;
    assert(ring.submit(&nopWord, 1, &fence) == kIOReturnSuccess);
    assert(fence == 1u);
    assert(ring.submissions() == 1u);
    scratchBuf[1] = 1u;
    assert(ring.observeFence(1u, nullptr, 0, nullptr) == NativeAdrenoRingFenceComplete);
    assert(gStatus.faults() == 0 && gStatus.suspends() == 0);

    // Submit a real framed job as well. Only it counts toward Submit stats.
    assert(sub.stats().submissions == 0u);
    assert(sub.submit(&ib, 1u, 0u, &fence) == kIOReturnSuccess);
    assert(fence == 2u && ring.submissions() == 2u && sub.stats().submissions == 1u);
    scratchBuf[1] = fence;
    assert(sub.wait(fence, nullptr, 0) == kIOReturnSuccess);
    assert(sub.stats().completed == 1u && sub.outstanding() == 0u);
    assert(gStatus.faults() == 0 && gStatus.suspends() == 0);

    // Cross-layer propagation test: 0 -> 1 -> 1 -> 1
    // 1) Ring fails first (MMIO failure -> ring.poison()): faults 0 -> 1
    rio.failMmio = true;
    assert(ring.kick() == kIOReturnIOError);
    assert(ring.poisoned());
    assert(gStatus.faults() == 1 && gStatus.suspends() == 0);

    // 2) Submit observes already-poisoned Ring -> sub.poison() propagates without double-counting: faults stays 1
    assert(sub.observeFence(1u, nullptr, 0) == kIOReturnIOError);
    assert(sub.poisoned());
    assert(gStatus.faults() == 1 && gStatus.suspends() == 0);
    assert(ring.submissions() == 2u && sub.stats().submissions == 1u);

    // 3) Repeated reads stay stable (never clear, never re-increment): faults stays 1
    auto c1 = gStatus.counts();
    auto c2 = gStatus.counts();
    assert(c1.faults == 1 && c2.faults == 1 && c1.suspends == 0 && c2.suspends == 0);
    printf("[pr99-cross-layer] PASS: 0 -> 1 -> 1 -> 1 (normal=0, ring poison=+1, submit propagation=+0, reread stable) (ASan/UBSan)\n");
}

int main() {
    assert(gStatus.faults() == 0 && gStatus.suspends() == 0);
    exerciseRing(false);
    exerciseRing(true);
    return 0;
}
"""


class TestGpuStatusStage(unittest.TestCase):
    def test_cross_layer_ring_submit_no_double_count(self) -> None:
        with tempfile.TemporaryDirectory(prefix="pr99-status-") as td:
            tmp = Path(td)
            ring = tmp / "ring"
            stub = tmp / "stub"
            ring.mkdir()
            stub.mkdir()

            adreno650 = ROOT / ".build/upstream/Adreno650"
            if not adreno650.is_dir():
                self.skipTest("Adreno650 upstream source not present")

            for f in ("NativeAdrenoRing.h", "NativeAdrenoRing.cpp", "NativeAdrenoCpInit.h"):
                shutil.copyfile(adreno650 / f, ring / f)
            # core() does not use the release APFS layout. Isolate its import
            # from other tests and allow clean hosts without a generated image.
            with mock.patch.dict(sys.modules), mock.patch.dict(os.environ, GK3_OS="26C5035r"):
                import desktop_gpu

                # This fixture uses the A650 ring. The stable variant expects
                # A740 page-table switching, which this ring does not expose.
                os.environ.pop("GK3_BUILD_KIND", None)
                desktop_gpu.core(ring)

            # Only the temporary host copy needs an alternative to Arm DSB.
            submit = ring / "NativeAdrenoSubmit.cpp"
            code = submit.read_text()
            dsb = '__asm__ volatile("dsb sy":::"memory");'
            self.assertEqual(code.count(dsb), 1)
            submit.write_text(code.replace(
                dsb,
                "#if defined(__aarch64__) || defined(__arm64__)\n"
                + dsb + "\n#else\n__atomic_thread_fence(__ATOMIC_SEQ_CST);\n#endif",
            ))

            for rel, content in APPUSAGE_STUBS.items():
                if rel in ("NativeAdrenoRing.h", "AdrenoPM4.h"):
                    continue
                p = stub / rel
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(content)
            (stub / "IOKit/IOReturn.h").write_text('#pragma once\n#include <IOKit/IOLib.h>\n')
            (stub / "IOKit/IOTypes.h").write_text('#pragma once\n#include <IOKit/IOLib.h>\n')
            (ring / "NativeAdrenoVm.h").unlink()
            shutil.copyfile(stub / "NativeAdrenoVm.h", ring / "NativeAdrenoVm.h")

            pm4_dir = ROOT / ".build/src/UniXNU/kits/AdrenoPM4"
            driver = ["xcrun"] if sys.platform == "darwin" else []
            pm4_o = tmp / "AdrenoPM4.o"
            subprocess.run(
                [*driver, "clang", "-c", "-fsanitize=address,undefined",
                 "-I", str(pm4_dir), str(pm4_dir / "AdrenoPM4.c"), "-o", str(pm4_o)],
                check=True,
            )

            harness = tmp / "harness.cpp"
            harness.write_text(HARNESS)
            exe = tmp / ("status_test.exe" if sys.platform == "win32" else "status_test")
            subprocess.run(
                [
                    *driver, "clang++", "-std=c++20",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(stub), "-I", str(ring), "-I", str(pm4_dir),
                    "-I", str(ROOT / "gpu/native"),
                    str(harness),
                    str(ring / "NativeAdrenoRing.cpp"),
                    str(ring / "NativeAdrenoSubmit.cpp"),
                    str(pm4_o),
                    "-o", str(exe),
                ],
                check=True,
            )
            res = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            self.assertIn("PASS: 0 -> 1 -> 1 -> 1", res.stdout)
            self.assertIn("PASS: independent WPTR failure, IB retained", res.stdout)


if __name__ == "__main__":
    unittest.main()
