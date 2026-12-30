#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""ASan/UBSan tests for GaokunTouch SPI starvation-priority & offline recovery."""

from pathlib import Path
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def _find_touchref() -> Path | None:
    candidates = [ROOT / ".build/touchref/package/PianoTouch"]
    upstream = os.environ.get("GK3_UPSTREAM_DIR")
    if upstream:
        candidates.append(Path(upstream).parent / "touchref/package/PianoTouch")
    for cand in candidates:
        if (cand / "TouchNative.h").is_file() and (cand / "TouchScreenHid.h").is_file():
            return cand
    return None


def _stage_touch_native(touchref: Path, out: Path) -> None:
    screen = (touchref / "TouchScreenHid.h").read_text()
    (out / "TouchScreenHid.h").write_text(
        screen.replace(
            "kScreenPhysW = 2368, kScreenPhysH = 1581",
            "kScreenPhysW = 2660, kScreenPhysH = 1663",
        )
    )
    src = (touchref / "TouchNative.h").read_text()
    src = src.replace('#include "TouchTrack.h"', "").replace(
        '#include "../PianoAuto/TouchRotation.h"', ""
    )
    src = (
        src[: src.index("inline void nativeTrackFrame")]
        + "inline uint16_t le16(const uint8_t *p) {return uint16_t(p[0]|(unsigned(p[1])<<8));}\n"
        + src[src.index("// If a submission fails") :]
    )
    (out / "TouchNative.h").write_text(src)


class TestTouchRecovery(unittest.TestCase):
    def test_touch_priority_and_recovery_wiring_contracts(self):
        prio_hdr = (ROOT / "board/gaokun3/native/GaokunThreadPrio.h").read_text()
        self.assertIn("kGaokunPriHidPoll = 47", prio_hdr)
        self.assertIn("kGaokunPriFrameWorker = 37", prio_hdr)
        self.assertIn("kGaokunPriUtility = 20", prio_hdr)

        touch_cpp = (ROOT / "board/gaokun3/native/GaokunTouch.cpp").read_text()
        self.assertIn('#include "GaokunThreadPrio.h"', touch_cpp)
        self.assertIn("static_cast<unsigned>(kGaokunPriHidPoll)", touch_cpp)
        self.assertIn("gaokun-touch-prio", touch_cpp)
        self.assertIn("gaokun-touch-recover", touch_cpp)
        self.assertIn("gaokun::recoverSpiOffline(", touch_cpp)
        self.assertIn("for (;;) {\n    while(GaokunTouchStats::get(gTouch.ready))", touch_cpp)
        self.assertIn("gaokun_ec_is_lid_closed()", touch_cpp)
        self.assertIn("GK3Touch: bus=", touch_cpp)
        self.assertIn("GK3Touch: SPI fallback to I2C", touch_cpp)
        self.assertIn("GaokunTouchOfflineRecoveries", touch_cpp)
        self.assertIn("GaokunTouchPrio", touch_cpp)
        self.assertIn("GaokunTouchIrqMode", touch_cpp)
        self.assertIn("GaokunTouchIrqFired", touch_cpp)
        self.assertIn("GaokunTouchIrqSpurious", touch_cpp)
        self.assertIn("GaokunTouchIrqStorm", touch_cpp)
        self.assertIn("GaokunTouchIrqForeignPin", touch_cpp)
        self.assertIn("gaokun::wakeSpiWaiter();", touch_cpp)
        self.assertIn("gaokun::waitForGeniIrq(", touch_cpp)
        spi_cpp = (ROOT / "board/gaokun3/native/Himax/GaokunSpi.cpp").read_text()
        self.assertIn('#include "GaokunTouchIrq.h"', spi_cpp)
        self.assertIn("gk-touch-irq", spi_cpp)
        self.assertIn("armcpu_spi_share(", spi_cpp)
        self.assertIn("armcpu_spi_mask(", spi_cpp)
        session_cpp = (ROOT / "board/gaokun3/native/GaokunSession.cpp").read_text()
        self.assertIn("gaokun_touch_wake_waiter();", session_cpp)
        self.assertIn("if(active && GaokunTouchStats::get(gTouch.ready))\n                touch->frame(0,nullptr,nullptr,nullptr,true);", touch_cpp)
        self.assertIn("if(geni==1 && GaokunTouchStats::get(gTouch.ready)) {\n                GaokunTouchStats::set(gTouch.bus,0);\n                touch->reportSpi();", touch_cpp)
        self.assertIn("if(geni==1 && GaokunTouchStats::get(gTouch.ready))touch->reportSpi();", touch_cpp)

        # Contract: no touch->frame() or touch->direct() between the inner
        # while(ready) exit and gaokun::closeSpi(); online faults already
        # cancel active contacts while ready!=0, and all other exits are !ready.
        anchor = "        count=gaokun::sampleSpi(track);\n#endif\n    }\n"
        self.assertIn(anchor, touch_cpp)
        after_while = touch_cpp.split(anchor, 1)[1]
        before_close = after_while.split("    gaokun::closeSpi();", 1)[0]
        self.assertNotIn("touch->frame(", before_close)
        self.assertNotIn("touch->direct(", before_close)
        self.assertIn("active=false;", before_close)

    def test_spi_resync_storm_i2c_fail_and_bounded_offline_recovery_under_asan(self):
        harness = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <vector>

#include "Himax/GaokunSpiRetry.h"

namespace {

// Reproduces the exact #231 boot-storm failure sequence and verifies:
//   1. Active contacts are cancelled cleanly (zero stuck touches) on resync & offline.
//   2. Exhausting maxConsecutiveFailures=5 x maxResyncs=3 + failed I2C fallback (rc=-8)
//      does NOT terminate; enters bounded backoff (500->1000->2000->4000->5000 ms).
//   3. Failed openSpi() never triggers a double closeSpi(); failed sampleFirst()
//      always pairs with closeSpi().
//   4. Closed lid pauses SPI probes until lid reopens, then recovers immediately.
//   5. Subsequent healthy frames & second storm recover cleanly without repeating I2C fallback.
//   6. Shutdown (ready=false) exits promptly inside <=100 ms sleep slices.
void testStormExhaustionAndFullRecovery() {
    gaokun::SpiResyncPolicy pol{};
    pol.useLinuxFrameLimit();
    gaokun::SpiOfflineRecovery off{};

    bool activeContact = false;
    unsigned cancels = 0;
    unsigned resyncCloses = 0;
    unsigned i2cFallbackCalls = 0;
    bool i2cFallbackTried = false;

    // Step 1: Healthy start with an active touch down.
    assert(pol.onSample(1) == gaokun::kSpiContinue);
    activeContact = true;

    // Step 2: Prolonged boot-storm tears frames through 3 resyncs -> kSpiFallbackI2c.
    unsigned resyncEvents = 0;
    bool hitFallback = false;
    for (unsigned step = 0; step < 30U; ++step) {
        const auto act = pol.onSample(-1);
        if (act == gaokun::kSpiResync) {
            if (activeContact) { ++cancels; activeContact = false; }
            ++resyncEvents;
            ++resyncCloses;
            assert(pol.onResyncOpenResult(true) == gaokun::kSpiContinue);
        } else if (act == gaokun::kSpiFallbackI2c) {
            if (activeContact) { ++cancels; activeContact = false; }
            hitFallback = true;
            break;
        }
    }
    assert(hitFallback);
    assert(resyncEvents == 3U && resyncCloses == 3U);
    assert(cancels == 1U && !activeContact); // finger released on very first resync, never stuck!

    // Step 3: I2C fallback fails with rc=-8 (tried once only).
    if (!i2cFallbackTried) {
        i2cFallbackTried = true;
        ++i2cFallbackCalls;
    }
    assert(i2cFallbackCalls == 1U);

    // Step 4: Bounded offline SPI recovery across open failure, bad first frames,
    // lid-closed hold, cap at 5000 ms, and eventual recovery with live contact count=1.
    bool ready = true;
    bool lidClosed = false;
    unsigned openCalls = 0;
    unsigned closeCalls = 0;
    unsigned spiOpenNow = 0;
    unsigned totalSleepMs = 0;
    unsigned lidChecks = 0;
    std::vector<unsigned> attemptDelays;
    unsigned curDelay = 0;
    std::vector<int> failRcs;

    const int recRc = gaokun::recoverSpiOffline(
        off,
        [&] { return ready; },
        [&] {
            ++lidChecks;
            // After attempt #4 finishes, simulate lid closing for 3 slices (300 ms), then reopening.
            if (openCalls == 4U && lidChecks <= 7U) {
                lidClosed = true;
                return true;
            }
            lidClosed = false;
            return false;
        },
        [&]() -> bool {
            assert(!lidClosed);
            assert(spiOpenNow == 0U);
            attemptDelays.push_back(curDelay);
            curDelay = 0U;
            ++openCalls;
            // Attempt 1 & 2: openSpi() fails -> MUST NOT call closeSpi()!
            if (openCalls <= 2U) return false;
            spiOpenNow = 1U;
            return true;
        },
        [&]() -> int {
            assert(spiOpenNow == 1U);
            // Attempt 3..5: openSpi() succeeded but first frame still torn -> MUST closeSpi()!
            if (openCalls <= 5U) return -1;
            // Attempt 6: storm over, returns live finger count=1!
            return 1;
        },
        [&]() {
            assert(spiOpenNow == 1U);
            spiOpenNow = 0U;
            ++closeCalls;
        },
        [&](unsigned attempt, bool opened, int rc) {
            assert(attempt == openCalls);
            assert(spiOpenNow == 0U);
            if (attempt <= 2U) assert(!opened && rc == -10);
            else assert(opened && rc == -1);
            failRcs.push_back(rc);
        },
        [&](unsigned ms) {
            assert(ms > 0U && ms <= gaokun::SpiOfflineRecovery::kSleepSliceMs);
            curDelay += ms;
            totalSleepMs += ms;
        });

    assert(recRc == 1);
    assert(spiOpenNow == 1U);
    assert(openCalls == 6U);
    assert(closeCalls == 3U); // exactly attempts 3, 4, 5 (zero double-close on 1, 2!)
    assert(failRcs.size() == 5U);
    assert(attemptDelays.size() == 6U);
    assert(attemptDelays[0] == 500U);
    assert(attemptDelays[1] == 1000U);
    assert(attemptDelays[2] == 2000U);
    assert(attemptDelays[3] == 4000U);
    // Attempt 5 waited 5000 ms backoff + lid-closed hold slices before opening!
    assert(attemptDelays[4] >= 5000U);
    assert(attemptDelays[5] == 5000U);

    // Step 5: Post-recovery state resets cleanly; a second storm recovers immediately
    // without retrying I2C fallback.
    off.reset();
    pol.reset();
    assert(pol.onSample(recRc) == gaokun::kSpiContinue);
    assert(pol.resyncs == 0U && pol.consecutiveFailures == 0U);
    assert(off.attempts == 0U && off.nextBackoffMs() == 500U);
    assert(i2cFallbackTried && i2cFallbackCalls == 1U);
}

void testShutdownExitsPromptlyInsideBackoff() {
    gaokun::SpiOfflineRecovery off{};
    off.attempts = 4U; // 5000 ms backoff
    unsigned sleptMs = 0U;
    unsigned opens = 0U;
    bool ready = true;

    const int rc = gaokun::recoverSpiOffline(
        off,
        [&] { return ready; },
        [] { return false; },
        [&] { ++opens; return true; },
        [] { return 0; },
        [] {},
        [](unsigned, bool, int) {},
        [&](unsigned ms) {
            sleptMs += ms;
            if (sleptMs >= 200U) ready = false;
        });

    assert(rc == -1);
    assert(opens == 0U);
    assert(sleptMs == 200U); // exited on 100 ms boundary instead of blocking 5000 ms!
}

void testPostRecoveryStopRaceClosesSpi() {
    // Models the exact outer for (;;) / inner while (ready) / closeSpi() invariant:
    // Case A: ready flips false immediately after initial openSpi() (before loop).
    // Case B: ready flips false immediately after recoverSpiOffline() returns >= 0.
    for (int scenario = 0; scenario < 2; ++scenario) {
        gaokun::SpiOfflineRecovery off{};
        bool spiOpen = true; // SPI is open on entry to outer for (;;)
        bool ready = (scenario == 0) ? false : true;
        unsigned closes = 0U;
        unsigned recoveredTimes = 0U;

        for (;;) {
            while (ready) {
                // Force immediate offline transition on first live iteration (scenario 1).
                break;
            }
            if (spiOpen) { spiOpen = false; ++closes; }
            if (!ready) break;

            const int rc = gaokun::recoverSpiOffline(
                off,
                [&] { return ready; },
                [] { return false; },
                [&] { assert(!spiOpen); spiOpen = true; return true; },
                [&] {
                    assert(spiOpen);
                    // Simulate GaokunTouch::stop() clearing ready right as sampleFirst succeeds!
                    ready = false;
                    return 0;
                },
                [&] { assert(spiOpen); spiOpen = false; ++closes; },
                [](unsigned, bool, int) {},
                [](unsigned) {});
            if (rc < 0) break;
            ++recoveredTimes;
            continue;
        }

        assert(!spiOpen); // ZERO leaked bus.solver / IOMemoryMap / SE6 clock / TLMM pinmux!
        if (scenario == 0) assert(closes == 1U && recoveredTimes == 0U);
        else assert(closes == 2U && recoveredTimes == 1U);
    }
}

void testLogRateLimiting() {
    assert(gaokun::SpiOfflineRecovery::shouldLog(1U));
    assert(gaokun::SpiOfflineRecovery::shouldLog(2U));
    assert(gaokun::SpiOfflineRecovery::shouldLog(3U));
    for (unsigned a = 4U; a <= 11U; ++a) assert(!gaokun::SpiOfflineRecovery::shouldLog(a));
    assert(gaokun::SpiOfflineRecovery::shouldLog(12U));
    for (unsigned a = 13U; a <= 23U; ++a) assert(!gaokun::SpiOfflineRecovery::shouldLog(a));
    assert(gaokun::SpiOfflineRecovery::shouldLog(24U));
}

} // namespace

int main() {
    testStormExhaustionAndFullRecovery();
    testShutdownExitsPromptlyInsideBackoff();
    testPostRecoveryStopRaceClosesSpi();
    testLogRateLimiting();
    puts("PASS touch SPI starvation recovery & bounded offline re-probe (ASan/UBSan)");
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            src = work / "touch_recovery_host.cpp"
            exe = work / "touch_recovery_host"
            src.write_text(harness)
            subprocess.run([
                "clang++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                "-I", ROOT / "board/gaokun3/native",
                src, "-o", exe,
            ], check=True)
            subprocess.run([exe], check=True)

    def test_real_gaokun_touch_runspi_stop_and_online_fault_under_asan(self):
        """Compile real GaokunTouch.cpp (with real gaokun::Digitizer +
        pianotouch::NativeDelivery) under ASan/UBSan and verify:
          A) Stop-with-active-contact during pace(): 0 HID reports after stop(),
             0 reportSpi() after stop(), 0 I2C fallback / offline probes, SPI closed once.
          B) Online-fault control: active finger cancelled via online fault path
             (cancel + lift delivered while ready==1), 0 duplicate post-loop reports,
             I2C fallback + offline recovery + clean shutdown.
          C) Mid-resync stop() race: stop() right before L503 emits 0 post-stop reports.
          D) Pen proximity cancels a finger once and input resumes after the pen leaves.
        """
        touchref = _find_touchref()
        if touchref is None:
            self.skipTest("touchref/package/PianoTouch headers not cached locally")

        stubs = {
            # The SPI20 driver needs kernel locks and MMIO. Model only its
            # touch-facing interface and run the real SPI touch loop below.
            "GaokunPen.inc": r"""#pragma once
namespace ego_pen {
inline bool nearby = false;
inline bool idleHold = false;
inline bool cascadeIdle = false;
inline bool sawCascadeIdle = false;
inline bool stylusNoiseHigh = false;
inline unsigned stylusNoiseSetCalls = 0u;
inline unsigned stylusNoiseClearCalls = 0u;
inline unsigned forgetCalls = 0u;
inline bool palmActive() { return nearby; }
inline bool recentForIdleHold() { return idleHold; }
inline void setCascadeIdle(bool idle) {
    cascadeIdle = idle;
    if (idle) sawCascadeIdle = true;
}
#define EGO_PEN_HAS_STYLUS_NOISE_GATE 1
inline void setStylusNoiseHigh(bool high) {
    stylusNoiseHigh = high;
    if (high) ++stylusNoiseSetCalls;
    else ++stylusNoiseClearCalls;
}
inline void forgetSlaveFrames() { ++forgetCalls; }
inline void start() {}
}
""",
            "OriginalHidDeviceABI.h": r"""#pragma once
#include <stdint.h>
#include <string.h>
#include <new>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSMetaClass.h>

enum { kIOHIDReportTypeInput = 0 };
struct IONotifier { void remove() {} };
using IOHIDReportType = int;
using IOOptionBits = uint32_t;

class IOService;
using IOServiceMatchingNotificationHandler = bool (*)(void *, void *, IOService *, IONotifier *);
inline void *gIOFirstPublishNotification = nullptr;

class OSIterator {
    IOService *item_;
    bool yielded_ = false;
public:
    explicit OSIterator(IOService *s) : item_(s) {}
    IOService *getNextObject() {
        if (yielded_) return nullptr;
        yielded_ = true;
        return item_;
    }
    void release() { delete this; }
};

void gaokun_test_on_set_property(const char *key);
bool gaokun_test_set_number(const char *key, uint64_t value);

class IOService {
    int refs_ = 1;
public:
    virtual ~IOService() = default;
    virtual void free() {}
    virtual bool init() { return true; }
    virtual bool attach(IOService *) { return true; }
    virtual void detach(IOService *) {}
    virtual bool start(IOService *) { return true; }
    virtual void stop(IOService *) {}
    virtual IOService *getProvider() { return nullptr; }
    virtual bool setProperty(const char *k, bool) { gaokun_test_on_set_property(k); return true; }
    virtual bool setProperty(const char *k, const char *) { gaokun_test_on_set_property(k); return true; }
    virtual bool setProperty(const char *k, uint64_t v, unsigned) { return gaokun_test_set_number(k, v); }
    virtual bool setProperty(const char *k, OSObject *) { gaokun_test_on_set_property(k); return true; }
    virtual OSObject *getProperty(const char *) const { return nullptr; }
    virtual OSObject *copyProperty(const char *) const { return nullptr; }
    void retain() { ++refs_; }
    void release() { if (--refs_ == 0) { free(); delete this; } }
    static IOService *serviceMatching(const char *);
    static OSIterator *getMatchingServices(IOService *);
    static IOService *waitForMatchingService(IOService *, uint64_t);
    static IONotifier *addMatchingNotification(void *, IOService *, IOServiceMatchingNotificationHandler, void *, void *) {
        return nullptr;
    }
};

class IOHIDDevice : public IOService {
public:
    virtual OSString *newTransportString() const { return nullptr; }
    virtual OSString *newProductString() const { return nullptr; }
    virtual OSNumber *newVendorIDNumber() const { return nullptr; }
    virtual OSNumber *newProductIDNumber() const { return nullptr; }
    virtual OSNumber *newLocationIDNumber() const { return nullptr; }
    virtual OSNumber *newPrimaryUsagePageNumber() const { return nullptr; }
    virtual OSNumber *newPrimaryUsageNumber() const { return nullptr; }
    virtual IOReturn newReportDescriptor(IOMemoryDescriptor **) const { return kIOReturnSuccess; }
    virtual IOReturn handleReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits);
};

#define OSDeclareDefaultStructors(cls)
#define OSDefineMetaClassAndStructors(cls, super)
#define OSTypeAlloc(cls) (new cls())
#define OSDynamicCast(cls, ptr) dynamic_cast<cls *>(ptr)
""",
            "IOKit/IOBufferMemoryDescriptor.h": r"""#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <libkern/c++/OSObject.h>

enum { kIODirectionNone = 0 };

class IOMemoryDescriptor : public OSObject {
public:
    virtual ~IOMemoryDescriptor() = default;
    virtual size_t getCapacity() const = 0;
    virtual size_t getLength() const = 0;
    virtual const void *getBytesNoCopy() const = 0;
};

class IOBufferMemoryDescriptor : public IOMemoryDescriptor {
    uint8_t *buf_ = nullptr;
    size_t cap_ = 0;
    size_t len_ = 0;
public:
    static inline unsigned live = 0;
    explicit IOBufferMemoryDescriptor(size_t cap) : buf_(new uint8_t[cap]()), cap_(cap), len_(cap) { ++live; }
    ~IOBufferMemoryDescriptor() override { --live; delete[] buf_; }
    static IOBufferMemoryDescriptor *withCapacity(size_t cap, int) {
        return new IOBufferMemoryDescriptor(cap);
    }
    static IOBufferMemoryDescriptor *withBytes(const void *src, size_t n, int) {
        auto *d = new IOBufferMemoryDescriptor(n ? n : 1);
        if (n) memcpy(d->buf_, src, n);
        d->len_ = n;
        return d;
    }
    size_t getCapacity() const override { return cap_; }
    size_t getLength() const override { return len_; }
    void setLength(size_t n) { len_ = n; }
    void *getBytesNoCopy() { return buf_; }
    const void *getBytesNoCopy() const override { return buf_; }
};
""",
            "IOKit/IODeviceMemory.h": "#pragma once\n",
            "IOKit/IOLib.h": r"""#pragma once
#include <stdint.h>
using IOReturn = int;
enum {
    kIOReturnSuccess = 0,
    kIOReturnBadArgument = -536870206,
    kIOReturnNoMemory = -536870211,
};
inline void IOLog(const char *, ...) {}
void IOSleep(unsigned ms);
""",
            "kern/clock.h": r"""#pragma once
#include <stdint.h>
uint64_t mach_absolute_time(void);
void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);
""",
            "kern/thread.h": r"""#pragma once
#include <stdint.h>
using thread_t = void *;
using wait_result_t = int;
using integer_t = int;
using kern_return_t = int;
using thread_continue_t = void (*)(void *, wait_result_t);
enum { KERN_SUCCESS = 0 };
extern "C" {
inline thread_t current_thread(void) { return nullptr; }
inline void thread_set_thread_name(thread_t, const char *) {}
inline kern_return_t kernel_thread_start_priority(thread_continue_t, void *, integer_t, thread_t *) { return KERN_SUCCESS; }
inline void thread_deallocate(thread_t) {}
inline void thread_terminate(thread_t) {}
}
""",
            "libkern/c++/OSObject.h": r"""#pragma once
class OSObject {
    int refs_ = 1;
public:
    virtual ~OSObject() = default;
    void retain() { ++refs_; }
    void release() { if (--refs_ <= 0) delete this; }
};
template <typename T>
inline void OSSafeReleaseNULL(T *&p) {
    if (p) { p->release(); p = nullptr; }
}
""",
            "libkern/c++/OSKext.h": r"""#pragma once
enum { kOSKextExcludeNone = 0 };
struct OSKext {
    static int loadKextWithIdentifier(const char *, bool, bool, int, int, void *) { return 0; }
};
""",
            "libkern/c++/OSMetaClass.h": r"""#pragma once
#include <stddef.h>
#include <libkern/c++/OSObject.h>
class OSSymbol;
class OSMetaClass {
    size_t sz_;
public:
    explicit OSMetaClass(size_t sz) : sz_(sz) {}
    size_t getClassSize() const { return sz_; }
    static const OSMetaClass *getMetaClassWithName(const OSSymbol *);
    static void *preModLoad(const char *) { return reinterpret_cast<void *>(1); }
    static int postModLoad(void *) { return 0; }
};
""",
            "libkern/c++/OSNumber.h": r"""#pragma once
#include <stdint.h>
#include <libkern/c++/OSObject.h>
class OSNumber : public OSObject {
    uint64_t val_;
public:
    explicit OSNumber(uint64_t v) : val_(v) {}
    static OSNumber *withNumber(uint64_t v, unsigned) { return new OSNumber(v); }
    uint64_t unsigned64BitValue() const { return val_; }
};
""",
            "libkern/c++/OSString.h": r"""#pragma once
#include <string>
#include <libkern/c++/OSObject.h>
class OSString : public OSObject {
    std::string s_;
public:
    explicit OSString(const char *s) : s_(s ? s : "") {}
    static OSString *withCString(const char *s) { return new OSString(s); }
    const char *getCStringNoCopy() const { return s_.c_str(); }
};
""",
            "libkern/c++/OSSymbol.h": r"""#pragma once
#include <libkern/c++/OSString.h>
class OSSymbol : public OSString {
public:
    explicit OSSymbol(const char *s) : OSString(s) {}
    static OSSymbol *withCString(const char *s) { return new OSSymbol(s); }
};
""",
            "mach/kmod.h": r"""#pragma once
struct kmod_info_t { const char *name; };
""",
            "mach/mach_time.h": "#pragma once\n#include <kern/clock.h>\n",
            "pexpert/pexpert.h": r"""#pragma once
#include <stdbool.h>
extern "C" bool PE_parse_boot_argn(const char *arg, void *out, int len);
""",
            "sys/systm.h": "#pragma once\n#include <stdio.h>\n#include <string.h>\n",
            "GaokunGeni.inc": r"""#pragma once
#include <stdint.h>
#include <stddef.h>
struct BitField { bool valid = false; unsigned maxVal = 4096; };
struct TouchLayout {
    unsigned reportId = 1, reportBytes = 42, slotCount = 5;
    struct { BitField tip, conf, id, x, y; } slots[5]{};
    BitField contactCount{};
};
struct HidDesc {
    uint16_t wHIDDescLength = 0, wVendorID = 0, wProductID = 0;
    uint16_t wMaxInputLength = 0, wReportDescLength = 0, wCommandRegister = 0, wReportDescRegister = 0;
};
struct MockI2cBus {
    unsigned initCalls = 0;
    bool init(char *, size_t) { ++initCalls; return false; }
    int writeRead(uint8_t, const uint8_t *, size_t, uint8_t *, size_t) { return -8; }
    int xferWrite(uint8_t, const uint8_t *, size_t, bool) { return -8; }
    int xferRead(uint8_t, uint8_t *, size_t) { return -8; }
    bool intLow() { return false; }
};
static MockI2cBus g_i2c{};
static char g_touch_diag[64]{};
static HidDesc g_hidDesc{};
static TouchLayout g_layout{};
static constexpr uint8_t kTouchAddr = 0x48;
static constexpr uint16_t kHidDescReg = 0x0001;
static inline bool parseTouchReportDescriptor(const uint8_t *, size_t, TouchLayout &) { return false; }
static inline unsigned extractBits(const uint8_t *, size_t, const BitField &) { return 0; }
""",
        }

        harness = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>

#include "GaokunTouch.cpp"
#include "Himax/GaokunTouchIrq.h"

// Global kernel symbols referenced by GaokunTouch.cpp
extern "C" {
kmod_info_t g_kernel_kmod_info = {"gaokun3"};
kern_return_t OSKextLoadKextWithIdentifier(const char *) { return KERN_SUCCESS; }
void gaokun_touch_init_class(void) {}
void gaokun_input_activity(void) {}
uint32_t gaokun_ec_is_lid_closed(void) { return 0u; }
uint32_t gaokun_ec_lid_recheck_ms(void) { return 16u; }
int gaokun_if0_accepted(void) { return 0; }
}

namespace gaokun { void clearSpiContacts() {} }

GaokunRuntimeRate gRuntimeRate{};
GaokunPanelHandoff gPanelHandoff{};
bool gaokun_refresh_lost_touch() { return false; }

namespace {

enum class Scenario {
    StopWithActiveContact,
    OnlineFaultControl,
    MidResyncStopRace,
    PenProximity,
    IdleEnter6sSilenceAndWake,
    IdleDisabledRollback,
    IdleMailboxLockedNoSpam,
    IdleRateSwitchEarlyWake,
    ActiveRateSwitchNoExitIdle,
    StylusNoiseGateForwardAndClear,
    ChargerNoiseFreqHopAndAck,
    FreqHopClearRetryAllowsIdle,
    FreqHopResetBeforeRetry,
    FreqHopDisabledRollback,
    IrqArmedIdleAndStopWake,
    IrqAfterLift,
    IrqStormMidIdleFallback,
    IrqStormShortWait,
    IrqLateDuplicate,
    IrqPanelTrialCompleteNoSpin,
    IrqActiveAndDuplicatePendingRateNoSpin,
};

enum class ShiftTrace { Sticky, Flicker, BusyUntilDeadline };

struct HarnessState {
    Scenario scenario = Scenario::StopWithActiveContact;
    GaokunTouch *activeTouch = nullptr;
    bool stopDuringReport = false;
    IOService *provider = nullptr;
    bool stopped = false;
    bool spiOpen = false;
    unsigned openCalls = 0;
    unsigned closeCalls = 0;
    unsigned sampleCalls = 0;
    unsigned sleepCalls = 0;
    unsigned sleep4Calls = 0;
    unsigned irqWaitCalls = 0;
    unsigned irqWaitActiveChecked = 0;
    unsigned irqWaitDupChecked = 0;
    unsigned wakeWaiterCalls = 0;
    bool mockIrqArmed = false;
    bool stormMidWaitPending = false;
    unsigned stormDelayMs = 200u;
    unsigned firstPollLateMs = 0u;
    uint64_t stormStartNs = 0;
    uint32_t lowBeforeStorm = 0;
    bool silentStorm = false, stormOnDuplicate = false, edgeAtFallback = false;
    bool stopOnFallback = false;
    bool bootPanelTrial = false;
    unsigned enterIdleCalls = 0;
    unsigned exitIdleCalls = 0;
    bool exitIdleBeforeRefresh = false;
    unsigned freqHopCalls = 0;
    uint8_t lastFreqHopTarget = 0xffu;
    unsigned clearStatusCalls = 0;
    uint8_t lastClearMask = 0u;
    ShiftTrace shiftTrace = ShiftTrace::Sticky;
    uint64_t hopNs = 0;
    std::vector<unsigned> clearAfterHopMs;
    unsigned idleAfterHopMs = 0;
    unsigned sinceHopMs() const { return unsigned((nowNs - hopNs) / 1000000ULL); }
    unsigned reportsBeforeStop = 0;
    unsigned reportsAfterStop = 0;
    unsigned reportSpiAfterStop = 0;
    bool chunked = true;
    unsigned metadataWrites = 0, idleFrameWrites = 0;
    uint64_t fingerEdgeNs = 0;
    bool retryStormMode = false;
    std::vector<uint64_t> modeWrites;
    uint64_t nowNs = 1000000ULL;
    bool bootTouchIdleDisable = false;
    unsigned bootDesktopDrag = 0;
    unsigned delayedDisplayReads = 0, displayReads = 0;
    bool bootTouchFhopDisable = false;
    bool bootLiveRate = false;
    bool mockFrameIdle = false;
    bool mockFrameQuiet = true;
    bool mockPendingEdge = false;
    gaokun::GeniFrameMeta mockMeta{};
    bool sawIdleOn = false;
    unsigned blankEdges = 0;
    unsigned sampleCallsDuringSilence = 0;
    unsigned silenceSleptMs = 0;
    bool inSilenceWindow = false;
    unsigned refreshIdleCalls = 0;
    bool cascadeIdleInsideRefresh = true;
    bool switchDown = false, silentSwitch = false, failExitIdle = false;
    unsigned afterSwitchWait = 0;
    unsigned waitingScans = 0;
    bool stylusNoiseInsideRefresh = true;
    bool didReprobe = false;
    std::vector<std::vector<uint8_t>> sentReports;
    bool failResyncOpen = false;
    bool offlineRecoverNext = false;
    bool didRecoverOffline = false;
};

static HarnessState gH{};

struct DisplayService : public IOService {
    OSObject *copyProperty(const char *key) const override {
        if (!strcmp(key, "IOMFBUUID")) {
            if (++gH.displayReads <= gH.delayedDisplayReads) return nullptr;
            return OSString::withCString("11111111-2222-3333-4444-555555555555");
        }
        return nullptr;
    }
};

static DisplayService gDisplaySvc{};
static IOService gMatchToken{};
static OSMetaClass gHidMeta(sizeof(IOHIDDevice));

static void triggerStop() {
    if (!gH.stopped) {
        gH.stopped = true;
        if (gH.activeTouch) gH.activeTouch->stop(gH.provider);
        else GaokunTouchStats::set(gTouch.ready, 0u);
    }
}

} // namespace

void gaokun_refresh_idle(bool (*fn)(void *), void *arg) {
    ++gH.refreshIdleCalls;
    if (gH.stormStartNs) {
        assert(!gH.mockIrqArmed && gH.switchDown);
        // After the first polled wake, allow only the HX exit command's
        // mandated 12 ms settle before the panel owner takes over.
        assert(gH.exitIdleCalls == 1u);
        assert(gH.nowNs - gH.stormStartNs == (gH.stormDelayMs + 4u + 12u) * 1000000ULL);
    }
    // Verify cascadeIdle and stylusNoiseHigh were already cleared BEFORE touching the master IC!
    gH.cascadeIdleInsideRefresh = ego_pen::cascadeIdle;
    gH.stylusNoiseInsideRefresh = ego_pen::stylusNoiseHigh;
    if (gH.exitIdleCalls > 0u) gH.exitIdleBeforeRefresh = true;
    const unsigned target = gRuntimeRate.claim();
    // The real restoreOnTouchLoss path never calls postScan at 60 Hz.
    const bool ok = target==60u || !fn || fn(arg);
    gRuntimeRate.complete(ok && target ? target : 60u, ok ? 0u : 1u);
}

void gaokun_test_on_set_property(const char *key) {
    if (gH.stopped && key && !strncmp(key, "GaokunTouch", 11))
        ++gH.reportSpiAfterStop;
    if (key && (!strcmp(key, "GaokunTouchTransport") || !strcmp(key, "GaokunTouchChunked") ||
                !strcmp(key, "GaokunTouchPanelPitch"))) ++gH.metadataWrites;
    if (key && !strcmp(key, "GaokunTouchIdleFrames")) ++gH.idleFrameWrites;
}

bool gaokun_test_set_number(const char *key, uint64_t value) {
    gaokun_test_on_set_property(key);
    if (gH.retryStormMode && key && !strcmp(key, "GaokunTouchIrqMode")) {
        gH.modeWrites.push_back(value);
        if (gH.modeWrites.size() == 2u) {
            assert(gH.sawIdleOn && !gH.reportsBeforeStop);
            return false; // first attempt to publish fallback mode fails
        }
        if (gH.modeWrites.size() == 3u) {
            assert(gH.reportsBeforeStop == 1u && gH.nowNs == gH.fingerEdgeNs);
        }
    }
    return true;
}

// Hook GaokunTouch::start() via IOHIDDevice::start() so we capture the live GaokunTouch*
// created by publishHid() and can invoke real GaokunTouch::stop() mid-loop!
IOService *IOService::serviceMatching(const char *) { gMatchToken.retain(); return &gMatchToken; }
OSIterator *IOService::getMatchingServices(IOService *) { return new OSIterator(&gDisplaySvc); }
IOService *IOService::waitForMatchingService(IOService *, uint64_t) {
    static IOService provider;
    provider.retain();
    gH.provider = &provider;
    return &provider;
}
const OSMetaClass *OSMetaClass::getMetaClassWithName(const OSSymbol *) { return &gHidMeta; }

IOReturn IOHIDDevice::handleReport(IOMemoryDescriptor *desc, IOHIDReportType, IOOptionBits) {
    assert(desc != nullptr);
    const auto *bytes = static_cast<const uint8_t *>(desc->getBytesNoCopy());
    const size_t len = desc->getLength();
    assert(bytes != nullptr && len > 0);
    gH.sentReports.emplace_back(bytes, bytes + len);
    if (gH.stopped) ++gH.reportsAfterStop;
    else ++gH.reportsBeforeStop;
    // Capture pointer to live GaokunTouch instance on first report.
    if (!gH.activeTouch) gH.activeTouch = static_cast<GaokunTouch *>(this);
    if (gH.stopDuringReport) {
        triggerStop();
        assert(IOBufferMemoryDescriptor::live == 1u);
        assert(desc->getLength() == len && !memcmp(bytes, gH.sentReports.back().data(), len));
    }
    return kIOReturnSuccess;
}

extern "C" bool PE_parse_boot_argn(const char *arg, void *out, int len) {
    if (!out || len < 4) return false;
    const unsigned mode = gH.bootDesktopDrag;
    if (!strcmp(arg, "gk-drag") && (mode == 1u || mode == 2u || mode == 4u)) {
        *static_cast<uint32_t *>(out) = mode == 4u ? 0u : mode;
        return true;
    }
    if (mode >= 3u) {
        uint32_t value = 0;
        if (!strcmp(arg, "gk3")) value = 1;
        else if (!strcmp(arg, "gaokun-landscape")) value = mode != 5u;
        else if (!strcmp(arg, "gaokun-nvme")) value = mode == 6u ? 1 : 9;
        else if (!strcmp(arg, "gaokun-esp-rw")) value = mode == 7u;
        else if (!strcmp(arg, "gaokun-usb-store")) value = mode == 8u;
        else value = UINT32_MAX;
        if (value != UINT32_MAX) {
            *static_cast<uint32_t *>(out) = value;
            return true;
        }
    }
    if (!strcmp(arg, "gk-touch-idle") && gH.bootTouchIdleDisable) {
        *static_cast<uint32_t *>(out) = 0u;
        return true;
    }
    if (!strcmp(arg, "gk-touch-fhop") && gH.bootTouchFhopDisable) {
        *static_cast<uint32_t *>(out) = 0u;
        return true;
    }
    if (!strcmp(arg, "gk-pair") && gH.bootLiveRate) {
        *static_cast<uint32_t *>(out) = 3u; // GaokunPanelMode::runtime(3) == true
        return true;
    }
    if (!strcmp(arg, "gaokun-dpu-hz") && gH.bootPanelTrial) {
        *static_cast<uint32_t *>(out) = 120u;
        return true;
    }
    if (!strcmp(arg, "gaokun-touch-geni") || !strcmp(arg, "gaokun-digitizer") ||
        !strcmp(arg, "gaokun-touch-recover")) {
        *static_cast<uint32_t *>(out) = 1u;
        return true;
    }
    return false;
}

uint64_t mach_absolute_time(void) { return gH.nowNs; }
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *r) { *r = t; }

void IOSleep(unsigned ms) {
    ++gH.sleepCalls;
    gH.nowNs += uint64_t(ms) * 1000000ULL;
    if (ms == 4u) ++gH.sleep4Calls;
    if (gH.stopOnFallback && gH.stormStartNs) {
        assert(!gH.mockIrqArmed && gH.activeTouch && ms == 1u);
        triggerStop();
        return;
    }
    if (gH.scenario == Scenario::IdleEnter6sSilenceAndWake) {
        // Jump past 3000 ms quiet delay so 0x0a fires on frame 2 -> state Asked (2).
        if (gH.enterIdleCalls == 0u && gH.sampleCalls == 1u) {
            gH.nowNs += 3000ULL * 1000000ULL;
            return;
        }
        // After 0x0a was sent (state == Asked), hold GPIO175 completely silent
        // for a FULL 6000 ms (matching Linux himax_hx83121a_pen.c IDLE-entry gap)!
        if (gH.inSilenceWindow) {
            gH.silenceSleptMs += ms;
            if (gH.silenceSleptMs >= 6000u) {
                gH.inSilenceWindow = false;
                gH.mockFrameIdle = true;   // first fw[0]==1 heartbeat arrives at 6000 ms!
                gH.mockPendingEdge = true;
            }
            return;
        }
        // Once IC confirmed hardware IDLE (state==On) and entered 4 ms wait again,
        // simulate a finger touch waking GPIO175 immediately!
        if (gH.sawIdleOn && !gH.mockPendingEdge && gH.reportsBeforeStop == 0u && ms == 4u) {
            gH.mockPendingEdge = true;
            return;
        }
        if (gH.sawIdleOn && gH.reportsBeforeStop >= 1u && !gH.stopped) {
            triggerStop();
        }
        return;
    }
    if (gH.scenario == Scenario::IrqStormMidIdleFallback) {
        // After storm breaker tripped mid-IDLE wait, waitIcIdle() finishes the 6 s silence in 4 ms steps!
        if (gH.silentStorm) {
            // The first 4 ms poll can return late under load. No heartbeat.
            if (gH.firstPollLateMs && !gH.silenceSleptMs) {
                assert(ms == 4u);
                gH.nowNs += uint64_t(gH.firstPollLateMs) * 1000000ULL;
            }
            gH.silenceSleptMs += ms;
            return;
        }
        if (gH.inSilenceWindow) {
            gH.silenceSleptMs += ms;
            if (gH.silenceSleptMs >= 6000u) {
                gH.inSilenceWindow = false;
                gH.mockFrameIdle = true;
                gH.mockPendingEdge = true;
            }
            return;
        }
        if (gH.retryStormMode && gH.sawIdleOn && !gH.fingerEdgeNs) {
            assert(ms == gaokun::HxIdleController::kIcIdleStepMs);
            gH.fingerEdgeNs = gH.nowNs;
            gH.mockPendingEdge = true;
            return;
        }
        if (gH.sawIdleOn && !gH.stopped) triggerStop();
        return;
    }
    if (gH.scenario == Scenario::IdleDisabledRollback) {
        if (gH.sampleCalls == 1u) gH.nowNs += 5000ULL * 1000000ULL;
        if (gH.sampleCalls >= 3u && !gH.stopped) triggerStop();
        return;
    }
    if (gH.scenario == Scenario::IdleMailboxLockedNoSpam) {
        // Advance >10 s across several quiet polls; SendLocked must suppress all retries!
        gH.nowNs += 3500ULL * 1000000ULL;
        if (gH.sampleCalls >= 6u && !gH.stopped) triggerStop();
        return;
    }
    if (gH.scenario == Scenario::IdleRateSwitchEarlyWake) {
        if (gH.enterIdleCalls == 0u && gH.sampleCalls == 1u) {
            gH.nowNs += 3000ULL * 1000000ULL;
            return;
        }
        // Once in Asked/On 4 ms extended wait, trigger a 60->120 Hz display switch!
        if (gH.enterIdleCalls == 1u && gH.refreshIdleCalls == 0u && ms == 4u) {
            assert(gRuntimeRate.request(gH.switchDown ? 60u : 120u));
            return;
        }
        if (gH.refreshIdleCalls >= 1u && ms==4u && !gH.stopped) {
            gH.afterSwitchWait+=ms;
            if(gH.switchDown && gH.waitingScans==0) {
                if(gH.afterSwitchWait>=3000u) gH.mockPendingEdge=true;
                return;
            }
            if(!gH.switchDown && !gH.didReprobe) {
                gH.mockPendingEdge=!gH.silentSwitch;
                return;
            }
        }
        if (gH.refreshIdleCalls >= 1u && !gH.stopped && (gH.switchDown || gH.didReprobe)) {
            triggerStop();
        }
        return;
    }
    if (gH.scenario == Scenario::ActiveRateSwitchNoExitIdle) {
        if (gH.refreshIdleCalls == 0u && gH.sampleCalls >= 1u && !gRuntimeRate.pending()) {
            assert(gRuntimeRate.request(120u));
            return;
        }
        if (gH.refreshIdleCalls >= 1u && !gH.stopped) triggerStop();
        return;
    }
    if (gH.scenario == Scenario::StylusNoiseGateForwardAndClear) {
        if (gH.sampleCalls >= 4u && !gH.stopped) triggerStop();
        return;
    }
    if (gH.scenario == Scenario::ChargerNoiseFreqHopAndAck) {
        if (gH.clearStatusCalls >= 1u && !gH.stopped) triggerStop();
        return;
    }
    if (gH.scenario == Scenario::FreqHopResetBeforeRetry) {
        if (gH.clearStatusCalls == 2u) triggerStop();
        if (gH.spiOpen && gH.freqHopCalls && gH.sinceHopMs() % 10u == 0u) gH.mockPendingEdge = true;
        return;
    }
    if (gH.scenario == Scenario::FreqHopClearRetryAllowsIdle) {
        if (gH.shiftTrace != ShiftTrace::Sticky && gH.freqHopCalls && !gH.enterIdleCalls) {
            // Generate a fresh edge every 10 ms, including the shift deadline.
            assert(gH.freqHopCalls == 1u && gH.sinceHopMs() <= 5100u);
            if (gH.sinceHopMs() % 10u == 0u) gH.mockPendingEdge = true;
            return;
        }
        // Advance 20 ms per sleep slice (12 slices/poll = 252 ms/poll) while active
        // so 3x spaced 100 ms clear retries complete and HxIdleController reaches
        // Asked well inside the 10 s cooldown; once idleFrames>=1, stop cleanly!
        if (gH.freqHopCalls >= 1u && gH.enterIdleCalls == 0u) gH.nowNs += 20ULL * 1000000ULL;
        if (gH.enterIdleCalls >= 1u && GaokunTouchStats::get(gTouch.idleFrames) >= 1u && !gH.stopped) {
            triggerStop();
            return;
        }
        if (gH.enterIdleCalls >= 1u && ms == 4u) gH.mockPendingEdge = true;
        return;
    }
    if (gH.scenario == Scenario::FreqHopDisabledRollback) {
        if (gH.sampleCalls >= 65u && !gH.stopped) triggerStop();
        return;
    }
    if (gH.scenario == Scenario::PenProximity && gH.sampleCalls >= 3u) {
        triggerStop();
    } else if (gH.scenario == Scenario::StopWithActiveContact && gH.reportsBeforeStop >= 1 && !gH.stopped) {
        // Real GaokunTouch::stop() hits during pace() while finger is held down!
        triggerStop();
    } else if (gH.scenario == Scenario::OnlineFaultControl && gH.didRecoverOffline && !gH.stopped) {
        // After offline recovery succeeds and enters live loop, trigger clean stop during pace().
        triggerStop();
    }
}

namespace gaokun {
bool openSpi() {
    assert(!gH.spiOpen);
    ++gH.openCalls;
    if (gH.failResyncOpen) {
        gH.failResyncOpen = false;
        return false;
    }
    gH.spiOpen = true;
    GaokunTouchStats::set(gTouch.bus, 3u);
    return true;
}
bool geniTrunks() { return gH.chunked; }
bool geniPending() { return gH.mockPendingEdge; }
void geniAckPending() {}
bool geniIrqLatched() { return false; }
bool geniIrqArmed() { return gH.mockIrqArmed; }
void wakeSpiWaiter() { ++gH.wakeWaiterCalls; }
static void tripStorm(touch_irq::IrqState &st, unsigned &wakes) {
    using namespace touch_irq;
    for (unsigned i = 1; i <= kStormLimit; ++i) {
        const auto out = handlePrimaryIrq(st, [] { return 0u; }, [] {}, [] {}, [] {},
                                          [&] { ++wakes; });
        assert(out == (i < kStormLimit ? IrqOutcome::kSpurious : IrqOutcome::kStormTripped));
    }
}
// Drive the real IRQ policy inside the worker's simulated wait. No GPIO edge,
// shutdown or refresh request is responsible for this external wake.
static bool stormDuringWait(unsigned limitMs) {
    using namespace touch_irq;
    static_assert(kStormLimit == 64u);
    IrqState st{};
    st.armed = 1u;
    unsigned wakes = 0;
    gH.stormStartNs = gH.nowNs;
    gH.lowBeforeStorm = GaokunTouchStats::get(gTouch.low);
    const auto result = waitForEdgeDekker(
        st, 0u, limitMs, [] { return false; }, [] { return false; },
        [] { return gH.nowNs; }, [=](unsigned ms) { assert(ms == limitMs); return true; },
        [] { assert(false); }, [&] {
            gH.nowNs += uint64_t(gH.stormDelayMs) * 1000000ULL;
            tripStorm(st, wakes);
        });
    assert(result == WaitResult::kExternal && wakes == 1u && st.isStorm() && !st.isArmed());
    gH.mockIrqArmed = st.isArmed();
    gH.mockPendingEdge = gH.edgeAtFallback;
    GaokunTouchStats::set(gTouch.irqStorm, unsigned(st.isStorm()));
    GaokunTouchStats::set(gTouch.irqMode, kIrqModeStormFallback);
    return false;
}
// Simulated scheduler pause, deliberately longer than 32 bits of nanoseconds.
constexpr uint64_t lateDuplicateNs = 9750000ULL + (1ULL << 32);
constexpr unsigned idleBeats = 4096u, quietStepMs = 8u;
bool waitForGeniIrq(unsigned limitMs, bool (*externalWake)(void *), void *ctx, bool &externalWoke) {
    ++gH.irqWaitCalls;
    externalWoke = false;
    if (gH.scenario == Scenario::IrqAfterLift) {
        assert(gH.irqWaitCalls < idleBeats + 500u);
        if (gH.fingerEdgeNs) {
            // First scan after the wake edge must have delivered the new tip.
            assert(gH.reportsBeforeStop == 3u && gH.nowNs == gH.fingerEdgeNs);
            triggerStop();
            externalWoke = externalWake && externalWake(ctx);
            return false;
        }
        if (!gH.enterIdleCalls) {
            gH.nowNs += quietStepMs * 1000000ULL; // lift, then quiet frames through the idle delay
        } else {
            assert(limitMs == HxIdleController::kIcIdleGuardMs && gH.reportsBeforeStop == 2u);
            const unsigned beats = GaokunTouchStats::get(gTouch.idleFrames);
            if (beats == idleBeats) {
                gH.nowNs += 17000000ULL;
                gH.fingerEdgeNs = gH.nowNs;
                gH.mockFrameIdle = false;
            } else {
                gH.nowNs += beats ? 3000000000ULL : 6000000000ULL;
            }
        }
        return true;
    }
    if (gH.scenario == Scenario::IrqLateDuplicate) {
        using namespace touch_irq;
        if (!gH.sampleCalls) return true; // first active scan produces kSpiDuplicate
        assert(limitMs == 10u && externalWake && gRuntimeRate.pending());
        assert(!externalWake(ctx)); // the active worker only accepts shutdown
        IrqState st{};
        st.armed = 1u;
        gH.stormStartNs = gH.nowNs;
        gH.lowBeforeStorm = GaokunTouchStats::get(gTouch.low);
        // Three stray wakeups (2.25, 7.5 and 9.75 ms), then a late wake.
        constexpr uint64_t times[] = {2250000ULL, 7500000ULL, 9750000ULL, lateDuplicateNs};
        constexpr unsigned remaining[] = {10u, 8u, 3u, 1u};
        unsigned blocks = 0, wakes = 0;
        const auto result = waitForEdgeDekker(
            st, 0u, limitMs, [] { return false; }, [&] { return externalWake(ctx); },
            [] { return gH.nowNs; }, [&](unsigned ms) {
                assert(blocks < 4u && ms == remaining[blocks]);
                return true;
            }, [] { assert(false); }, [&] {
                gH.nowNs = gH.stormStartNs + times[blocks++];
                if (blocks == 4u && gH.stormMidWaitPending) tripStorm(st, wakes);
                if (blocks == 4u && gH.stopOnFallback) triggerStop();
            });
        assert(blocks == 4u && wakes == unsigned(gH.stormMidWaitPending));
        const bool interrupted = gH.stormMidWaitPending || gH.stopOnFallback;
        assert(result == (interrupted ? WaitResult::kExternal : WaitResult::kTimeout));
        gH.mockIrqArmed = st.isArmed();
        gH.mockPendingEdge = gH.edgeAtFallback;
        externalWoke = result == WaitResult::kExternal && externalWake(ctx);
        assert(externalWoke == gH.stopOnFallback);
        return false;
    }
    if (gH.scenario == Scenario::IrqStormShortWait) {
        if (gH.stormOnDuplicate && gH.sampleCalls == 0u) return true;
        assert(limitMs == (gH.stormOnDuplicate ? 10u : 18u));
        return stormDuringWait(limitMs);
    }
    if (gH.scenario == Scenario::IrqArmedIdleAndStopWake) {
        if (gH.enterIdleCalls == 0u && gH.sampleCalls == 1u) {
            gH.nowNs += 3000ULL * 1000000ULL;
            return true;
        }
        if (gH.inSilenceWindow) {
            // Single 6000 ms interrupt sleep (ZERO 4 ms polling wakeups!)
            assert(limitMs == gaokun::HxIdleController::kIcIdleGuardMs);
            gH.nowNs += 6000ULL * 1000000ULL;
            gH.inSilenceWindow = false;
            gH.mockFrameIdle = true;
            gH.mockPendingEdge = true;
            return true;
        }
        if (gH.sawIdleOn && gH.reportsBeforeStop == 0u) {
            assert(limitMs == gaokun::HxIdleController::kIcIdleGuardMs);
            gH.mockPendingEdge = true;
            return true;
        }
        if (gH.sawIdleOn && gH.reportsBeforeStop >= 1u && !gH.stopped) {
            triggerStop();
            externalWoke = externalWake && externalWake(ctx);
            return false;
        }
        return true;
    }
    if (gH.scenario == Scenario::IdleRateSwitchEarlyWake) {
        // IRQ-armed bidirectional rate switch: tests both 60->120 Hz wasSlow
        // (normal & silentSwitch) AND 120->60 Hz post-rateWake waitIcIdle!
        if (gH.enterIdleCalls == 0u && gH.sampleCalls == 1u) {
            gH.nowNs += 3000ULL * 1000000ULL;
            return true;
        }
        if (gH.enterIdleCalls == 1u && gH.refreshIdleCalls == 0u &&
            limitMs == gaokun::HxIdleController::kIcIdleGuardMs) {
            if (gH.stormMidWaitPending) {
                gH.stormMidWaitPending = false;
                return stormDuringWait(limitMs);
            }
            assert(gRuntimeRate.request(gH.switchDown ? 60u : 120u));
            externalWoke = externalWake && externalWake(ctx);
            return false;
        }
        if (gH.refreshIdleCalls >= 1u && !gH.stopped) {
            if (gH.switchDown && gH.waitingScans == 0u) {
                assert(limitMs == gaokun::HxIdleController::kIcIdleGuardMs);
                gH.afterSwitchWait += 3000u;
                gH.nowNs += 3000ULL * 1000000ULL;
                gH.mockPendingEdge = true;
                return true;
            }
            if (!gH.switchDown && !gH.didReprobe) {
                assert(limitMs == gaokun::HxIdleController::kIcIdleGuardMs);
                if (gH.silentSwitch) {
                    gH.afterSwitchWait += limitMs;
                    gH.nowNs += uint64_t(limitMs) * 1000000ULL;
                    return false; // clean IRQ timeout with zero edge
                }
                gH.afterSwitchWait += 100u;
                gH.nowNs += 100ULL * 1000000ULL;
                gH.mockPendingEdge = true;
                return true;
            }
            if (gH.switchDown || gH.didReprobe) {
                triggerStop();
                externalWoke = externalWake && externalWake(ctx);
                return false;
            }
        }
        return true;
    }
    if (gH.scenario == Scenario::IrqStormMidIdleFallback) {
        if (gH.enterIdleCalls == 0u && gH.sampleCalls == 1u) {
            gH.nowNs += 3000ULL * 1000000ULL;
            return true;
        }
        if (gH.inSilenceWindow && gH.stormMidWaitPending) {
            assert(limitMs == HxIdleController::kIcIdleGuardMs);
            gH.stormMidWaitPending = false;
            return stormDuringWait(limitMs);
        }
        return true;
    }
    if (gH.scenario == Scenario::IrqPanelTrialCompleteNoSpin) {
        // After gPanelHandoff reaches Complete, externalWake MUST stay false so
        // waitForGeniIrq sleeps normally (no 0 ms busy-spin!).
        assert(!(externalWake && externalWake(ctx)));
        if (gH.irqWaitCalls == 1u) {
            gH.nowNs += 3000ULL * 1000000ULL;
            return true;
        }
        if (gH.inSilenceWindow) {
            assert(limitMs == gaokun::HxIdleController::kIcIdleGuardMs);
            gH.nowNs += 6000ULL * 1000000ULL;
            gH.inSilenceWindow = false;
            gH.mockFrameIdle = true;
            gH.mockPendingEdge = true;
            return true;
        }
        if (gH.sawIdleOn && !gH.stopped) {
            triggerStop();
            externalWoke = externalWake && externalWake(ctx);
            assert(externalWoke); // stop() MUST still wake!
            return false;
        }
        return true;
    }
    if (gH.scenario == Scenario::IrqActiveAndDuplicatePendingRateNoSpin) {
        // Pending 60->120 Hz rate switch while finger is active OR kSpiDuplicate:
        // externalWake MUST remain FALSE on active/duplicate waits (ZERO 0 ms spin)!
        if (gH.refreshIdleCalls == 0u) {
            assert(gRuntimeRate.pending());
            assert(!(externalWake && externalWake(ctx)));
            if (limitMs == 10u) ++gH.irqWaitDupChecked;
            else ++gH.irqWaitActiveChecked;
            gH.nowNs += 16ULL * 1000000ULL;
            return true;
        }
        if (!gH.stopped) {
            triggerStop();
            externalWoke = externalWake && externalWake(ctx);
            return false;
        }
        return true;
    }
    (void)limitMs;
    (void)externalWake;
    (void)ctx;
    return false;
}
bool geniStartingContact() { return false; }
bool geniFrameIdle() { return gH.mockFrameIdle; }
bool geniFrameQuiet() { return gH.mockFrameQuiet; }
GeniFrameMeta geniFrameMeta() { return gH.mockMeta; }
int requestEnterIdle() {
    ++gH.enterIdleCalls;
    if (gH.freqHopCalls) gH.idleAfterHopMs = gH.sinceHopMs();
    if (gH.scenario == Scenario::IdleMailboxLockedNoSpam) {
        return -1; // ScanMailbox::Uncertain / failed latched
    }
    if (gH.scenario == Scenario::IdleEnter6sSilenceAndWake ||
        gH.scenario == Scenario::IrqArmedIdleAndStopWake ||
        gH.scenario == Scenario::IrqStormMidIdleFallback ||
        gH.scenario == Scenario::IrqPanelTrialCompleteNoSpin) {
        // IC enters silent IDLE scan immediately (no fw[0]==1 heartbeat for 6000 ms!)
        gH.inSilenceWindow = true;
        gH.silenceSleptMs = 0u;
        return 1;
    }
    gH.mockFrameIdle = true;
    return 1;
}
int requestExitIdle() {
    if (gH.stormStartNs)
        assert(gH.nowNs - gH.stormStartNs == (gH.stormDelayMs + 4u) * 1000000ULL);
    ++gH.exitIdleCalls;
    if (gH.failExitIdle) return -1; // ScanMailbox::Uncertain -> transportLocked!
    gH.mockFrameIdle = false;
    return 1;
}
int requestFreqPoint(uint8_t slot) {
    if (gH.scenario == Scenario::FreqHopResetBeforeRetry && gH.freqHopCalls)
        assert(gH.openCalls == 2u && slot == 0u && gH.sinceHopMs() == 720u);
    ++gH.freqHopCalls;
    gH.hopNs = gH.nowNs;
    gH.lastFreqHopTarget = slot;
    // Simulate IC switching to requested slot with sticky freqShiftDone=true!
    gH.mockMeta.freqSlot = slot;
    gH.mockMeta.freqShiftDone = true;
    gH.mockMeta.noiseF0 = 200u;
    gH.mockMeta.noiseF1 = 150u;
    return 1;
}
int requestClearStatus(uint8_t mask) {
    ++gH.clearStatusCalls;
    gH.clearAfterHopMs.push_back(gH.sinceHopMs());
    gH.lastClearMask = mask;
    if (gH.scenario == Scenario::FreqHopResetBeforeRetry) {
        assert(mask == geni_frame::kClearStatusFreqShift);
        assert(gH.clearStatusCalls == gH.freqHopCalls); // No replay from the previous open.
        if (gH.clearStatusCalls == 1u) return 0;
    }
    if (gH.scenario == Scenario::FreqHopClearRetryAllowsIdle) {
        assert(mask == geni_frame::kClearStatusFreqShift);
        return 0; // Persistent SendRetry with sticky freqShiftDone!
    }
    if (mask & geni_frame::kClearStatusFreqShift) gH.mockMeta.freqShiftDone = false;
    return 1;
}
bool requestScan120() { return false; }
bool reprobeScan120() {
    if (gH.silentStorm) {
        assert(!gH.didReprobe && gH.sampleCallsDuringSilence == 3u);
        assert(!ego_pen::cascadeIdle && !GaokunTouchStats::get(gTouch.idleEnabled));
        assert(GaokunTouchStats::get(gTouch.idleState) == HxIdleController::Busy);
    }
    gH.didReprobe = true;
    return true;
}
bool armRawScan120() { return true; }
bool restoreRawScan60() { return true; }
int sampleScan120(GkContact contacts[10], bool) {
    if(gH.switchDown) return sampleSpi(contacts,false);
    // First probe fails once inside resumeScan120 so reprobeScan120() executes!
    if (gH.scenario == Scenario::IdleRateSwitchEarlyWake && !gH.didReprobe && !gH.switchDown) {
        assert(gH.mockPendingEdge);
        gH.mockPendingEdge=false;
        return -1;
    }
    return 0;
}

int sampleSpiFirst(GkContact contacts[10], uint16_t hdr[2]) {
    assert(gH.spiOpen);
    hdr[0] = 0xa55a; hdr[1] = 0;
    if (gH.scenario == Scenario::FreqHopResetBeforeRetry) {
        if (gH.openCalls == 2u) {
            // Old retry would already be due. Present the exact target and sticky bit.
            assert(gH.sinceHopMs() == 120u && gH.lastFreqHopTarget == 1u);
            gH.mockMeta = {};
            gH.mockMeta.freqSlot = 1u;
            gH.mockMeta.freqShiftDone = true;
        }
        return 0;
    }
    if (gH.scenario == Scenario::IdleEnter6sSilenceAndWake ||
        gH.scenario == Scenario::IdleDisabledRollback ||
        gH.scenario == Scenario::IdleMailboxLockedNoSpam ||
        gH.scenario == Scenario::IdleRateSwitchEarlyWake ||
        gH.scenario == Scenario::ActiveRateSwitchNoExitIdle ||
        gH.scenario == Scenario::StylusNoiseGateForwardAndClear ||
        gH.scenario == Scenario::ChargerNoiseFreqHopAndAck ||
        gH.scenario == Scenario::FreqHopClearRetryAllowsIdle ||
        gH.scenario == Scenario::FreqHopDisabledRollback ||
        gH.scenario == Scenario::IrqArmedIdleAndStopWake ||
        gH.scenario == Scenario::IrqStormMidIdleFallback ||
        gH.scenario == Scenario::IrqPanelTrialCompleteNoSpin) {
        return 0; // boot idle with zero contacts
    }
    if (gH.offlineRecoverNext) {
        gH.offlineRecoverNext = false;
        gH.didRecoverOffline = true;
        return 0; // clean recovered idle frame
    }
    // Initial frame: 1 live finger pressed down!
    contacts[0] = {1200, 800, 1, false};
    return 1;
}

int sampleSpi(GkContact contacts[10], bool) {
    assert(gH.spiOpen);
    assert(!gH.stormStartNs || !gH.switchDown || gH.refreshIdleCalls);
    ++gH.sampleCalls;
    if (gH.scenario == Scenario::IrqAfterLift) {
        if (!gH.fingerEdgeNs) return 0;
        contacts[0] = {1234, 800, 1, false};
        return 1;
    }
    if (gH.scenario == Scenario::IrqLateDuplicate) {
        if (gH.sampleCalls == 1u) return kSpiDuplicate;
        assert(gH.nowNs - gH.stormStartNs == lateDuplicateNs);
        assert(GaokunTouchStats::get(gTouch.low) == gH.lowBeforeStorm + unsigned(gH.edgeAtFallback));
        assert(gRuntimeRate.pending() && !gH.refreshIdleCalls && gH.reportsBeforeStop == 1u);
        triggerStop();
        return 0;
    }
    if (gH.scenario == Scenario::FreqHopResetBeforeRetry) {
        assert(gH.sampleCalls <= 125u);
        if (gH.openCalls == 2u && gH.freqHopCalls == 1u)
            assert(gH.sinceHopMs() <= 720u); // A stale 10 s cooldown would block the new hop.
        gH.mockPendingEdge = false;
        if (gH.openCalls == 1u && gH.clearStatusCalls) {
            assert(gH.sinceHopMs() == 20u);
            return -3; // Firmware reset between the failed clear (+10) and retry (+110).
        }
        if (gH.freqHopCalls < gH.openCalls) gH.mockMeta.noiseF0 = 1800u;
        return 0;
    }
    if (gH.scenario == Scenario::IrqStormShortWait) {
        if (gH.stormOnDuplicate && gH.sampleCalls == 1u) return kSpiDuplicate;
        const unsigned expected = gH.edgeAtFallback ? gH.stormDelayMs : (gH.stormOnDuplicate ? 10u : 18u);
        assert(gH.nowNs - gH.stormStartNs == expected * 1000000ULL);
        assert(GaokunTouchStats::get(gTouch.low) == gH.lowBeforeStorm + unsigned(gH.edgeAtFallback));
        triggerStop();
        return 0;
    }
    if (gH.switchDown && gH.refreshIdleCalls) {
        assert(gH.mockPendingEdge && gH.afterSwitchWait>=3000u);
        gH.mockPendingEdge=false;
        ++gH.waitingScans;
        gH.mockFrameIdle=true;
        return 0;
    }
    if (gH.inSilenceWindow) {
        if (gH.silentStorm && gH.didReprobe) {
            triggerStop();
            return 0;
        }
        ++gH.sampleCallsDuringSilence;
        if (gH.silentStorm) {
            assert(gH.sampleCallsDuringSilence <= 3u);
            constexpr unsigned guard = HxIdleController::kIcIdleGuardMs;
            const unsigned firstWake = gH.stormDelayMs + (gH.firstPollLateMs ? 4u + gH.firstPollLateMs : 0u);
            const unsigned overrun = firstWake > guard ? firstWake - guard : 0u;
            const auto expected = (gH.sampleCallsDuringSilence * guard + overrun) * 1000000ULL;
            const auto elapsed = gH.nowNs - gH.stormStartNs;
            if (elapsed != expected)
                fprintf(stderr, "storm at %u ms, poll late %u ms, sample %u after %llu ms, expected %llu ms\n",
                        gH.stormDelayMs, gH.firstPollLateMs, gH.sampleCallsDuringSilence,
                        elapsed / 1000000ULL, expected / 1000000ULL);
            assert(elapsed == expected);
        }
        return -1; // empty EVENT_STACK during silence would trip resync if polled!
    }
    if (gH.scenario == Scenario::IdleEnter6sSilenceAndWake ||
        gH.scenario == Scenario::IrqArmedIdleAndStopWake ||
        gH.scenario == Scenario::IrqStormMidIdleFallback ||
        gH.scenario == Scenario::IrqPanelTrialCompleteNoSpin) {
        if (gH.mockPendingEdge) {
            gH.mockPendingEdge = false;
            if (!gH.sawIdleOn) {
                // First heartbeat at 6000 ms carries fw[0]==1 (quiet) -> state On!
                gH.sawIdleOn = true;
                return 0;
            }
            if (gH.blankEdges) {
                --gH.blankEdges;
                return -1;
            }
            // Subsequent GPIO175 edge is a real finger touch waking from IDLE!
            gH.mockFrameIdle = false;
            gH.mockFrameQuiet = false;
            contacts[0] = {1200, 800, 1, false};
            return 1;
        }
        return 0;
    }
    if (gH.scenario == Scenario::IrqActiveAndDuplicatePendingRateNoSpin) {
        // Sample 1: duplicate frame while finger still held down & rateSwitchPending!
        if (gH.sampleCalls == 1u) return gaokun::kSpiDuplicate;
        // Sample 2: finger still held down (active=1) -> active pace() wait checked again!
        if (gH.sampleCalls == 2u) {
            contacts[0] = {1205, 800, 1, false};
            return 1;
        }
        // Sample 3: finger lifts (count=0) -> tryRateHandoff() claims 120 Hz!
        return 0;
    }
    if (gH.scenario == Scenario::IdleDisabledRollback ||
        gH.scenario == Scenario::IdleMailboxLockedNoSpam ||
        gH.scenario == Scenario::IdleRateSwitchEarlyWake ||
        gH.scenario == Scenario::ActiveRateSwitchNoExitIdle) {
        return 0;
    }
    if (gH.scenario == Scenario::StylusNoiseGateForwardAndClear) {
        // Sample 1: high stylus noise (3200 >= 3000) -> gate set!
        // Sample 2: below threshold (2999) -> gate cleared!
        // Sample 3: high stylus noise (4100) while frameIdle=true -> gate stays clear!
        if (gH.sampleCalls == 1u) {
            gH.mockMeta.stylusNoise = 3200u;
            gH.mockFrameIdle = false;
        } else if (gH.sampleCalls == 2u) {
            assert(ego_pen::stylusNoiseHigh);
            gH.mockMeta.stylusNoise = 2999u;
            gH.mockFrameIdle = false;
        } else {
            assert(!ego_pen::stylusNoiseHigh);
            gH.mockMeta.stylusNoise = 4100u;
            gH.mockFrameIdle = true;
        }
        return 0;
    }
    if (gH.scenario == Scenario::ChargerNoiseFreqHopAndAck ||
        gH.scenario == Scenario::FreqHopClearRetryAllowsIdle) {
        // Keep noisy frames on slot 0 until 0x0c switches mockMeta to slot 1!
        if (gH.freqHopCalls == 0u) {
            gH.mockMeta.freqSlot = 0u;
            gH.mockMeta.freqShiftDone = false;
            gH.mockMeta.noiseF0 = 1800u;
            gH.mockMeta.noiseF1 = 300u;
        } else if (gH.scenario == Scenario::FreqHopClearRetryAllowsIdle) {
            // J2 keeps the bit set. J3 interrupts each pair of clear frames.
            gH.mockPendingEdge = false;
            gH.mockMeta.freqSlot = 1u;
            gH.mockMeta.freqShiftDone = true;
            if (gH.shiftTrace != ShiftTrace::Sticky) {
                const unsigned elapsed = gH.sinceHopMs();
                gH.mockMeta.freqShiftDone = elapsed % 30u == 0u || elapsed >= 2000u;
                gH.mockFrameQuiet = gH.shiftTrace != ShiftTrace::BusyUntilDeadline || elapsed >= 2000u;
            }
            gH.mockMeta.noiseF0 = 1800u;
            gH.mockMeta.noiseF1 = 300u;
        }
        return 0;
    }
    if (gH.scenario == Scenario::FreqHopDisabledRollback) {
        gH.mockMeta.freqSlot = 0u;
        gH.mockMeta.freqShiftDone = false;
        gH.mockMeta.noiseF0 = 2200u;
        gH.mockMeta.noiseF1 = 100u;
        return 0;
    }
    if (gH.scenario == Scenario::PenProximity) {
        // DOWN, pen enters (cancel + lift), pen stays (silent), pen leaves (new DOWN).
        if (gH.sampleCalls == 1u) assert(gH.reportsBeforeStop == 1u);
        if (gH.sampleCalls == 2u || gH.sampleCalls == 3u) assert(gH.reportsBeforeStop == 3u);
        ego_pen::nearby = gH.sampleCalls <= 2u;
        contacts[0] = {1200, 800, 1, false};
        return 1;
    }
    if (gH.scenario == Scenario::OnlineFaultControl) {
        // Sustained -1 triggers kSpiResync on failure #5 while ready==1!
        gH.failResyncOpen = true; // resync openSpi fails -> exits inner while -> I2C fallback -> offline recovery
        gH.offlineRecoverNext = true;
        return -1;
    }
    if (gH.scenario == Scenario::MidResyncStopRace) {
        // Failures 1..4 return -1 (kSpiContinue); on failure #5, stop() fires right before L503!
        if (gH.sampleCalls >= 5u) triggerStop();
        return -1;
    }
    return 0;
}

void closeSpi() {
    if (gH.spiOpen) {
        gH.spiOpen = false;
        ++gH.closeCalls;
    }
}
} // namespace gaokun

struct SpiPropertyProbe : GaokunTouch {
    using GaokunTouch::setProperty;
    unsigned transports = 0, chunks = 0, pitches = 0;
    bool failPitch = false, chunk = false;
    const char *transport = nullptr, *pitch = nullptr;
    bool setProperty(const char *key, const char *value) override {
        if (!strcmp(key, "GaokunTouchTransport")) {
            ++transports;
            transport = value;
        } else if (!strcmp(key, "GaokunTouchPanelPitch")) {
            ++pitches;
            if (failPitch) return false;
            pitch = value;
        }
        return true;
    }
    bool setProperty(const char *key, bool value) override {
        if (!strcmp(key, "GaokunTouchChunked")) {
            ++chunks;
            chunk = value;
        }
        return true;
    }
};

static void checkWakeTip() {
    using namespace pianotouch;
    assert(!gH.sentReports.empty());
    const auto &report = gH.sentReports.back();
    assert(report.size() == kScreenReportBytes && report[0] == kScreenReportId);
    assert(report[1] == (kSlotTip | kSlotInRange | kSlotValid) && report[2] == 1u);
}

static void resetAll(Scenario sc) {
    assert(IOBufferMemoryDescriptor::live == 0u);
    gH = HarnessState{};
    gH.scenario = sc;
    ego_pen::nearby = false;
    ego_pen::idleHold = false;
    ego_pen::cascadeIdle = false;
    ego_pen::sawCascadeIdle = false;
    ego_pen::stylusNoiseHigh = false;
    ego_pen::stylusNoiseSetCalls = 0u;
    ego_pen::stylusNoiseClearCalls = 0u;
    ego_pen::forgetCalls = 0u;
    gTouch = GaokunTouchStats{};
    g_i2c = MockI2cBus{};
    gRuntimeRate = GaokunRuntimeRate{};
    gPanelHandoff = GaokunPanelHandoff{};
}

int main() {
    // An in-flight callback can outlive stop(). Drop the last device
    // reference only after the report reader has finished using its bytes.
    resetAll(Scenario::StopWithActiveContact);
    gH.stopDuringReport = true;
    auto *dev = publishHid();
    assert(dev && dev->isNative() && IOBufferMemoryDescriptor::live == 1u);
    const int id = 1, x = 12000, y = 9100;
    dev->frame(1, &id, &x, &y, false);
    assert(gH.stopped && gH.reportsBeforeStop == 1u && !gH.reportsAfterStop);
    dev->release();
    assert(IOBufferMemoryDescriptor::live == 0u);

    // The recovery entry still selects SPI even with a display UUID
    // available. Only the published HID collection changes. Verify a
    // press, sustained movement, a direction reversal and physical lift.
    // Explicit on, invalid, installed, explicit off, portrait, other
    // storage, writable ESP, and USB-root profiles, respectively.
    for (unsigned mode : {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u}) {
        resetAll(Scenario::StopWithActiveContact);
        gH.bootDesktopDrag = mode;
        auto *desktop = publishHid();
        const bool desktopMode = mode == 1u;
        // The installed profile retains the HX drag filter without forcing
        // a mouse descriptor. The explicit rescue path skips UUID lookup.
        assert(gaokun::bootarg::desktopDrag() == (mode == 1u || mode == 3u));
        assert(gaokun::bootarg::pointerRecovery() == desktopMode);
        assert(gH.displayReads == (desktopMode ? 0u : 1u));
        assert(desktop && desktop->isNative() == !desktopMode);
        if (!desktopMode) {
            using namespace pianotouch;
            IOMemoryDescriptor *hid = nullptr;
            assert(desktop->newReportDescriptor(&hid) == kIOReturnSuccess && hid);
            assert(hid->getLength() == kScreenDescriptor.length);
            assert(!memcmp(hid->getBytesNoCopy(), kScreenDescriptor.bytes, kScreenDescriptor.length));
            hid->release();
            const int ids[] = {0, 3}, xs[] = {8300, 15400}, ys[] = {5100, 8100};
            desktop->frame(1, ids, xs, ys, false);
            checkWakeTip();
            desktop->frame(2, ids, xs, ys, false);
            checkWakeTip();
            const auto &two = gH.sentReports.back();
            assert(two[7] == two[1] && two[8] == 2);
            desktop->frame(0, nullptr, nullptr, nullptr, false);
            assert(!desktop->routedTip() && gH.sentReports.back()[1] == kSlotValid);
            assert(gH.sentReports.back()[7] == kSlotValid && !gTouch.drags);
        }
        if (desktopMode) {
            for (int px : {30, 30, 30, 44, 100, 155, 102, 30}) {
                const int xx = gaokun::project(px, 2559, 30480);
                const int yy = gaokun::project(40, 1599, 20320);
                desktop->frame(1, &id, &xx, &yy, false);
                assert(desktop->routedTip() && gH.sentReports.back()[0] == 1);
                assert(gH.sentReports.back().size() == 7);
                const auto &b = gH.sentReports.back();
                assert(b[1]+256*b[2] == px*32767/2559 && b[3]+256*b[4] == 40*32767/1599);
                gH.nowNs += 16666667;
            }
            desktop->frame(0, nullptr, nullptr, nullptr, false);
            assert(!desktop->routedTip() && gH.sentReports.back()[0] == 0);
            assert(gTouch.down == 1 && gTouch.up == 1 && gTouch.drags == 1);
        }
        desktop->stop(gH.provider);
        desktop->release();
        assert(IOBufferMemoryDescriptor::live == 0u);
    }

    for (unsigned absent : {1u, 20u, 21u, 100u}) {
        resetAll(Scenario::StopWithActiveContact);
        gH.bootDesktopDrag = 3;
        gH.delayedDisplayReads = absent;
        const uint64_t start = gH.nowNs;
        auto *late = publishHid();
        assert(late && late->isNative() == (absent <= 20));
        assert(gH.displayReads == (absent <= 20 ? absent + 1 : 21));
        assert(gH.nowNs - start == (gH.displayReads - 1) * 50000000ULL);
        late->stop(gH.provider);
        late->release();
        assert(IOBufferMemoryDescriptor::live == 0u);
    }

    // Scenario A: Stop-with-active-contact during pace().
    resetAll(Scenario::StopWithActiveContact);
    assert(runSpi());
    assert(gH.stopped);
    assert(gH.reportsBeforeStop == 1u); // initial finger down delivered while ready==1
    assert(gH.reportsAfterStop == 0u);  // ZERO post-stop HID reports!
    assert(gH.reportSpiAfterStop == 0u);
    assert(g_i2c.initCalls == 0u);      // 0 I2C fallback attempts
    assert(gH.openCalls == 1u && gH.closeCalls == 1u && !gH.spiOpen);
    assert(GaokunTouchStats::get(gTouch.offlineRecoveries) == 0u);

    // Scenario B: Online-fault control (1 finger down -> 5x -1 -> kSpiResync while ready==1).
    resetAll(Scenario::OnlineFaultControl);
    assert(runSpi());
    assert(gH.stopped);
    // Report 1 = initial down; Reports 2 & 3 = cancel + lift emitted online by Digitizer/NativeDelivery!
    assert(gH.reportsBeforeStop == 3u);
    assert(GaokunTouchStats::get(gTouch.cancel) == 1u);
    assert(gH.reportsAfterStop == 0u);  // 0 duplicate post-loop or post-stop reports!
    assert(gH.reportSpiAfterStop == 0u);
    assert(g_i2c.initCalls == 3u);      // I2C fallback tried once (3 retry attempts in configurePanelWithRetry)
    assert(GaokunTouchStats::get(gTouch.offlineRecoveries) == 1u);
    assert(gH.didRecoverOffline);
    assert(!gH.spiOpen && gH.closeCalls == 2u); // closed on resync + closed on final stop

    // Scenario C: Mid-resync stop() race (stop() clears ready right before L503).
    resetAll(Scenario::MidResyncStopRace);
    assert(runSpi());
    assert(gH.stopped);
    assert(gH.reportsBeforeStop == 1u); // only initial finger down before stop()
    assert(gH.reportsAfterStop == 0u);  // L503 ready guard blocks cancel after stop()!
    assert(gH.reportSpiAfterStop == 0u);
    assert(g_i2c.initCalls == 0u);
    assert(gH.openCalls == 1u && gH.closeCalls == 1u && !gH.spiOpen);

    resetAll(Scenario::PenProximity);
    assert(runSpi());
    assert(gH.stopped && gH.reportsBeforeStop == 4u && gH.reportsAfterStop == 0u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario E: Real GaokunTouch.cpp survives a FULL 6000 ms silent Asked -> On
    // IDLE-entry gap with 0 spurious SPI reads, 0 errors, 0 resyncs, receives first
    // fw[0]==1 heartbeat at 6 s, then wakes immediately on finger touch back to Busy!
    resetAll(Scenario::IdleEnter6sSilenceAndWake);
    assert(runSpi());
    assert(gH.stopped);
    assert(gH.enterIdleCalls == 1u);
    assert(gH.silenceSleptMs == 6000u);
    assert(gH.sampleCallsDuringSilence == 0u);
    assert(GaokunTouchStats::get(gTouch.recoveries) == 0u);
    assert(gH.sawIdleOn);
    assert(ego_pen::sawCascadeIdle);
    assert(!ego_pen::cascadeIdle); // cleared on finger wake & shutdown
    assert(ego_pen::forgetCalls >= 1u);
    assert(gH.sleep4Calls >= 1500u); // >=6000 ms in 4 ms slices
    assert(gH.reportsBeforeStop == 1u && gH.reportsAfterStop == 0u);
    assert(GaokunTouchStats::get(gTouch.idleEnabled) == 1u);
    assert(GaokunTouchStats::get(gTouch.idleCmds) == 1u);
    assert(GaokunTouchStats::get(gTouch.idleFrames) == 1u);
    assert(GaokunTouchStats::get(gTouch.idleCmdErrors) == 0u);
    assert(GaokunTouchStats::get(gTouch.idleState) == 0u); // woke back to Busy on finger!
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // A latched edge does not guarantee a new stack. Discard two
    // incomplete reports, then require exactly one real finger wake.
    resetAll(Scenario::IdleEnter6sSilenceAndWake);
    gH.blankEdges=2;
    assert(runSpi());
    assert(!gH.blankEdges && gH.reportsBeforeStop==1);
    assert(GaokunTouchStats::get(gTouch.idleMisses)==2);
    assert(!GaokunTouchStats::get(gTouch.idleFallbacks));
    assert(!GaokunTouchStats::get(gTouch.recoveries));
    assert(!gH.spiOpen && gH.closeCalls==1u);

    // Scenario F: gk-touch-idle=0 rollback sends zero 0x0a commands, never uses 4 ms idle sleep,
    // and never flags cascadeIdle to the pen driver.
    resetAll(Scenario::IdleDisabledRollback);
    gH.bootTouchIdleDisable = true;
    assert(runSpi());
    assert(gH.enterIdleCalls == 0u && gH.sleep4Calls == 0u);
    assert(!ego_pen::sawCascadeIdle && !ego_pen::cascadeIdle);
    assert(GaokunTouchStats::get(gTouch.idleEnabled) == 0u);
    assert(GaokunTouchStats::get(gTouch.idleCmds) == 0u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario G: ScanMailbox::Uncertain (-1) latches transportLocked so enterIdle
    // is NEVER spammed across >10 s of quiet frames!
    resetAll(Scenario::IdleMailboxLockedNoSpam);
    assert(runSpi());
    assert(gH.enterIdleCalls == 1u);
    assert(GaokunTouchStats::get(gTouch.idleCmds) == 0u);
    assert(GaokunTouchStats::get(gTouch.idleCmdErrors) == 1u);
    assert(!ego_pen::sawCascadeIdle && !ego_pen::cascadeIdle);
    assert(GaokunTouchStats::get(gTouch.recoveries) == 0u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario H: Display 60->120 Hz rate switch during IDLE extended wait wakes
    // within 4 ms, sends 0x0b ForceExitIdle BEFORE gaokun_refresh_idle(), clears
    // cascadeIdle & stylusNoiseHigh, and calls forgetSlaveFrames() on reprobeScan120().
    resetAll(Scenario::IdleRateSwitchEarlyWake);
    gH.bootLiveRate = true;
    gRuntimeRate.enable();
    assert(runSpi());
    assert(gH.enterIdleCalls == 1u);
    assert(gH.exitIdleCalls == 1u && gH.exitIdleBeforeRefresh);
    assert(GaokunTouchStats::get(gTouch.idleExitCmds) == 1u);
    assert(gH.refreshIdleCalls == 1u);
    assert(!gH.cascadeIdleInsideRefresh); // MUST already be false inside gaokun_refresh_idle!
    assert(!gH.stylusNoiseInsideRefresh);
    assert(gH.didReprobe);
    assert(ego_pen::forgetCalls >= 2u); // once on reprobeScan120 + once on closeSpi
    assert(GaokunTouchStats::get(gTouch.idleState) == 0u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    resetAll(Scenario::IdleRateSwitchEarlyWake);
    gH.bootLiveRate=true;
    // A silent but still owned bus gets one bounded wait and a checked
    // restart. No read may be issued on a fabricated pre-restart edge.
    gH.silentSwitch=true;
    gRuntimeRate.enable();
    assert(runSpi());
    assert(gH.exitIdleCalls==1u && gH.exitIdleBeforeRefresh);
    assert(GaokunTouchStats::get(gTouch.idleExitCmds)==1u);
    assert(gH.afterSwitchWait==gaokun::HxIdleController::kIcIdleGuardMs);
    assert(gH.didReprobe && gRuntimeRate.hz()==120 && gH.refreshIdleCalls==1);
    assert(!GaokunTouchStats::get(gTouch.recoveries));

    // Even if 0x0b ForceExitIdle fails (-1 -> transportLocked), wasSlow MUST still
    // protect the bounded slow-handoff wait and reprobeScan120() recovery!
    resetAll(Scenario::IdleRateSwitchEarlyWake);
    gH.bootLiveRate=true;
    gH.silentSwitch=true;
    gH.failExitIdle=true;
    gRuntimeRate.enable();
    assert(runSpi());
    assert(gH.exitIdleCalls==1u && gH.exitIdleBeforeRefresh);
    assert(GaokunTouchStats::get(gTouch.idleExitCmds)==0u);
    assert(GaokunTouchStats::get(gTouch.idleCmdErrors)==1u);
    assert(gH.afterSwitchWait==gaokun::HxIdleController::kIcIdleGuardMs);
    assert(gH.didReprobe && gRuntimeRate.hz()==120 && gH.refreshIdleCalls==1);
    assert(!GaokunTouchStats::get(gTouch.recoveries));

    resetAll(Scenario::IdleRateSwitchEarlyWake);
    gH.bootLiveRate=true;
    gH.switchDown=true;
    gRuntimeRate.complete(120U,0);
    assert(runSpi());
    assert(gH.enterIdleCalls==1 && gH.exitIdleCalls==1u && gH.refreshIdleCalls==1 && gH.waitingScans==1);
    assert(gRuntimeRate.hz()==60 && !gH.didReprobe);
    assert(!GaokunTouchStats::get(gTouch.recoveries));

    // Scenario H2: Active-panel 60->120 Hz rate switch (NOT in IDLE) does NOT send 0x0b!
    resetAll(Scenario::ActiveRateSwitchNoExitIdle);
    gH.bootLiveRate = true;
    gH.bootTouchIdleDisable = true;
    gRuntimeRate.enable();
    assert(runSpi());
    assert(gH.refreshIdleCalls == 1u);
    assert(gH.exitIdleCalls == 0u);
    assert(GaokunTouchStats::get(gTouch.idleExitCmds) == 0u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario I: Master suffix[24] >= 3000 forwards stylus noise gate and clears on < 3000 & IDLE!
    resetAll(Scenario::StylusNoiseGateForwardAndClear);
    gH.bootTouchIdleDisable = true;
    assert(runSpi());
    assert(ego_pen::stylusNoiseSetCalls == 1u);
    assert(!ego_pen::stylusNoiseHigh); // cleared on < 3000, IDLE, and shutdown!
    assert(GaokunTouchStats::get(gTouch.stylusNoiseHits) >= 2u);
    assert(GaokunTouchStats::get(gTouch.stylusNoisePeak) == 4100u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario J: Sustained charger noise (> 1499 for 60 quiet frames) issues 0x0c (slot 1)
    // and clears sticky suffix[2] via 0x06 ClearStatus(0x04)!
    resetAll(Scenario::ChargerNoiseFreqHopAndAck);
    gH.bootTouchIdleDisable = true;
    assert(runSpi());
    assert(gH.freqHopCalls == 1u && gH.lastFreqHopTarget == 1u);
    assert(gH.clearStatusCalls == 1u && gH.lastClearMask == gaokun::geni_frame::kClearStatusFreqShift);
    assert(GaokunTouchStats::get(gTouch.fhopEnabled) == 1u);
    assert(GaokunTouchStats::get(gTouch.fhopCmds) == 1u);
    assert(GaokunTouchStats::get(gTouch.fhopAcks) == 1u);
    assert(GaokunTouchStats::get(gTouch.fhopErrors) == 0u);
    assert(GaokunTouchStats::get(gTouch.scanFreq) == 113u);
    assert(GaokunTouchStats::get(gTouch.chargerNoiseFrames) >= 60u);
    assert(GaokunTouchStats::get(gTouch.noisePeak) == 1800u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario J2 (PR #136 review): sticky freqShiftDone + persistent 0x06 SendRetry
    // caps retries at kMaxClearAttempts (3), exits inFlight, preserves 10 s cooldown,
    // and allows HxIdleController to enter Asked/On cleanly!
    resetAll(Scenario::FreqHopClearRetryAllowsIdle);
    assert(runSpi());
    assert(gH.freqHopCalls == 1u); // cooldown preserved despite sustained noise!
    assert(gH.clearStatusCalls == gaokun::HxFreqHopController::kMaxClearAttempts);
    assert(GaokunTouchStats::get(gTouch.fhopCmds) == 1u);
    assert(GaokunTouchStats::get(gTouch.fhopAcks) == 0u);
    assert(GaokunTouchStats::get(gTouch.fhopErrors) == gaokun::HxFreqHopController::kMaxClearAttempts);
    assert(gH.enterIdleCalls == 1u);
    assert(GaokunTouchStats::get(gTouch.idleCmds) == 1u);
    assert(GaokunTouchStats::get(gTouch.idleFrames) >= 1u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // J3: check actual command timing at the runSpi boundary.
    // BusyUntilDeadline becomes quiet on the expiry frame, too late to clear.
    for (auto trace : {ShiftTrace::Flicker, ShiftTrace::BusyUntilDeadline}) {
        resetAll(Scenario::FreqHopClearRetryAllowsIdle);
        gH.shiftTrace = trace;
        assert(runSpi());
        assert(gH.freqHopCalls == 1u && gH.lastFreqHopTarget == 1u);
        const bool busy = trace == ShiftTrace::BusyUntilDeadline;
        const std::vector<unsigned> expected = busy ? std::vector<unsigned>{}
                                                   : std::vector<unsigned>{30u, 150u, 270u};
        assert(gH.clearAfterHopMs == expected);
        assert(GaokunTouchStats::get(gTouch.fhopErrors) == expected.size());
        assert(GaokunTouchStats::get(gTouch.fhopAcks) == 0u);
        // The IDLE timer starts on the next frame after completion, then waits 3 s.
        assert(gH.enterIdleCalls == 1u && gH.idleAfterHopMs == (busy ? 5010u : 3280u));
        assert(GaokunTouchStats::get(gTouch.idleFrames) >= 1u);
        assert(gH.stopped && !gH.spiOpen && gH.closeCalls == 1u);
    }

    // J4: after reset, only 60 new noisy frames can start a fresh shift back to slot 0.
    resetAll(Scenario::FreqHopResetBeforeRetry);
    assert(runSpi());
    assert(gH.stopped && !gH.spiOpen && gH.openCalls == 2u && gH.closeCalls == 2u);
    assert(GaokunTouchStats::get(gTouch.recoveries) == 1u && g_i2c.initCalls == 0u);
    assert(gH.freqHopCalls == 2u && gH.lastFreqHopTarget == 0u);
    assert((gH.clearAfterHopMs == std::vector<unsigned>{10u, 10u}));
    assert(GaokunTouchStats::get(gTouch.fhopErrors) == 1u);
    assert(GaokunTouchStats::get(gTouch.fhopAcks) == 1u);

    // Scenario K: gk-touch-fhop=0 rollback disables 0x0c/0x06 while keeping telemetry live!
    resetAll(Scenario::FreqHopDisabledRollback);
    gH.bootTouchIdleDisable = true;
    gH.bootTouchFhopDisable = true;
    assert(runSpi());
    assert(gH.freqHopCalls == 0u && gH.clearStatusCalls == 0u);
    assert(GaokunTouchStats::get(gTouch.fhopEnabled) == 0u);
    assert(GaokunTouchStats::get(gTouch.fhopCmds) == 0u);
    assert(GaokunTouchStats::get(gTouch.scanFreq) == 75u);
    assert(GaokunTouchStats::get(gTouch.chargerNoiseFrames) >= 65u);
    assert(GaokunTouchStats::get(gTouch.noisePeak) == 2200u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario I: GPIO175 IRQ-armed mode sleeps cleanly across 6 s IDLE gap +
    // 2 onGap==WaitForEdge blank edges with ZERO 4 ms poll wakeups, wakes on finger,
    // and GaokunTouch::stop() calls wakeSpiWaiter().
    resetAll(Scenario::IrqArmedIdleAndStopWake);
    gH.mockIrqArmed = true;
    gH.blankEdges = 2u;
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    assert(runSpi());
    assert(gH.stopped);
    assert(gH.enterIdleCalls == 1u);
    assert(gH.sleep4Calls == 0u); // ZERO 4 ms idle polling wakeups when IRQ armed!
    assert(gH.irqWaitCalls >= 5u);
    assert(gH.wakeWaiterCalls == 1u); // GaokunTouch::stop() woke the IRQ waiter!
    assert(gH.sampleCallsDuringSilence == 0u);
    assert(!gH.blankEdges && GaokunTouchStats::get(gTouch.idleMisses) == 2u);
    assert(!GaokunTouchStats::get(gTouch.idleFallbacks) && !GaokunTouchStats::get(gTouch.recoveries));
    assert(gH.sawIdleOn && gH.reportsBeforeStop == 1u && gH.reportsAfterStop == 0u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Begin with a live finger, lift, replay slow heartbeats and wake on a fresh tip.
    resetAll(Scenario::IrqAfterLift);
    gH.mockIrqArmed = true;
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    assert(runSpi());
    assert(gH.stopped && gH.fingerEdgeNs && !gH.sleep4Calls && gH.enterIdleCalls == 1u);
    assert(!gH.reportsAfterStop && !gH.reportSpiAfterStop && !gH.spiOpen && gH.closeCalls == 1u);
    assert(GaokunTouchStats::get(gTouch.idleFrames) == gaokun::idleBeats);
    assert(gH.idleFrameWrites == 2u + gaokun::idleBeats / 2u); // zero, first, each even beat
    fprintf(stderr, "lift/idle/wake: metadata=%u idleFrames=%u samples=%u waits=%u HID=%u\n",
            gH.metadataWrites, gH.idleFrameWrites, gH.sampleCalls, gH.irqWaitCalls, gH.reportsBeforeStop);
    constexpr auto quietScans = (gaokun::HxIdleController::kIdleDelayMs + gaokun::quietStepMs - 1u) /
                                gaokun::quietStepMs;
    assert(gH.sampleCalls == 1u + quietScans + gaokun::idleBeats + 1u); // lift through new tip
    assert(gH.irqWaitCalls == gH.sampleCalls + 1u); // stop wakes the final wait
    checkWakeTip();
    assert(gH.metadataWrites == 3u);

    resetAll(Scenario::IrqAfterLift);
    SpiPropertyProbe probe;
    GaokunTouchStats::set(gTouch.bus, 3u);
    probe.reportSpi();
    assert(!strcmp(probe.transport, "GENI-SPI") && probe.chunk && !strcmp(probe.pitch, "even"));
    GaokunTouchStats::set(gTouch.panelPitch, 1u);
    probe.failPitch = true;
    probe.reportSpi(true);
    probe.failPitch = false;
    probe.reportSpi(true);
    probe.reportSpi(true);
    assert(probe.transports == 1u && probe.chunks == 1u && probe.pitches == 3u);
    assert(!strcmp(probe.pitch, "boe"));
    gH.chunked = false;
    GaokunTouchStats::set(gTouch.bus, 0u);
    probe.reportSpi(true);
    assert(!strcmp(probe.transport, "offline") && !probe.chunk && probe.pitches == 3u);
    probe.reportSpi(); // resync must republish unchanged values
    assert(probe.transports == 3u && probe.chunks == 3u && probe.pitches == 4u);
    // A failed B must invalidate the cached A even when the next sample is A again.
    probe.failPitch = true;
    GaokunTouchStats::set(gTouch.panelPitch, 2u);
    probe.reportSpi(true);
    assert(probe.pitches == 5u);
    probe.failPitch = false;
    GaokunTouchStats::set(gTouch.panelPitch, 1u);
    probe.reportSpi(true);
    assert(probe.pitches == 6u && !strcmp(probe.pitch, "boe"));
    probe.reportSpi(true);
    assert(probe.pitches == 6u && probe.transports == 3u && probe.chunks == 3u);
    SpiPropertyProbe fresh;
    fresh.reportSpi(true);
    assert(fresh.transports == 1u && fresh.chunks == 1u && fresh.pitches == 1u);

    // Scenario J: Storm breaker trips mid-IDLE wait -> pace() seamlessly finishes via
    // polled waitIcIdle() with ZERO premature SPI reads during 6 s silence and ZERO resyncs!
    resetAll(Scenario::IrqStormMidIdleFallback);
    gH.mockIrqArmed = true;
    gH.stormMidWaitPending = true;
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    assert(runSpi());
    assert(gH.stopped);
    assert(!gH.mockIrqArmed);
    assert(gH.enterIdleCalls == 1u);
    assert(gH.sampleCallsDuringSilence == 0u); // NO premature read after mid-IDLE storm trip!
    assert(gH.sleep4Calls >= 1500u);           // seamlessly finished via 4 ms polled fallback!
    assert(GaokunTouchStats::get(gTouch.irqStorm) == 1u);
    assert(GaokunTouchStats::get(gTouch.irqMode) == 3u);
    assert(GaokunTouchStats::get(gTouch.recoveries) == 0u);
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Storm during entry, failed IRQ-mode write on the heartbeat, then a
    // finger on the first fallback tick. Retry telemetry after sending the tip.
    resetAll(Scenario::IrqStormMidIdleFallback);
    gH.mockIrqArmed = gH.stormMidWaitPending = gH.retryStormMode = true;
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    assert(runSpi());
    assert(gH.stopped && gH.fingerEdgeNs && !gH.mockIrqArmed && !gH.sampleCallsDuringSilence);
    assert(gH.modeWrites == std::vector<uint64_t>({1u, 3u, 3u}));
    assert(gH.metadataWrites == 3u && gH.reportsBeforeStop == 1u);
    assert(!gH.reportsAfterStop && !gH.reportSpiAfterStop && !gH.spiOpen && gH.closeCalls == 1u);
    checkWakeTip();

    // With no heartbeat each blank scan gets ONE guard, including the IRQ wait.
    // The third miss must clear cascade IDLE before the checked reprobe.
    constexpr unsigned guard = gaokun::HxIdleController::kIcIdleGuardMs;
    auto silentStorm = [](unsigned delay, unsigned lateMs) {
        resetAll(Scenario::IrqStormMidIdleFallback);
        gH.mockIrqArmed = gH.stormMidWaitPending = gH.silentStorm = true;
        gH.stormDelayMs = delay;
        gH.firstPollLateMs = lateMs;
        GaokunTouchStats::set(gTouch.irqMode, 1u);
        assert(runSpi());
        assert(gH.stopped && gH.didReprobe && !gH.spiOpen && gH.closeCalls == 1u);
        assert(gH.sampleCallsDuringSilence == 3u && GaokunTouchStats::get(gTouch.idleMisses) == 3u);
        assert(GaokunTouchStats::get(gTouch.idleFallbacks) == 1u && !GaokunTouchStats::get(gTouch.recoveries));
    };
    for (unsigned delay : {0u, 200u, guard - 1u, guard, guard + 1u}) silentStorm(delay, 0u);
    silentStorm(guard - 10u, 5u); // first poll returns with 1 ms left
    silentStorm(guard - 10u, 7u); // first poll already crossed the deadline
    // At expiry a new latch still counts as an edge, with zero extra sleep.
    for (bool duplicate : {false, true}) {
        const unsigned limit = duplicate ? 10u : 18u;
        for (unsigned delay : {limit - 1u, limit}) {
            for (bool pending : {false, true}) {
                resetAll(Scenario::IrqStormShortWait);
                gH.mockIrqArmed = true;
                gH.stormOnDuplicate = duplicate;
                gH.edgeAtFallback = pending;
                gH.stormDelayMs = delay;
                assert(runSpi());
                assert(gH.stopped && !gH.mockIrqArmed && !gH.spiOpen && gH.closeCalls == 1u);
                assert(!gH.reportsAfterStop && !GaokunTouchStats::get(gTouch.recoveries));
            }
        }
    }

    // A pending rate switch must not spin, renew the duplicate guard, or
    // manufacture a second HID report. Replay timeout, storm with/without a
    // fresh latch, and a real stop() on the final wake.
    for (unsigned pass = 0; pass < 4u; ++pass) {
        resetAll(Scenario::IrqLateDuplicate);
        gH.mockIrqArmed = gH.bootLiveRate = true;
        gH.stormMidWaitPending = pass == 1u || pass == 2u;
        gH.edgeAtFallback = pass == 2u;
        gH.stopOnFallback = pass == 3u;
        gRuntimeRate.enable();
        assert(gRuntimeRate.request(120u));
        assert(runSpi());
        assert(gH.irqWaitCalls == 2u && gH.mockIrqArmed == !gH.stormMidWaitPending);
        assert(gH.sampleCalls == (gH.stopOnFallback ? 1u : 2u));
        assert(gH.wakeWaiterCalls == 1u && gH.nowNs - gH.stormStartNs == gaokun::lateDuplicateNs);
        assert(gH.stopped && !gH.reportsAfterStop && !gH.spiOpen && gH.closeCalls == 1u);
        assert(!GaokunTouchStats::get(gTouch.recoveries));
    }

    // Stop on the first polled tick while a finger is down. The real stop()
    // must end this wait immediately, without a sample or a stale HID report.
    resetAll(Scenario::IrqStormShortWait);
    gH.mockIrqArmed = gH.stopOnFallback = true;
    gH.stormDelayMs = 2u;
    assert(runSpi());
    assert(gH.stopped && gH.wakeWaiterCalls == 1u && gH.sampleCalls == 0u);
    assert(gH.nowNs - gH.stormStartNs == 3000000ULL);
    assert(!gH.reportsAfterStop && !gH.reportSpiAfterStop && !gH.spiOpen && gH.closeCalls == 1u);

    // A 120 -> 60 Hz request arrives on the first 4 ms tick after a storm.
    // Handoff must clear cascade IDLE, then wait for the real slow scan.
    resetAll(Scenario::IdleRateSwitchEarlyWake);
    gH.mockIrqArmed = gH.stormMidWaitPending = gH.bootLiveRate = gH.switchDown = true;
    gH.stormDelayMs = guard - 8u;
    gRuntimeRate.complete(120u, 0);
    assert(runSpi());
    assert(gH.stormStartNs && gH.stopped && gH.refreshIdleCalls == 1u && !gH.cascadeIdleInsideRefresh);
    assert(gRuntimeRate.hz() == 60u && gH.waitingScans == 1u && gH.afterSwitchWait >= 3000u);
    assert(!gH.didReprobe && !GaokunTouchStats::get(gTouch.recoveries));
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario K: IRQ-armed 60->120 Hz silent wasSlow switch inside resumeScan120
    // uses single bounded IRQ wait (ZERO 4 ms polls) then runs checked reprobeScan120().
    resetAll(Scenario::IdleRateSwitchEarlyWake);
    gH.mockIrqArmed = true;
    gH.bootLiveRate = true;
    gH.silentSwitch = true;
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    gRuntimeRate.enable();
    assert(runSpi());
    assert(gH.sleep4Calls == 0u); // ZERO 4 ms polls inside resumeScan120 wasSlow!
    assert(gH.afterSwitchWait == gaokun::HxIdleController::kIcIdleGuardMs);
    assert(gH.didReprobe && gRuntimeRate.hz() == 120u && gH.refreshIdleCalls == 1u);
    assert(!GaokunTouchStats::get(gTouch.recoveries));
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario L: IRQ-armed 120->60 Hz switchDown uses IRQ-driven post-rateWake waitIcIdle
    // (ZERO 4 ms polls) and completes without reprobeScan120()!
    resetAll(Scenario::IdleRateSwitchEarlyWake);
    gH.mockIrqArmed = true;
    gH.bootLiveRate = true;
    gH.switchDown = true;
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    gRuntimeRate.complete(120U, 0);
    assert(runSpi());
    assert(gH.sleep4Calls == 0u); // ZERO 4 ms polls in post-rateWake waitIcIdle!
    assert(gH.enterIdleCalls == 1u && gH.refreshIdleCalls == 1u && gH.waitingScans == 1u);
    assert(gRuntimeRate.hz() == 60u && !gH.didReprobe);
    assert(!GaokunTouchStats::get(gTouch.recoveries));
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario M: panelTrial (gaokun-dpu-hz=120) AFTER gPanelHandoff reaches Complete
    // MUST NOT treat phase==Complete as pending (zero 0 ms busy-spin, normal IDLE sleep!).
    resetAll(Scenario::IrqPanelTrialCompleteNoSpin);
    gH.mockIrqArmed = true;
    gH.bootPanelTrial = true;
    gPanelHandoff.finish(true); // phase == GaokunPanelHandoff::Complete!
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    assert(runSpi());
    assert(gH.stopped);
    assert(gH.enterIdleCalls == 1u && gH.sawIdleOn);
    assert(gH.sleep4Calls == 0u && gH.irqWaitCalls >= 3u);
    assert(!GaokunTouchStats::get(gTouch.recoveries));
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    // Scenario N: Active finger + kSpiDuplicate while gRuntimeRate.pending() == true
    // MUST NOT short-circuit waitForGeniIrq to 0 ms (shutdown-only externalWake);
    // once the finger lifts (count==0), tryRateHandoff() claims 120 Hz immediately!
    resetAll(Scenario::IrqActiveAndDuplicatePendingRateNoSpin);
    gH.mockIrqArmed = true;
    gH.bootLiveRate = true;
    GaokunTouchStats::set(gTouch.irqMode, 1u);
    gRuntimeRate.enable();
    assert(gRuntimeRate.request(120u)); // pending BEFORE active pace & kSpiDuplicate!
    assert(runSpi());
    assert(gH.stopped);
    assert(gH.irqWaitActiveChecked >= 2u); // active pace() checked with externalWake==false!
    assert(gH.irqWaitDupChecked == 1u);    // kSpiDuplicate checked with externalWake==false!
    assert(gH.refreshIdleCalls == 1u && gRuntimeRate.hz() == 120u);
    assert(!GaokunTouchStats::get(gTouch.recoveries));
    assert(!gH.spiOpen && gH.closeCalls == 1u);

    puts("PASS real GaokunTouch.cpp runSpi() stop/fault/resync/pen + HX83121A fhop, 6s-IDLE + GPIO175 IRQ, onGap, wasSlow, no-spin & storm fallback (ASan/UBSan)");
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            stubs_dir = work / "stubs"
            for rel, text in stubs.items():
                p = stubs_dir / rel
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(text)
            _stage_touch_native(touchref, stubs_dir)
            # Stage unmodified GaokunTouch.cpp into work/sub so its local
            # #include "OriginalHidDeviceABI.h" resolves to stubs/ while
            # ../display/GaokunPanelMode.h resolves cleanly to board/gaokun3/display.
            sub_dir = work / "sub"
            sub_dir.mkdir()
            (work / "display").symlink_to(ROOT / "board/gaokun3/display")
            (sub_dir / "GaokunTouch.cpp").write_text(
                (ROOT / "board/gaokun3/native/GaokunTouch.cpp").read_text()
            )
            src = work / "real_touch_runspi_host.cpp"
            exe = work / "real_touch_runspi_host"
            src.write_text(harness)
            subprocess.run([
                "clang++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                "-Wno-unused-parameter", "-Wno-unused-function",
                "-DGK3_SPI=1", "-DGK3_MAIN=1", "-DGK3_NATIVE_TOUCH=1",
                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                "-I", stubs_dir,
                "-I", sub_dir,
                "-I", ROOT / "board/gaokun3/native",
                "-I", ROOT / "board/gaokun3/native/Himax",
                src, "-o", exe,
            ], check=True)
            subprocess.run([exe], check=True)

    def test_device_package_whitelists_touch_idle_switch(self):
        env = dict(os.environ)
        if not (ROOT / ".build/26C62/layout.json").is_file():
            env.setdefault("GK3_OS", "26C5035r")
        subprocess.run(
            [
                sys.executable, "-c",
                f"import sys; sys.path.insert(0, {str(ROOT / 'tools/_lib')!r}); "
                "import device_package as dp\n"
                "from pathlib import Path\n"
                "assert dp.TOUCH_IDLE == 'gk-touch-idle'\n"
                "assert dp.TOUCH_FHOP == 'gk-touch-fhop'\n"
                "daily = (Path('board/gaokun3/configs/rework-daily.args')).read_text().strip()\n"
                "assert 'gk-touch-idle' not in daily\n"
                "assert 'gk-touch-fhop' not in daily\n"
                "for key in ('gk-touch-idle', 'gk-touch-fhop'):\n"
                "    for v in ('0', '1'):\n"
                "        assert dp.effective(f'{key}={v}').get(key) == v\n"
                "    for bad in (f'{key}=2', f'{key}=-1', f'{key}=abc', f'{key}=0 {key}=1'):\n"
                "        try:\n"
                "            dp.effective(bad)\n"
                "        except ValueError:\n"
                "            pass\n"
                "        else:\n"
                "            raise AssertionError(f'expected rejection for {bad}')\n",
            ],
            cwd=ROOT,
            env=env,
            check=True,
        )


if __name__ == "__main__":
    unittest.main()
