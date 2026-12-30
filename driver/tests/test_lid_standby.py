#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline contract and generated-driver ASan/UBSan recovery tests for display/lid standby."""

import json
import os
import subprocess
import sys
import tempfile
import tomllib
import unittest
import uuid
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import board_drivers


STUB_HEADERS = {
    "IOKit/IOLib.h": r"""
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
typedef int IOReturn;
typedef int OSReturn;
enum { kIOReturnSuccess = 0, kIOReturnBadArgument = -536870206, kIOReturnNotReady = -536870184 };
enum { kIOMapAnywhere = 1, kIOMapInhibitCache = 2 };
inline void IOLog(const char *, ...) {}
void IOSleep(unsigned ms);
void IODelay(unsigned us);
""",
    "IOKit/IOLocks.h": r"""
#pragma once
#include <mutex>
struct IOLock { std::mutex mu; };
inline IOLock *IOLockAlloc() { return new IOLock(); }
inline void IOLockFree(IOLock *l) { delete l; }
inline void IOLockLock(IOLock *l) { if (l) l->mu.lock(); }
inline bool denyTryLock = false;
inline bool IOLockTryLock(IOLock *l) { return !denyTryLock && l->mu.try_lock(); }
inline void IOLockUnlock(IOLock *l) { if (l) l->mu.unlock(); }
""",
    "mach/kmod.h": r"""
#pragma once
struct kmod_info_t { const char *name; };
""",
    "kern/clock.h": "#pragma once\n#include <mach/mach_time.h>\n",
    "mach/mach_time.h": r"""
#pragma once
#include <stdint.h>
#ifndef NSEC_PER_MSEC
#define NSEC_PER_MSEC 1000000ULL
#endif
uint64_t mach_absolute_time(void);
uint64_t mach_continuous_time(void);
inline void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *abs) { *abs = ns; }
inline void absolutetime_to_nanoseconds(uint64_t abs, uint64_t *ns) { *ns = abs; }
""",
    "pexpert/pexpert.h": r"""
#pragma once
#include <stdint.h>
#include <stddef.h>
bool PE_parse_boot_argn(const char *arg, void *out, int len);
""",
    "kern/thread.h": r"""
#pragma once
typedef int kern_return_t;
typedef int wait_result_t;
typedef void *thread_t;
typedef void (*thread_continue_t)(void *, wait_result_t);
enum { KERN_SUCCESS = 0 };
thread_t current_thread(void);
void thread_set_thread_name(thread_t, const char *);
kern_return_t kernel_thread_start(thread_continue_t fn, void *param, thread_t *out);
void thread_deallocate(thread_t);
void thread_terminate(thread_t);
""",
    "libkern/c++/OSMetaClass.h": r"""
#pragma once
#include <string.h>
class OSSymbol;
class OSObject {
public:
    mutable int refs = 1;
    virtual ~OSObject() = default;
    virtual void retain() const { ++refs; }
    virtual void release() const { if (--refs <= 0) delete this; }
};
class OSMetaClass {
public:
    const char *name;
    OSMetaClass(const char *n = "OSObject") : name(n) {}
    static void *preModLoad(const char *) { static int h = 1; return &h; }
    static int postModLoad(void *) { return 0; }
    static const OSMetaClass *getMetaClassWithName(const OSSymbol *);
};
#define OSSafeReleaseNULL(x) do { if (x) { (x)->release(); (x) = nullptr; } } while (0)
#define OSTypeAlloc(T) (new T())
#define OSDynamicCast(T, obj) dynamic_cast<T *>(obj)
#define OSDeclareDefaultStructors(T) \
public: \
    class MetaClass : public OSMetaClass { \
    public: \
        MetaClass(const char *n = #T) : OSMetaClass(n) {} \
    }; \
    static const OSMetaClass *const metaClass; \
    static const OSMetaClass *const superClass; \
    static MetaClass gMetaClass; \
    T(const OSMetaClass *m = &gMetaClass); \
    virtual ~T(); \
    virtual const OSMetaClass *getMetaClass() const;
#define OSMetaClassConstructorInit(T, S, _)
#define OSDefineDefaultStructors(T, S)
#define OSDefineMetaClassAndStructors(T, S) \
    const OSMetaClass *const T::metaClass = &T::gMetaClass; \
    const OSMetaClass *const T::superClass = &S::gMetaClass; \
    T::MetaClass T::gMetaClass(#T); \
    T::T(const OSMetaClass *m) : S(m) {} \
    T::~T() = default; \
    const OSMetaClass *T::getMetaClass() const { return &gMetaClass; }
""",
    "libkern/c++/OSString.h": r"""
#pragma once
#include <libkern/c++/OSSymbol.h>
""",
    "libkern/c++/OSSymbol.h": r"""
#pragma once
#include <libkern/c++/OSMetaClass.h>
#include <string>
class OSString : public OSObject {
public:
    std::string str;
    explicit OSString(const char *s) : str(s ? s : "") {}
    const char *getCStringNoCopy() const { return str.c_str(); }
    static OSString *withCString(const char *s) { return new OSString(s); }
};
class OSSymbol : public OSString {
public:
    explicit OSSymbol(const char *s) : OSString(s) {}
    static const OSSymbol *withCString(const char *s) { return new OSSymbol(s); }
};
inline const OSMetaClass *OSMetaClass::getMetaClassWithName(const OSSymbol *sym) {
    static OSMetaClass appleBl("AppleARMBacklight");
    if (sym && sym->str == "AppleARMBacklight") return &appleBl;
    return nullptr;
}
""",
    "libkern/c++/OSArray.h": r"""
#pragma once
#include <libkern/c++/OSMetaClass.h>
#include <vector>
class OSArray : public OSObject {
public:
    std::vector<OSObject *> items;
    ~OSArray() override {
        for (auto *o : items) if (o) o->release();
    }
    static OSArray *withCapacity(unsigned) { return new OSArray(); }
    bool setObject(const OSObject *v) {
        if (!v) return false;
        v->retain();
        items.push_back(const_cast<OSObject *>(v));
        return true;
    }
    unsigned getCount() const { return static_cast<unsigned>(items.size()); }
    OSObject *getObject(unsigned i) const { return i < items.size() ? items[i] : nullptr; }
};
""",
    "libkern/c++/OSBoolean.h": r"""
#pragma once
#include <libkern/c++/OSMetaClass.h>
class OSBoolean : public OSObject {
public:
    bool val;
    explicit OSBoolean(bool v) : val(v) {}
    bool getValue() const { return val; }
    void release() const override {}
};
inline OSBoolean gTrueBool(true);
inline OSBoolean gFalseBool(false);
#define kOSBooleanTrue (&gTrueBool)
#define kOSBooleanFalse (&gFalseBool)
""",
    "libkern/c++/OSNumber.h": r"""
#pragma once
#include <libkern/c++/OSMetaClass.h>
#include <stdint.h>
class OSNumber : public OSObject {
public:
    uint64_t val;
    unsigned bits;
    OSNumber(uint64_t v, unsigned b) : val(v), bits(b) {}
    uint32_t unsigned32BitValue() const { return static_cast<uint32_t>(val); }
    static OSNumber *withNumber(uint64_t v, unsigned b) { return new OSNumber(v, b); }
};
""",
    "libkern/c++/OSData.h": r"""
#pragma once
#include <libkern/c++/OSMetaClass.h>
#include <vector>
#include <stdint.h>
class OSData : public OSObject {
public:
    std::vector<uint8_t> bytes;
    static OSData *withBytes(const void *p, unsigned len) {
        auto *d = new OSData();
        const auto *b = static_cast<const uint8_t *>(p);
        d->bytes.assign(b, b + len);
        return d;
    }
};
""",
    "libkern/c++/OSDictionary.h": r"""
#pragma once
#include <libkern/c++/OSSymbol.h>
#include <map>
#include <string>
class OSDictionary : public OSObject {
public:
    std::map<std::string, OSObject *> map;
    ~OSDictionary() override {
        for (auto &kv : map) if (kv.second) kv.second->release();
    }
    static OSDictionary *withCapacity(unsigned) { return new OSDictionary(); }
    bool setObject(const char *k, OSObject *v) {
        if (v) v->retain();
        auto it = map.find(k);
        if (it != map.end() && it->second) it->second->release();
        map[k] = v;
        return true;
    }
    bool setObject(const OSSymbol *k, OSObject *v) {
        if (k) return setObject(k->getCStringNoCopy(), v);
        return false;
    }
    OSObject *getObject(const char *k) const {
        auto it = map.find(k);
        return it == map.end() ? nullptr : it->second;
    }
    void removeObject(const char *k) {
        auto it = map.find(k);
        if (it != map.end()) {
            if (it->second) it->second->release();
            map.erase(it);
        }
    }
};
""",
    "IOKit/IODeviceMemory.h": r"""
#pragma once
#include <libkern/c++/OSMetaClass.h>
#include <stdint.h>
void *mock_map_range(uint64_t base, uint64_t size);
class IOMemoryMap : public OSObject {
public:
    void *va;
    explicit IOMemoryMap(void *p) : va(p) {}
    uintptr_t getVirtualAddress() const { return reinterpret_cast<uintptr_t>(va); }
};
class IODeviceMemory : public OSObject {
public:
    uint64_t base, size;
    IODeviceMemory(uint64_t b, uint64_t s) : base(b), size(s) {}
    static IODeviceMemory *withRange(uint64_t b, uint64_t s) { return new IODeviceMemory(b, s); }
    IOMemoryMap *map(unsigned = 0) {
        void *p = mock_map_range(base, size);
        return p ? new IOMemoryMap(p) : nullptr;
    }
};
""",
    "IOKit/IOWorkLoop.h": r"""
#pragma once
#include <IOKit/IOLib.h>
#include <libkern/c++/OSMetaClass.h>
class IOTimerEventSource;
class IOWorkLoop : public OSObject {
public:
    using Action = IOReturn (*)(OSObject *, void *, void *, void *, void *);
    static IOWorkLoop *workLoop() { return new IOWorkLoop(); }
    IOReturn addEventSource(IOTimerEventSource *) { return kIOReturnSuccess; }
    IOReturn runAction(Action act, OSObject *owner, void *a0 = nullptr, void *a1 = nullptr,
                       void *a2 = nullptr, void *a3 = nullptr) {
        return act(owner, a0, a1, a2, a3);
    }
};
""",
    "IOKit/IOTimerEventSource.h": r"""
#pragma once
#include <IOKit/IOLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <vector>
class IOTimerEventSource : public OSObject {
public:
    using Action = void (*)(OSObject *, IOTimerEventSource *);
    OSObject *owner;
    Action action;
    bool armed = false;
    uint64_t delayUs = 0;
    static inline std::vector<IOTimerEventSource *> all;
    IOTimerEventSource(OSObject *o, Action a) : owner(o), action(a) { all.push_back(this); }
    static IOTimerEventSource *timerEventSource(OSObject *o, Action a) {
        return new IOTimerEventSource(o, a);
    }
    IOReturn setTimeoutUS(uint32_t us) { armed = true; delayUs = us; return kIOReturnSuccess; }
    IOReturn setTimeoutMS(uint32_t ms) { armed = true; delayUs = uint64_t(ms) * 1000ULL; return kIOReturnSuccess; }
    void cancelTimeout() { armed = false; delayUs = 0; }
    bool fire() {
        if (!armed) return false;
        armed = false;
        delayUs = 0;
        action(owner, this);
        return true;
    }
};
""",
    "IOKit/pwr_mgt/IOPM.h": r"""
#pragma once
#include <stdint.h>
constexpr uint32_t kIOPMClamshellClosed = 1U << 0;
constexpr uint32_t kIOPMClamshellOpened = 1U << 1;
""",
    "IOKit/pwr_mgt/RootDomain.h": r"""
#pragma once
#include <stdint.h>
#include <vector>
class IOPMrootDomain {
public:
    std::vector<uint32_t> notifications;
    void receivePowerNotification(uint32_t msg) { notifications.push_back(msg); }
};
""",
    "IOKit/IOPlatformExpert.h": r"""
#pragma once
class IOPlatformExpert {};
""",
    "IOKit/IOService.h": r"""
#pragma once
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSData.h>
class IOService : public OSObject {
public:
    static inline OSMetaClass gMetaClass{"IOService"};
    static inline IOPlatformExpert gPlatform{};
    static inline IOPMrootDomain gRootDomain{};
    static inline IOService *gLastRegistered = nullptr;
    OSDictionary *props = OSDictionary::withCapacity(8);
    std::string name;
    explicit IOService(const OSMetaClass * = nullptr) {}
    ~IOService() override { if (props) props->release(); }
    virtual bool init(OSDictionary * = nullptr) { return true; }
    virtual bool attach(void *) { return true; }
    virtual void registerService() { gLastRegistered = this; }
    virtual IOReturn setProperties(OSObject *) { return kIOReturnSuccess; }
    void setName(const char *n) { name = n ? n : ""; }
    void setProperty(const char *k, OSObject *v) { props->setObject(k, v); }
    void setProperty(const char *k, bool v) { props->setObject(k, v ? kOSBooleanTrue : kOSBooleanFalse); }
    void setProperty(const char *k, const char *v) {
        auto *s = OSString::withCString(v);
        props->setObject(k, s);
        s->release();
    }
    void removeProperty(const char *k) { props->removeObject(k); }
    static IOPlatformExpert *getPlatform() { return &gPlatform; }
    static IOPMrootDomain *getPMRootDomain() { return &gRootDomain; }
};
""",
    "IOKit/pwr_mgt/IOPMPowerSource.h": r"""
#pragma once
#include <IOKit/IOService.h>
class IOPMPowerSource : public IOService {
public:
    static inline OSMetaClass gMetaClass{"IOPMPowerSource"};
    OSDictionary *properties = OSDictionary::withCapacity(16);
    bool installed = false, extConn = false, charging = false, critical = false;
    unsigned curCap = 0, maxCap = 0, voltage = 0, cycles = 0, timeRem = 0;
    int amperage = 0;
    bool settingsChangedSinceUpdate = false;
    unsigned updates = 0;
    explicit IOPMPowerSource(const OSMetaClass *m = nullptr) : IOService(m) {}
    ~IOPMPowerSource() override { if (properties) properties->release(); }
    unsigned flagWrites = 0, stringWrites = 0;
    void setPSProperty(const OSSymbol *k, OSObject *v) {
        if (dynamic_cast<OSBoolean *>(v)) ++flagWrites;
        if (dynamic_cast<OSString *>(v)) ++stringWrites;
        if (properties->getObject(k->getCStringNoCopy()) != v) settingsChangedSinceUpdate = true;
        properties->setObject(k, v);
    }
    void setBatteryInstalled(bool v) { installed = v; }
    void setExternalConnected(bool v) { extConn = v; }
    void setExternalChargeCapable(bool) {}
    void setIsCharging(bool v) { charging = v; }
    void setAtCriticalLevel(bool v) { critical = v; }
    void setCurrentCapacity(unsigned v) { curCap = v; }
    void setMaxCapacity(unsigned v) { maxCap = v; }
    void setVoltage(unsigned v) { voltage = v; }
    void setAmperage(int v) { amperage = v; }
    void setCycleCount(unsigned v) {
        cycles = v;
        auto *n = OSNumber::withNumber(v, 32);
        properties->setObject("CycleCount", n);
        n->release();
        settingsChangedSinceUpdate = true;
    }
    void setTimeRemaining(unsigned v) { timeRem = v; }
    void updateStatus() {
        if (!settingsChangedSinceUpdate) return;
        for (const auto &entry : properties->map) setProperty(entry.first.c_str(), entry.second);
        settingsChangedSinceUpdate = false;
        ++updates;
    }
};
""",
}


def write_stubs(stub_dir: Path):
    for rel, content in STUB_HEADERS.items():
        p = stub_dir / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(content)


class TestLidStandby(unittest.TestCase):
    def test_backlight_and_battery_patches_apply_cleanly_to_pinned_r35(self):
        if not (board_drivers.R35 / ".git").exists():
            self.skipTest("pinned Gaokun3-UniXNU checkout not fetched in this offline tree")
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            board_drivers.prepare(out)
            bl = (out / "GaokunBacklight.cpp").read_text()
            ec = (out / "GaokunEcBattery.cpp").read_text()
            self.assertIn('#include "GaokunLidStandby.h"', bl)
            self.assertIn("0x80150053U", bl)
            self.assertIn("0x80152453U", bl)
            self.assertIn("gaokun_backlight_set_lid", bl)
            self.assertIn("gaokun_bl_is_off", bl)
            self.assertIn("gaokun_perf_set_panel_off", bl)
            self.assertIn("wrUncertain", bl)
            self.assertIn("requestedTarget", bl)
            self.assertIn("Precheck::TransientBusy", bl)
            self.assertNotIn("NativeSandboxGrant", bl)
            self.assertNotIn("inject_power_tap", bl)

            self.assertIn('#include "GaokunLidStandby.h"', ec)
            self.assertIn("receivePowerNotification", ec)
            self.assertIn("kIOPMClamshellClosed", ec)
            self.assertIn("kIOPMClamshellOpened", ec)
            self.assertIn("gaokun_backlight_set_lid", ec)
            self.assertIn("gaokun_ec_is_lid_closed", ec)
            self.assertIn("ecBackoffMs", ec)
            self.assertNotIn("inject_power_tap", ec)
            self.assertNotIn("NativeSandboxGrant", ec)

    def test_generated_backlight_recovery_and_midfade_under_asan(self):
        if not (board_drivers.R35 / ".git").exists():
            self.skipTest("pinned Gaokun3-UniXNU checkout not fetched in this offline tree")
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            stubs = work / "stubs"
            write_stubs(stubs)
            gen = work / "gen"
            gen.mkdir()
            board_drivers.prepare(gen)

            bl_src = (gen / "GaokunBacklight.cpp").read_text()
            # Route MMIO through mock hooks for deterministic DSI fault/busy injection on any host CPU.
            rd_orig = "uint32_t rd32(volatile uint32_t *base, uint32_t off) {\n    return base[off / 4U];\n}"
            wr_orig = 'void wr32(volatile uint32_t *base, uint32_t off, uint32_t val) {\n    base[off / 4U] = val;\n    __asm__ volatile("dsb sy" ::: "memory");\n}'
            self.assertIn(rd_orig, bl_src)
            self.assertIn(wr_orig, bl_src)
            bl_src = bl_src.replace(
                rd_orig,
                'extern "C" uint32_t mock_dsi_rd32(volatile uint32_t *, uint32_t);\n'
                'uint32_t rd32(volatile uint32_t *base, uint32_t off) { return mock_dsi_rd32(base, off); }',
                1,
            ).replace(
                wr_orig,
                'extern "C" void mock_dsi_wr32(volatile uint32_t *, uint32_t, uint32_t);\n'
                'void wr32(volatile uint32_t *base, uint32_t off, uint32_t val) { mock_dsi_wr32(base, off, val); }',
                1,
            )
            (gen / "GaokunBacklightTest.cpp").write_text(bl_src)

            harness = work / "harness_bl.cpp"
            harness.write_text(r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include <string>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOLocks.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include "GaokunBacklightLevels.h"

kmod_info_t g_kernel_kmod_info = {"test"};
extern "C" int gaokun_backlight_sysctl_anchor(void) { return 0; }
extern "C" void gaokun_backlight_probe(void);
extern "C" void gaokun_backlight_set_lid(bool closed);
extern "C" uint32_t gaokun_bl_is_off(void);
extern "C" int gaokun_backlight_get_percent(void);
extern "C" int gaokun_backlight_set_percent(int);
extern "C" void gaokun_bl_stats(char *s, size_t n);
extern "C" void gaokun_backlight_static_init(void) __asm__("__GLOBAL__sub_I_GaokunBacklight.cpp");
extern "C" void __GLOBAL__sub_I_GaokunBacklight_stub(void) {}
void gaokun_backlight_static_init(void) {}

static uint64_t gNowNs = 0;
static uint64_t gSleepNs = 0;
static bool gWithLease = false;
uint64_t mach_absolute_time(void) { return gNowNs; }
uint64_t mach_continuous_time(void) { return gNowNs + gSleepNs; }
void IOSleep(unsigned) {}
static unsigned gDelayCalls = 0;
void IODelay(unsigned) { ++gDelayCalls; }

bool PE_parse_boot_argn(const char *arg, void *out, int len) {
    if (!strcmp(arg, "gaokun-bl") && len >= 4) { *(uint32_t *)out = 1U; return true; }
    if (!strcmp(arg, "gaokun-bl-control") && len >= 4) { *(uint32_t *)out = 1U; return true; }
    if (gWithLease && !strcmp(arg, "gk-pair") && len >= 4) { *(uint32_t *)out = 4U; return true; }
    return false;
}

static std::vector<bool> gPerfPanelOffEvents;
extern "C" void gaokun_perf_set_panel_off(bool off) {
    gPerfPanelOffEvents.push_back(off);
}

struct MockDsiHost {
    uint32_t regs[0x400 / 4] = {};
    uint32_t fifo[4] = {};
    unsigned fifoPos = 0;
};
static MockDsiHost gHost[2];
struct DcsEvent { uint32_t w0, w1, dmaLen; };
static std::vector<DcsEvent> gDcsLog;
static int gPanelDbv = 0x4ff;
static bool gPanelWrOn = true;
// Inject transient STATUS0 busy on DSI0 precheck for N reads after trigger threshold.
static int gBusyAfterWrites = -1;
static int gBusyRemaining = 0;
static uint64_t gBusyUntilNs = 0;
static bool gCloseOnEnable = false;
static bool gSleepOnEnable = false;
static bool gDropDsi1DbvDone = false;
static IOReturn sendBrightness(IOService *, int32_t, uint32_t);
static int gDsi0WrCount = 0;
static bool gInjectHardAckFault = false;

void *mock_map_range(uint64_t base, uint64_t) {
    if (base == 0x0AE94000ULL) return gHost[0].regs;
    if (base == 0x0AE96000ULL) return gHost[1].regs;
    return nullptr;
}

static int hostIndex(volatile uint32_t *base) {
    if (base == gHost[0].regs) return 0;
    if (base == gHost[1].regs) return 1;
    assert(false);
    return -1;
}

extern "C" uint32_t mock_dsi_rd32(volatile uint32_t *base, uint32_t off) {
    const int idx = hostIndex(base);
    if (off == 0x008U && idx == 0) { // kRegStatus0
        // Inject busy only on precheck reads (when TPG FIFO is not currently armed).
        if (gHost[0].regs[0x15CU / 4U] == 0U && (gBusyRemaining > 0 || gNowNs < gBusyUntilNs) &&
            (gBusyAfterWrites < 0 || gDsi0WrCount >= gBusyAfterWrites)) {
            if (gBusyRemaining > 0) --gBusyRemaining;
            return 0x9U; // bit 3 video busy | bit 0 cmd engine busy
        }
        return 0x8U; // normal active video mode
    }
    if (off == 0x068U && gInjectHardAckFault) return 0x1U; // kRegAckErrStatus
    return gHost[idx].regs[off / 4U];
}

extern "C" void mock_dsi_wr32(volatile uint32_t *base, uint32_t off, uint32_t val) {
    const int idx = hostIndex(base);
    auto &h = gHost[idx];
    if (off == 0x110U) {
        // DSI_INTR_CTRL: mask bits RW, status bits W1C.
        h.regs[off / 4U] = (h.regs[off / 4U] & ~val & ~0x02220202U) | (val & 0x02220202U);
        return;
    }
    h.regs[off / 4U] = val;
    if (off == 0x1ECU && val == 1U) {
        h.fifoPos = 0;
    } else if (off == 0x17CU) {
        if (h.fifoPos < 4U) h.fifo[h.fifoPos++] = val;
    } else if (off == 0x090U && val == 1U) { // kRegTrigDma
        if (!(gDropDsi1DbvDone && idx == 1 && h.fifo[0] == 0xC0390003U))
            h.regs[0x110U / 4U] |= 1U; // kIntrCmdDmaDone
        if (idx == 0) {
            ++gDsi0WrCount;
            const uint32_t w0 = h.fifo[0], w1 = h.fifo[1], len = h.regs[0x048U / 4U];
            gDcsLog.push_back({w0, w1, len});
            if (w0 == 0x80150053U) gPanelWrOn = false;
            else if (w0 == 0x80152453U) {
                gPanelWrOn = true;
                if (gCloseOnEnable) gaokun_backlight_set_lid(true);
                if (gSleepOnEnable)
                    assert(sendBrightness(IOService::gLastRegistered, 0, 500) == kIOReturnSuccess);
            } else if (w0 == 0xC0390003U && (w1 & 0xFFU) == 0x51U) {
                gPanelDbv = int(((w1 >> 8) & 0xFU) << 8 | ((w1 >> 16) & 0xFFU));
            }
        }
    }
}

static IOReturn sendBrightness(IOService *svc, int32_t level, uint32_t fadeMs = 0) {
    auto *dict = OSDictionary::withCapacity(2);
    auto *b = OSNumber::withNumber(static_cast<uint64_t>(uint32_t(level)), 32);
    dict->setObject("brightness", b);
    if (fadeMs > 0) {
        auto *fp = OSNumber::withNumber((uint64_t(fadeMs) << 16) / 1000ULL, 32);
        dict->setObject("FadePeriod", fp);
        fp->release();
    }
    IOReturn r = svc->setProperties(dict);
    b->release();
    dict->release();
    return r;
}

static void fireAllReady() {
    bool any = true;
    while (any) {
        any = false;
        for (auto *t : IOTimerEventSource::all) {
            if (t->armed && t->delayUs <= 1U) {
                t->fire();
                any = true;
            }
        }
    }
}

static IOTimerEventSource *findArmedByDelayMs(uint32_t ms) {
    for (auto *t : IOTimerEventSource::all) {
        if (t->armed && t->delayUs == uint64_t(ms) * 1000ULL) return t;
    }
    return nullptr;
}

int main(int argc, char **argv) {
    const bool dmaTimeout = argc == 2 && !strcmp(argv[1], "--dma-timeout");
    gWithLease = dmaTimeout || (argc == 2 && !strcmp(argv[1], "--lease"));
    for (int i = 0; i < 2; ++i) {
        gHost[i].regs[0x000U / 4U] = 0x20040000U; // kRegHwVersion
        gHost[i].regs[0x004U / 4U] = 0x3U;        // ENABLE | VID_MODE_EN
        gHost[i].regs[0x008U / 4U] = 0x8U;        // video engine active
    }

    gaokun_backlight_probe();
    IOService *svc = IOService::gLastRegistered;
    assert(svc != nullptr);
    assert(gaokun_bl_is_off() == 0U);

    // 1. Set brightness to 1800, then verify normal display sleep and wake + perf callback.
    assert(sendBrightness(svc, 1800) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 1800 && gPanelWrOn && gaokun_bl_is_off() == 0U);
    assert(gPerfPanelOffEvents.empty());

    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 0 && !gPanelWrOn && gaokun_bl_is_off() == 1U);
    assert(gPerfPanelOffEvents.size() == 1 && gPerfPanelOffEvents.back() == true);

    assert(sendBrightness(svc, 1800) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 1800 && gPanelWrOn && gaokun_bl_is_off() == 0U);
    assert(gPerfPanelOffEvents.size() == 2 && gPerfPanelOffEvents.back() == false);

    // 2a. Partial DSI blank with a single transient busy precheck before WRCTRLD=0x00:
    // inline bounded retry recovers without failing or needing timer retry.
    gBusyAfterWrites = gDsi0WrCount + 1; // let DBV=0 succeed, inject 1 busy before WRCTRLD=0x00
    gBusyRemaining = 1;
    gaokun_backlight_set_lid(true);
    fireAllReady();
    assert(gDelayCalls >= 1U);
    assert(gPanelDbv == 0 && !gPanelWrOn && gaokun_bl_is_off() == 1U);
    assert(gPerfPanelOffEvents.size() == 3 && gPerfPanelOffEvents.back() == true);
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gPanelDbv == 1800 && gPanelWrOn && gaokun_bl_is_off() == 0U);
    assert(gPerfPanelOffEvents.size() == 4 && gPerfPanelOffEvents.back() == false);

    // 2b. KawaiiHachimi P1 repro: DBV=0 succeeds, then WRCTRLD=0x00 hits sustained busy
    // exceeding inline retries (4 polls). Panel DBV is 0, cached state must be invalidated,
    // retry timer armed, txFail stays 0, and reopening lid emits WRCTRLD=0x24 + DBV=1800!
    gBusyAfterWrites = gDsi0WrCount + 1; // let DBV=0 succeed, fail WRCTRLD with Busy
    gBusyRemaining = 4;
    const size_t logBefore = gDcsLog.size();
    gaokun_backlight_set_lid(true);
    fireAllReady();
    assert(gPanelDbv == 0);
    assert(gDcsLog.size() == logBefore + 1); // only DBV=0 went out before busy
    assert(findArmedByDelayMs(10U) != nullptr); // retryTimer armed for 10ms
    char stats[160] = {};
    gaokun_bl_stats(stats, sizeof(stats));
    assert(strstr(stats, "failed=0") != nullptr);

    // Reopen lid now (busy has cleared): MUST emit WRCTRLD=0x24 AND DBV=1800!
    const size_t logBeforeReopen = gDcsLog.size();
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gDcsLog.size() == logBeforeReopen + 2);
    assert(gDcsLog[logBeforeReopen].w0 == 0x80152453U);
    assert(gDcsLog[logBeforeReopen + 1].w0 == 0xC0390003U);
    assert(gPanelDbv == 1800 && gPanelWrOn && gaokun_bl_is_off() == 0U);
    // Subsequent brightness request MUST NOT return kIOReturnNotReady!
    assert(sendBrightness(svc, 2200) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 2200);

    // 2c. Sustained busy on blank while lid stays closed: retryTimer finishes blanking cleanly.
    gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyRemaining = 4;
    gaokun_backlight_set_lid(true);
    fireAllReady();
    IOTimerEventSource *retryT = findArmedByDelayMs(10U);
    assert(retryT != nullptr);
    retryT->fire();
    assert(gPanelDbv == 0 && !gPanelWrOn && gaokun_bl_is_off() == 1U);
    assert(gPerfPanelOffEvents.back() == true);
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gPanelDbv == 2200 && gPanelWrOn && gaokun_bl_is_off() == 0U);
    assert(gPerfPanelOffEvents.back() == false);

    // 3. KawaiiHachimi P2 repro: closing mid-fade (1800 -> 0 over 100ms, close at 50ms -> ~900)
    // and reopening after deadline MUST keep panel at 0, NOT restore 900!
    assert(sendBrightness(svc, 1800) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 1800);
    gNowNs = 1000ULL * NSEC_PER_MSEC;
    assert(sendBrightness(svc, 0, 100U) == kIOReturnSuccess);
    fireAllReady();
    gNowNs += 50ULL * NSEC_PER_MSEC;
    IOTimerEventSource *fadeT = findArmedByDelayMs(16U);
    assert(fadeT != nullptr);
    fadeT->fire();
    assert(gPanelDbv > 800 && gPanelDbv < 1000); // mid-fade ~900
    gaokun_backlight_set_lid(true);
    fireAllReady();
    assert(gDelayCalls >= 1U);
    assert(gPanelDbv == 0 && !gPanelWrOn && gaokun_bl_is_off() == 1U);
    assert(findArmedByDelayMs(16U) == nullptr); // fade cancelled
    gNowNs += 150ULL * NSEC_PER_MSEC;
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gPanelDbv == 0 && !gPanelWrOn && gaokun_bl_is_off() == 1U);

    // A second timed display-sleep request can arrive just after reopen.
    // With both fade endpoints blank it must not enable WRCTRLD, wake the
    // performance policy, or schedule more fade steps.
    const size_t blankWrites = gDcsLog.size();
    const size_t blankEvents = gPerfPanelOffEvents.size();
    assert(sendBrightness(svc, 0, 500U) == kIOReturnSuccess);
    fireAllReady();
    assert(gDcsLog.size() == blankWrites);
    assert(gPerfPanelOffEvents.size() == blankEvents);
    assert(gPanelDbv == 0 && !gPanelWrOn && gaokun_bl_is_off() == 1U);
    assert(findArmedByDelayMs(16U) == nullptr);

    // If wake enabled WRCTRLD but DBV was busy, the cached level is still
    // zero. Another blank must repair the partial wake and cancel its retry.
    gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyRemaining = 4;
    assert(sendBrightness(svc, 1800) == kIOReturnSuccess);
    fireAllReady();
    retryT = findArmedByDelayMs(10U);
    assert(retryT && gPanelWrOn && gPanelDbv == 0);
    assert(sendBrightness(svc, 0, 500U) == kIOReturnSuccess);
    fireAllReady();
    assert(!retryT->fire() && findArmedByDelayMs(16U) == nullptr);
    assert(!gPanelWrOn && gPanelDbv == 0 && gaokun_bl_is_off() == 1U);
    assert(gPerfPanelOffEvents.size() == blankEvents);

    // Reverse mid-fade: 0 -> 1800 over 100ms, close at 50ms (~900), reopen -> restores 1800!
    assert(sendBrightness(svc, 1800, 100U) == kIOReturnSuccess);
    fireAllReady();
    gNowNs += 50ULL * NSEC_PER_MSEC;
    fadeT = findArmedByDelayMs(16U);
    assert(fadeT != nullptr);
    fadeT->fire();
    assert(gPanelDbv > 800 && gPanelDbv < 1000);
    gaokun_backlight_set_lid(true);
    fireAllReady();
    assert(gPanelDbv == 0 && !gPanelWrOn);
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gPanelDbv == 1800 && gPanelWrOn && gaokun_bl_is_off() == 0U);

    // Both edges arrive before the lid timer runs. The final open state wins.
    const size_t beforeCycle = gDcsLog.size();
    gaokun_backlight_set_lid(true);
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gDcsLog.size() == beforeCycle && gPanelWrOn && gPanelDbv == 1800);

    // A new target while closed stays dark. On reopen the last of 4x4
    // prechecks clears busy. Only the completed wake may report panel-on.
    gaokun_backlight_set_lid(true);
    fireAllReady();
    assert(sendBrightness(svc, 2100, 500U) == kIOReturnSuccess);
    fireAllReady();
    assert(!gPanelWrOn && gPanelDbv == 0 && !findArmedByDelayMs(16U));
    gBusyAfterWrites = gDsi0WrCount;
    gBusyRemaining = 15;
    gaokun_backlight_set_lid(false);
    fireAllReady();
    for (unsigned i = 0; i < 3; ++i) {
        assert(!gPanelWrOn && gaokun_bl_is_off() && gPerfPanelOffEvents.back());
        retryT = findArmedByDelayMs(10U);
        assert(retryT && retryT->fire());
    }
    assert(!findArmedByDelayMs(10U) && !gPerfPanelOffEvents.back());
    assert(gPanelWrOn && gPanelDbv == 2100 && !gaokun_bl_is_off());

    // Reopen is due first, but a display-sleep request has already been posted.
    gaokun_backlight_set_lid(true);
    fireAllReady();
    gaokun_backlight_set_lid(false);
    IOTimerEventSource *lidT = nullptr;
    for (auto *t : IOTimerEventSource::all)
        if (t->armed && t->delayUs == 1U) lidT = t;
    assert(lidT && !gPanelWrOn && !gPanelDbv);
    const size_t beforeWake = gDcsLog.size();
    const size_t beforePerf = gPerfPanelOffEvents.size();
    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    assert(lidT->fire());
    fireAllReady();
    assert(gDcsLog.size() == beforeWake && gPerfPanelOffEvents.size() == beforePerf);
    assert(!gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
    assert(sendBrightness(svc, 2100) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelWrOn && gPanelDbv == 2100 && !gaokun_bl_is_off());

    // A queued sleep supersedes an old slider callback, even if the fade timer runs first.
    assert(sendBrightness(svc, 1000, 100) == kIOReturnSuccess);
    fireAllReady();
    fadeT = findArmedByDelayMs(16);
    gNowNs += 50 * NSEC_PER_MSEC;
    const size_t dragPackets = gDcsLog.size();
    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    assert(fadeT && fadeT->fire() && gDcsLog.size() == dragPackets);
    fireAllReady();
    assert(!gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());

    // A queued sleep must also win against a partially completed wake retry.
    gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyRemaining = 4;
    assert(sendBrightness(svc, 1800) == kIOReturnSuccess);
    fireAllReady();
    retryT = findArmedByDelayMs(10);
    assert(retryT && gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
    const size_t wakeEvents = gPerfPanelOffEvents.size();
    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    assert(retryT->fire() && !gPanelDbv);
    fireAllReady();
    assert(!gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
    assert(gPerfPanelOffEvents.size() == wakeEvents);
    assert(sendBrightness(svc, 2100) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelWrOn && gPanelDbv == 2100);

    // A long busy window must recover on the existing timer without another
    // lid edge. Alternate lid/brightness wake and busy before/after WRCTRLD.
    auto advance = [](unsigned ms) {
        auto *timer = findArmedByDelayMs(ms);
        if (!timer) fprintf(stderr, "missing %u ms retry, DBV=%d off=%u\n", ms, gPanelDbv, gaokun_bl_is_off());
        assert(timer);
        gNowNs += uint64_t(ms) * NSEC_PER_MSEC;
        assert(timer->fire());
    };
    auto idle = [] {
        for (auto *t : IOTimerEventSource::all) assert(!t->armed);
    };
    auto exhaustFast = [&] {
        for (unsigned i = 0; i < 3; ++i) advance(10);
    };
    if (dmaTimeout) {
        // Initial submit through the first deferred attempt all contend
        // with the panel worker. No DSI wait or transfer may occur yet.
        gaokun_backlight_set_lid(true);
        fireAllReady();
        const size_t packets = gDcsLog.size(), events = gPerfPanelOffEvents.size();
        const unsigned delays = gDelayCalls;
        denyTryLock = true;
        gaokun_backlight_set_lid(false);
        fireAllReady();
        exhaustFast();
        advance(50);
        assert(gDcsLog.size() == packets && gDelayCalls == delays && gaokun_bl_is_off());
        denyTryLock = false;
        // DSI0 saw both writes, but DSI1 only acknowledges WRCTRLD.
        // A half-finished DBV must not commit panel-on or retry a hard fault.
        gDropDsi1DbvDone = true;
        advance(100);
        idle();
        assert(gDcsLog.size() == packets + 2 && gPanelWrOn && gPanelDbv == 2100);
        assert(gDelayCalls == delays + 1 + 500); // WRCTRLD done, DBV 50 ms / 100 us
        assert(gaokun_bl_is_off() && gPerfPanelOffEvents.size() == events);
        assert(sendBrightness(svc, 1200) == kIOReturnNotReady);
        gaokun_bl_stats(stats, sizeof(stats));
        assert(strstr(stats, "failed=1") != nullptr);
        puts("PASS generated backlight ASan/UBSan paired wake & DSI1 DBV timeout");
        return 0;
    }
    for (unsigned ms = 75; ms <= 500; ++ms) {
        if (ms & 1) gaokun_backlight_set_lid(true);
        else assert(sendBrightness(svc, 0) == kIOReturnSuccess);
        fireAllReady();
        assert(!gPanelDbv && !gPanelWrOn && gaokun_bl_is_off());
        const size_t events = gPerfPanelOffEvents.size();
        const size_t writes = gDcsLog.size();
        gBusyAfterWrites = gDsi0WrCount + int((ms >> 1) & 1);
        gBusyUntilNs = gNowNs + uint64_t(ms) * NSEC_PER_MSEC;
        if (ms & 1) gaokun_backlight_set_lid(false);
        else assert(sendBrightness(svc, 2100) == kIOReturnSuccess);
        fireAllReady();
        exhaustFast();
        const unsigned delays = gDelayCalls;
        for (unsigned delay : {50U, 100U, 150U, 200U}) {
            assert(!gPanelDbv && gaokun_bl_is_off() && gPerfPanelOffEvents.size() == events);
            advance(delay);
            if (gNowNs >= gBusyUntilNs) break;
            assert(gDelayCalls == delays); // no busy wait on the deferred path
        }
        assert(gPanelWrOn && gPanelDbv == 2100 && !gaokun_bl_is_off());
        assert(gPerfPanelOffEvents.size() == events + 1 && !gPerfPanelOffEvents.back());
        assert(gDcsLog.size() == writes + 2); // no duplicate WRCTRLD
        idle();
    }

    // No extra retries for a visible slider update, for blank, or for a
    // partial blank. Once reopened, DBV=0 is evidence even if off never flipped.
    gBusyAfterWrites = -1;
    gBusyRemaining = 16;
    assert(sendBrightness(svc, 2300) == kIOReturnSuccess);
    fireAllReady();
    exhaustFast();
    idle();
    assert(gPanelDbv == 2100);
    gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyRemaining = 16;
    gaokun_backlight_set_lid(true);
    fireAllReady();
    exhaustFast();
    idle();
    assert(!gPanelDbv && gPanelWrOn && !gaokun_bl_is_off());
    gBusyRemaining = 16;
    gaokun_backlight_set_lid(false);
    fireAllReady();
    exhaustFast();
    advance(50);
    assert(gPanelDbv == 2300 && gPanelWrOn);
    idle();

    auto pendingReopen = [&] {
        gaokun_backlight_set_lid(true);
        fireAllReady();
        gBusyRemaining = 16;
        gaokun_backlight_set_lid(false);
        fireAllReady();
        exhaustFast();
        assert(!gPanelDbv && !gPanelWrOn && gaokun_bl_is_off());
    };
    pendingReopen();
    const size_t pendingEvents = gPerfPanelOffEvents.size();
    assert(sendBrightness(svc, 0, 500) == kIOReturnSuccess);
    advance(50); // delayed retry wins timer ordering, sleep must still win
    fireAllReady();
    assert(!gPanelDbv && !gPanelWrOn && gPerfPanelOffEvents.size() == pendingEvents);
    idle();
    assert(sendBrightness(svc, 2300) == kIOReturnSuccess);
    fireAllReady();
    pendingReopen();
    const size_t beforeRetarget = gDcsLog.size();
    assert(sendBrightness(svc, 1700) == kIOReturnSuccess);
    advance(50);
    assert(gDcsLog.size() == beforeRetarget);
    fireAllReady();
    assert(gPanelDbv == 1700 && gPanelWrOn);
    idle();

    pendingReopen();
    gaokun_backlight_set_lid(true);
    advance(50);
    fireAllReady();
    assert(!gPanelDbv && !gPanelWrOn && gaokun_bl_is_off());
    idle();
    gaokun_backlight_set_lid(false);
    fireAllReady();
    pendingReopen();
    gCloseOnEnable = true;
    advance(50); // real close between the two packets
    gCloseOnEnable = false;
    assert(!gPanelDbv && gaokun_bl_is_off());
    fireAllReady();
    assert(!gPanelWrOn && !gPanelDbv);
    idle();
    gaokun_backlight_set_lid(false);
    fireAllReady();

    pendingReopen();
    gSleepNs += 920 * NSEC_PER_MSEC; // exactly 1 s since the first busy
    advance(50);
    idle();
    assert(!gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
    assert(sendBrightness(svc, 1700) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 1700 && gPanelWrOn);
    pendingReopen();
    gBusyUntilNs = gNowNs + 5000 * NSEC_PER_MSEC;
    for (unsigned delay : {50U, 100U, 150U, 200U}) advance(delay);
    idle();
    assert(!gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
    gBusyUntilNs = 0;
    assert(sendBrightness(svc, 2100) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 2100 && gPanelWrOn);

    // The old wake must stop between WRCTRLD and DBV even when sleep
    // arrives inside the initial submit or one of the short callbacks.
    for (unsigned attempt : {1U, 2U, 3U, 4U, 0U}) {
        gaokun_backlight_set_lid(true);
        fireAllReady();
        assert(!gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
        const size_t packets = gDcsLog.size(), events = gPerfPanelOffEvents.size();
        gBusyRemaining = 4 * attempt;
        gSleepOnEnable = true;
        gaokun_backlight_set_lid(false);
        fireAllReady();
        for (unsigned i = 0; i < attempt; ++i) advance(i < 3 ? 10 : 50);
        gSleepOnEnable = false;
        if (gPanelDbv || gPerfPanelOffEvents.size() != events)
            fprintf(stderr, "stale wake at attempt %u, DBV=%d off=%u\n", attempt, gPanelDbv, gaokun_bl_is_off());
        assert(!gPanelDbv && gaokun_bl_is_off() && gPerfPanelOffEvents.size() == events);
        fireAllReady();
        // Only enable, zero DBV and disable. Never send the obsolete positive DBV.
        assert(gDcsLog.size() == packets + 3 && gDcsLog[packets].w0 == 0x80152453U);
        assert(gDcsLog[packets + 1].w0 == 0xC0390003U && gDcsLog[packets + 1].w1 == 0xff000051U);
        assert(gDcsLog[packets + 2].w0 == 0x80150053U && !gPanelWrOn && !gPanelDbv);
        assert(gPerfPanelOffEvents.size() == events);
        idle();
        assert(sendBrightness(svc, 2100) == kIOReturnSuccess);
        fireAllReady();
        assert(gPanelWrOn && gPanelDbv == 2100 && !gaokun_bl_is_off());
    }

    // DBV=0 completed but WRCTRLD-off is busy. A second timed sleep must
    // finish blanking without first writing the old visible slider value.
    const size_t partialEvents = gPerfPanelOffEvents.size();
    gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyRemaining = 4;
    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    fireAllReady();
    retryT = findArmedByDelayMs(10);
    assert(retryT && !gPanelDbv && gPanelWrOn && !gaokun_bl_is_off());
    assert(gPerfPanelOffEvents.size() == partialEvents);
    const size_t afterZero = gDcsLog.size();
    assert(sendBrightness(svc, 0, 500) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 0 && !gPanelWrOn && gaokun_bl_is_off());
    assert(!retryT->fire() && !findArmedByDelayMs(16));
    assert(gDcsLog.size() == afterZero + 2);
    assert(gDcsLog[afterZero].w1 == gaokun_bl::payload(0));
    assert(gDcsLog[afterZero + 1].w0 == 0x80150053U);
    assert(gPerfPanelOffEvents.size() == partialEvents + 1 && gPerfPanelOffEvents.back());

    // Sysctl 0 is the dimmest visible setting. Only CoreBrightness 0 blanks.
    assert(gaokun_backlight_get_percent() == -1);
    assert(gaokun_backlight_set_percent(-1) == -1 && gaokun_backlight_set_percent(101) == -1);
    assert(gaokun_backlight_set_percent(0) == 0);
    fireAllReady();
    assert(gPanelWrOn && gPanelDbv == int(gaokun_bl::floor) && !gaokun_bl_is_off());
    assert(gaokun_backlight_get_percent() == 0);
    assert(gaokun_backlight_set_percent(100) == 0);
    fireAllReady();
    assert(gPanelDbv == int(gaokun_bl::ceiling) && gaokun_backlight_get_percent() == 100);

    // Busy before DBV=0 leaves the old value visible. A timed replacement
    // must still fade from that value, never jump straight to black.
    gBusyAfterWrites = gDsi0WrCount;
    gBusyRemaining = 4;
    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    fireAllReady();
    assert(findArmedByDelayMs(10) && gPanelDbv == int(gaokun_bl::ceiling));
    assert(sendBrightness(svc, 0, 500) == kIOReturnSuccess);
    fireAllReady();
    fadeT = findArmedByDelayMs(16);
    assert(fadeT && gPanelDbv == int(gaokun_bl::ceiling) && !findArmedByDelayMs(10));
    gNowNs += 250 * NSEC_PER_MSEC;
    assert(fadeT->fire() && gPanelDbv == 2048 && !gaokun_bl_is_off());

    // Once DBV=0 succeeds, a timed wake starts at the visible floor even
    // when the companion WRCTRLD-off never finished.
    gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyRemaining = 4;
    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    fireAllReady();
    assert(!gPanelDbv && gPanelWrOn && findArmedByDelayMs(10));
    assert(sendBrightness(svc, 1800, 500) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == int(gaokun_bl::floor) && !findArmedByDelayMs(10));
    gNowNs += 250 * NSEC_PER_MSEC;
    assert(fadeT->fire() && gPanelDbv == 900);
    gNowNs += 250 * NSEC_PER_MSEC;
    assert(fadeT->fire() && gPanelDbv == 1800 && !fadeT->armed);

    // Reopen updates the lid flag before its timer runs. A same-value
    // slider request serviced first must restore the effective brightness.
    gaokun_backlight_set_lid(true);
    fireAllReady();
    assert(!gPanelDbv && !gPanelWrOn && gaokun_bl_is_off());
    gaokun_backlight_set_lid(false);
    assert(lidT->armed && sendBrightness(svc, 1800) == kIOReturnSuccess);
    for (auto *t : IOTimerEventSource::all)
        if (t != lidT && t->armed && t->delayUs == 1U) t->fire();
    assert(gPanelWrOn && gPanelDbv == 1800 && !gaokun_bl_is_off());
    const size_t afterRestore = gDcsLog.size();
    const size_t restoredEvents = gPerfPanelOffEvents.size();
    assert(lidT->fire() && gDcsLog.size() == afterRestore);
    assert(gPerfPanelOffEvents.size() == restoredEvents && !gPerfPanelOffEvents.back());

    // The fade callback can observe a closed lid before the lid timer.
    // Delay that timer past reopen and service any outstanding retry/fade
    // first. Neither callback may restore a sample from the old sleep fade.
    for (int busy : {4, 0}) {
        assert(sendBrightness(svc, 0, 5000) == kIOReturnSuccess);
        fireAllReady();
        gNowNs += 1250 * NSEC_PER_MSEC;
        const size_t beforeClose = gPerfPanelOffEvents.size();
        gBusyAfterWrites = gDsi0WrCount + 1;
        gBusyRemaining = busy;
        gaokun_backlight_set_lid(true);
        assert(lidT->armed && fadeT->fire() && !gPanelDbv);
        assert(gPanelWrOn == (busy != 0) && retryT->armed == (busy != 0));
        const size_t afterBlank = gDcsLog.size();
        gNowNs += 500 * NSEC_PER_MSEC;
        gaokun_backlight_set_lid(false);
        if (busy) assert(retryT->fire());
        if (fadeT->armed) fadeT->fire();
        for (size_t i = afterBlank; i < gDcsLog.size(); ++i) {
            const auto &p = gDcsLog[i];
            const bool blankPacket = p.w0 == 0x80150053U ||
                (p.w0 == 0xC0390003U && p.w1 == gaokun_bl::payload(0));
            if (!blankPacket)
                fprintf(stderr, "sleep replay busy=%d packet=%08x %08x final_dbv=%d\n",
                        busy, p.w0, p.w1, gPanelDbv);
            assert(blankPacket);
        }
        assert(!gPanelDbv && !gPanelWrOn && gaokun_bl_is_off() && !fadeT->armed);
        const size_t settled = gDcsLog.size();
        assert(lidT->fire() && gDcsLog.size() == settled);
        assert(gPerfPanelOffEvents.size() == beforeClose + 1 && gPerfPanelOffEvents.back());
        assert(sendBrightness(svc, 1800) == kIOReturnSuccess);
        fireAllReady();
        assert(gPanelDbv == 1800 && gPanelWrOn && !gaokun_bl_is_off());
    }

    // A retry can be the first callback to see closure instead. Preserve
    // the final wake target, cancel the already armed fade and stay dark.
    assert(sendBrightness(svc, 3000, 5000) == kIOReturnSuccess);
    fireAllReady();
    gNowNs += 1250 * NSEC_PER_MSEC;
    gBusyAfterWrites = gDsi0WrCount;
    gBusyRemaining = 4;
    assert(fadeT->fire() && fadeT->armed && retryT->armed && gPanelDbv == 1800);
    gaokun_backlight_set_lid(true);
    gNowNs += 10 * NSEC_PER_MSEC;
    assert(retryT->fire() && lidT->armed);
    assert(!fadeT->armed && !gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
    assert(gaokun_backlight_get_percent() == gaokun_bl::levelToPercent(3000));
    gNowNs += 500 * NSEC_PER_MSEC;
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gPanelWrOn && gPanelDbv == 3000 && !gaokun_bl_is_off());

    // Exhaust 4 x 4 prechecks after WRCTRLD-on. Do not report a wake,
    // spin indefinitely or latch a hard fault. A new request may recover.
    gaokun_backlight_set_lid(true);
    fireAllReady();
    const size_t beforeBusyWake = gDcsLog.size();
    const size_t beforeBusyEvents = gPerfPanelOffEvents.size();
    gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyRemaining = 16;
    gaokun_backlight_set_lid(false);
    fireAllReady();
    for (int n = 0; n < 3; ++n) {
        gNowNs += 10 * NSEC_PER_MSEC;
        assert(retryT->fire() && !gPanelDbv && gaokun_bl_is_off());
    }
    // With a confirmed blank, exhaust the four one-shot wake attempts too.
    assert(!gBusyRemaining && !fadeT->armed && gPanelWrOn);
    gBusyRemaining = 4;
    for (unsigned delay : {50U, 100U, 150U, 200U}) {
        advance(delay);
        assert(!gPanelDbv && gaokun_bl_is_off() && gDcsLog.size() == beforeBusyWake + 1);
        assert(gPerfPanelOffEvents.size() == beforeBusyEvents);
    }
    assert(!retryT->armed && !fadeT->armed && !gBusyRemaining && gPanelWrOn);
    assert(gDcsLog.size() == beforeBusyWake + 1 && gDcsLog.back().w0 == 0x80152453U);
    assert(gPerfPanelOffEvents.size() == beforeBusyEvents);
    assert(sendBrightness(svc, 3000, 500) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == int(gaokun_bl::floor) && !gaokun_bl_is_off());
    gNowNs += 500 * NSEC_PER_MSEC;
    assert(fadeT->fire() && gPanelDbv == 3000 && !fadeT->armed);
    assert(gPerfPanelOffEvents.size() == beforeBusyEvents + 1 && !gPerfPanelOffEvents.back());

    // In the paired configuration, contention must defer without touching
    // DSI. A hard fault in that same wake must still latch and stop the timer.
    if (gWithLease) {
        pendingReopen();
        const size_t packets = gDcsLog.size(), events = gPerfPanelOffEvents.size();
        denyTryLock = true;
        advance(50);
        denyTryLock = false;
        assert(!gPanelWrOn && !gPanelDbv && gDcsLog.size() == packets);
        gInjectHardAckFault = true;
        advance(100);
        idle();
        assert(gDcsLog.size() == packets && gPerfPanelOffEvents.size() == events);
        assert(gaokun_bl_is_off() && sendBrightness(svc, 1200) == kIOReturnNotReady);
        gaokun_bl_stats(stats, sizeof(stats));
        assert(strstr(stats, "failed=1") != nullptr);
        puts("PASS generated backlight ASan/UBSan lease contention & deferred hard fault");
        return 0;
    }

    // 4. Genuine hard DSI fault latches txFail and blocks further requests.
    gInjectHardAckFault = true;
    assert(sendBrightness(svc, 1000) == kIOReturnSuccess);
    fireAllReady();
    assert(sendBrightness(svc, 1200) == kIOReturnNotReady);
    gaokun_bl_stats(stats, sizeof(stats));
    assert(strstr(stats, "failed=1") != nullptr);

    puts("PASS generated GaokunBacklight ASan/UBSan recovery & mid-fade suite");
    return 0;
}
""")
            exe = work / "test_bl"
            subprocess.run([
                "clang++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter",
                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                "-I", stubs, "-I", ROOT / "board/gaokun3/native",
                gen / "GaokunBacklightTest.cpp", harness, "-o", exe,
            ], check=True)
            subprocess.run([exe], check=True)
            subprocess.run([exe, "--lease"], check=True)
            subprocess.run([exe, "--dma-timeout"], check=True)

    def test_generated_ec_recovery_and_lid_optout_under_asan(self):
        if not (board_drivers.R35 / ".git").exists():
            self.skipTest("pinned Gaokun3-UniXNU checkout not fetched in this offline tree")
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            stubs = work / "stubs"
            write_stubs(stubs)
            gen = work / "gen"
            gen.mkdir()
            board_drivers.prepare(gen)

            ec_src = (gen / "GaokunEcBattery.cpp").read_text()
            rd_orig = (
                '  static inline uint32_t rd32(volatile uint32_t *base, uint32_t off) {\n'
                '    uint32_t v = base[off >> 2];\n'
                '    __asm__ volatile("dsb ld" ::: "memory");\n'
                '    return v;\n'
                '  }'
            )
            wr_orig = (
                '  static inline void wr32(volatile uint32_t *base, uint32_t off, uint32_t v) {\n'
                '    __asm__ volatile("dsb st" ::: "memory");\n'
                '    base[off >> 2] = v;\n'
                '  }'
            )
            self.assertIn(rd_orig, ec_src)
            self.assertIn(wr_orig, ec_src)
            ec_src = ec_src.replace(
                rd_orig,
                '  static uint32_t rd32(volatile uint32_t *base, uint32_t off);',
                1,
            ).replace(
                wr_orig,
                '  static void wr32(volatile uint32_t *base, uint32_t off, uint32_t v);',
                1,
            )
            # Define out-of-line forwarding inside the TU right after struct EcI2c.
            marker = "struct EcSnapshot {"
            self.assertIn(marker, ec_src)
            ec_src = ec_src.replace(
                marker,
                'extern "C" uint32_t mock_ec_rd32(volatile uint32_t *, uint32_t);\n'
                'extern "C" void mock_ec_wr32(volatile uint32_t *, uint32_t, uint32_t);\n'
                'uint32_t EcI2c::rd32(volatile uint32_t *b, uint32_t o) { return mock_ec_rd32(b, o); }\n'
                'void EcI2c::wr32(volatile uint32_t *b, uint32_t o, uint32_t v) { mock_ec_wr32(b, o, v); }\n'
                + marker,
                1,
            )
            (gen / "GaokunEcTest.cpp").write_text(ec_src)

            harness = work / "harness_ec.cpp"
            harness.write_text(r"""
#include <assert.h>
#include <atomic>
#include <chrono>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <thread>
#include <vector>
#include <libkern/c++/OSArray.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include "GaokunThermalMap.h"

kmod_info_t g_kernel_kmod_info = {"test"};
extern "C" void gaokun_ec_battery_probe(void);
extern "C" uint32_t gaokun_ec_is_lid_closed(void);
extern "C" void gaokun_ec_stats(char *s, size_t n);
extern "C" uint32_t gaokun_ec_lid_recheck_ms(void);
extern "C" int gaokun_pack_read(char *, size_t);
extern "C" bool gaokun_ec_battery_telemetry(int *, bool *, unsigned *, int *, unsigned *, bool *, bool *);
extern "C" uint32_t gaokun_ec_ntc_telemetry(int16_t outDeciC[20], int16_t *outMaxDeciC, int16_t *outMedianDeciC);
extern "C" int gaokun_ec_set_charge_limit(uint8_t endPct);
extern "C" bool gaokun_ec_smart_charge_state(bool *enabled, uint8_t *startPct, uint8_t *endPct, bool *verified);
extern "C" void gaokun_ec_bus_stats(uint32_t *txCount, uint32_t *txErrs, uint32_t *paceWaits, uint32_t *paceTopups);
extern "C" void gaokun_ec_static_init(void) __asm__("__GLOBAL__sub_I_GaokunEcBattery.cpp");
void gaokun_ec_static_init(void) {}

static std::atomic<uint64_t> gNowNs{10000000ULL};
uint64_t mach_absolute_time(void) { return gNowNs.load(std::memory_order_relaxed); }
static uint64_t gSleepNs = 0;
uint64_t mach_continuous_time(void) { return mach_absolute_time() + gSleepNs; }

static uint32_t gBootLidArg = 1U;
static uint32_t gBootSmartChgArg = 0U;
bool PE_parse_boot_argn(const char *arg, void *out, int len) {
    if (!strcmp(arg, "gaokun-ec") && len >= 4) { *(uint32_t *)out = 1U; return true; }
    if (!strcmp(arg, "gaokun-ec-info") && len >= 4) { *(uint32_t *)out = 1U; return true; }
    if (!strcmp(arg, "gaokun-lid") && len >= 4) { *(uint32_t *)out = gBootLidArg; return true; }
    if (!strcmp(arg, "gk-smart-chg") && len >= 4 && gBootSmartChgArg != 0U) {
        *(uint32_t *)out = gBootSmartChgArg; return true;
    }
    return false;
}

static std::vector<bool> gBacklightLidEvents;
extern "C" void gaokun_backlight_set_lid(bool closed) {
    gBacklightLidEvents.push_back(closed);
}

enum class BatMode { ProfileA, ProfileB, Absent, InvalidVoltage };
struct StopLoop {};
struct LidSample {
    bool err;
    uint8_t val;
    BatMode mode = BatMode::ProfileA;
    unsigned edges = 0;
    unsigned delay = 250;
};
static std::vector<LidSample> gLidFeed;
static bool gCheckGaps = false;
static size_t gLidConsumed = 0;
static BatMode gBatMode = BatMode::ProfileA;
static std::vector<unsigned> gPollSleeps;
static bool gSawFaultClearedAll = false;
static bool gSawFaultStageAndClosedTouch = false;
static bool gSawFaultClearedEstimate = false;
static bool gSawAbsentClearedAll = false;
static bool gSawInvalidClearedAll = false;
static bool gConcurrentMode = false;
static bool gIdentityNtcMode = false;
static bool gNtcInvalidStatusMode = false;
static bool gCellVoltageMode = false;
static bool gBatteryTtlStallMode = false;
static unsigned gInfoReads = 0;
static bool gIdentityCacheMode = false;
static unsigned gSerialReads = 0, gVendorReads = 0, gModelReads = 0;
static bool gBatteryTtlSawFresh30s = false;
static bool gBatteryTtlSawExpired = false;
static bool gBatteryTtlSawStillStale = false;
static bool gBatteryTtlSawRecovered = false;
static uint16_t gMockPackMv = 8463U;
static uint16_t gMockCell0Mv = 4233U;
static uint16_t gMockCell1Mv = 4230U;
static bool gMockFailCellRead = false;
static bool gCellSawValidDischarge = false;
static bool gCellSawSkewOmitted = false;
static bool gCellSawErrFailOpen = false;
static bool gCellSawValidCharge = false;
static bool gCellSawAbsentCleared = false;
static bool gSmartChargeMode = false;
static const char *gSmartChargeSubMode = nullptr;
static uint8_t gSmartChgE4[4] = {0x01U, 0x48U, 0x5FU, 0x64U};
static uint8_t gPendingE3Mode = 0x01U;
static bool gSawForbiddenE5E6 = false;
static uint32_t gSmartChgE3Writes = 0U;
static uint32_t gSmartChgE4Reads = 0U;
static uint64_t gFailE4ReadMask = 0ULL;
static uint64_t gFailE3WriteMask = 0ULL;
static bool gFailAllE3Writes = false;
static bool gFailAllE4Reads = false;
static uint32_t gMutateE4DelayOnReadIdx = UINT32_MAX;
static uint32_t gSupersedeOnE3WriteIdx = UINT32_MAX;
static uint8_t gSupersedeTargetPct = 70U;
static uint32_t gTxWordIdx = 0U;
static uint32_t gRxWordIdx = 0U;
static uint32_t gRespWords[2] = {};
static uint32_t gRespWordCount = 1U;
static bool gSmartChgSaw80 = false;
static bool gSmartChgSaw100 = false;
static bool gSmartChgSawMidCheck = false;
static bool gSawNtcFaultCleared = false;
static std::atomic<uint64_t> ntcReads{0};
static bool gSawHotNtcSweep = false;
static bool gSawNtcClearedOnInvalidStatus = false;
static gaokun::thermal::PressureGovernor gNtcGov{};
static gaokun::thermal::IopmThermalNotifier gNtcIopm{};

static thread_continue_t gThreadFn = nullptr;
static void *gThreadArg = nullptr;
thread_t current_thread(void) { return nullptr; }
void thread_set_thread_name(thread_t, const char *) {}
kern_return_t kernel_thread_start(thread_continue_t fn, void *param, thread_t *out) {
    gThreadFn = fn; gThreadArg = param; if (out) *out = reinterpret_cast<thread_t>(1);
    return KERN_SUCCESS;
}
void thread_deallocate(thread_t) {}
void thread_terminate(thread_t) { assert(false && "EC worker must not terminate on transient errors"); }

static void assertNoSyntheticKeys(IOPMPowerSource *bat) {
    assert(bat->properties->getObject("DesignCycleCount") == nullptr);
    assert(bat->properties->getObject("DesignCycleCount9C") == nullptr);
    assert(bat->properties->getObject("Serial") == nullptr);
    assert(bat->properties->getObject("DeviceName") == nullptr);
    assert(bat->properties->getObject("BatteryHealth") == nullptr);
    assert(bat->properties->getObject("PermanentFailureStatus") == nullptr);
    assert(bat->properties->getObject("BatteryPackCount") == nullptr);
    if (auto *bd = dynamic_cast<OSDictionary *>(bat->properties->getObject("BatteryData"))) {
        assert(bd->getObject("PermanentFailureStatus") == nullptr);
        assert(bd->getObject("BatteryHealthMetric") == nullptr);
    }
}

static void assertMeasurementsCleared(IOPMPowerSource *bat) {
    assert(bat->properties->getObject("AppleRawBatteryVoltage") == nullptr);
    assert(bat->properties->getObject("AppleRawCurrentCapacity") == nullptr);
    assert(bat->properties->getObject("AppleRawMaxCapacity") == nullptr);
    assert(bat->properties->getObject("NominalChargeCapacity") == nullptr);
    assert(bat->properties->getObject("DesignCapacity") == nullptr);
    assert(bat->properties->getObject("MaximumCapacityPercent") == nullptr);
    assert(bat->properties->getObject("InstantAmperage") == nullptr);
    assert(bat->properties->getObject("BatteryData") == nullptr);
    assert(bat->properties->getObject("GaokunBatteryDeciC") == nullptr);
    assert(bat->properties->getObject("Temperature") == nullptr);
    assert(bat->properties->getObject("Manufacturer") == nullptr);
    assert(bat->properties->getObject("DeviceName") == nullptr);
    assert(bat->properties->getObject("Serial") == nullptr);
    assert(bat->properties->getObject("BatterySerialNumber") == nullptr);
    assert(bat->properties->getObject("CycleCount") == nullptr);
    auto *tv = dynamic_cast<OSBoolean *>(bat->properties->getObject("GaokunBatteryTempValid"));
    assert(tv != nullptr && !tv->getValue());
    assert(bat->timeRem == 0xffffU);
    int t = 0, ma = 0;
    bool tvOut = true, ac = true, chg = true;
    unsigned mv = 0, pct = 0;
    assert(!gaokun_ec_battery_telemetry(&t, &tvOut, &mv, &ma, &pct, &ac, &chg));
}

void IODelay(unsigned us) { gNowNs.fetch_add(uint64_t(us) * 1000ULL, std::memory_order_relaxed); }
void IOSleep(unsigned ms) {
    gNowNs.fetch_add(uint64_t(ms) * 1000000ULL, std::memory_order_relaxed);
    if (ms <= 3U) return; // ignore 3ms EC pacing sleep
    if (gCheckGaps) {
        gPollSleeps.push_back(ms);
        const auto &sample = gLidFeed.at(gLidConsumed - 1);
        assert(ms == sample.delay);
        if (gBacklightLidEvents.size() != sample.edges)
            fprintf(stderr, "lid poll %zu: expected %u backlight edges, got %zu\n",
                    gLidConsumed, sample.edges, gBacklightLidEvents.size());
        assert(gBacklightLidEvents.size() == sample.edges);
        assert(IOService::gRootDomain.notifications.size() == sample.edges);
        assert(gaokun_ec_is_lid_closed() == (sample.edges & 1U));
        if (sample.edges & 1U) {
            const bool opening = !sample.err && (sample.val & 2U);
            assert(gaokun_ec_lid_recheck_ms() == (opening ? 16U : 125U));
        }
        if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
        return;
    }
    if (gIdentityCacheMode) {
        auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
        assert(bat);
        auto checkString = [](OSDictionary *dict, const char *key, const char *expected) {
            auto *value = dict->getObject(key);
            if (!expected) { assert(!value); return; }
            auto *str = dynamic_cast<OSString *>(value);
            assert(str && str->str == expected);
        };
        const bool first = gLidConsumed == 1U;
        const bool retry = gLidConsumed >= 22U && gLidConsumed < 62U;
        const bool absent = gLidConsumed >= 62U && gLidConsumed < 82U;
        const bool blank = gLidConsumed >= 82U;
        const char *serial = first ? "A001" : retry ? "B002" : nullptr;
        const char *model = first ? "PACK-A" : retry ? "PACK-B" : nullptr;
        const char *vendor = first ? "VENDOR-A" : absent || blank ? nullptr : "VENDOR-B";
        // No extra identity reads on lid edges. Retry only failed fields at the
        // next scheduled poll. A successfully read blank is a cache hit too.
        const unsigned cold = first ? 1U : blank ? 3U : 2U;
        const unsigned attempts = cold + (gLidConsumed >= 22U ? 1U : 0U);
        assert(gInfoReads == cold && gVendorReads == cold);
        if (gSerialReads != attempts || gModelReads != attempts)
            fprintf(stderr, "identity poll=%zu serial=%u model=%u expected=%u\n",
                    gLidConsumed, gSerialReads, gModelReads, attempts);
        assert(gSerialReads == attempts && gModelReads == attempts);
        for (auto *dict : {bat->properties, bat->props}) {
            checkString(dict, "Manufacturer", vendor);
            checkString(dict, "DeviceName", model);
            checkString(dict, "Serial", serial);
            checkString(dict, "BatterySerialNumber", serial);
            auto *bd = dynamic_cast<OSDictionary *>(dict->getObject("BatteryData"));
            if (absent) {
                assert(!bd && !dict->getObject("DesignCapacity"));
            } else {
                assert(bd);
                checkString(bd, "Serial", serial);
                auto *design = dynamic_cast<OSNumber *>(dict->getObject("DesignCapacity"));
                assert(design && design->unsigned32BitValue() == 5000U);
            }
        }
        if (first) gSleepNs += 60000ULL * 1000000ULL;
        if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
        return;
    }
    if (gBatteryTtlStallMode) {
        int t = 999, ma = 123;
        bool tv = true, ac = true, chg = true;
        unsigned mv = 7777U, pct = 55U;
        if (gLidConsumed == 1U) {
            // Tick 0 just published valid battery telemetry, then IOSleep(250) advanced
            // gNowNs by exactly 250 ms with zero intervening delays.
            assert(gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            assert(tv && t == 269 && mv == 11400U && ma == -1200 && pct == 80U && !ac && !chg);

            // Simulate stalled ecBatteryThread (valid == true, no clearEstimate()):
            // exact 30,000 ms boundary remains fresh.
            gNowNs.fetch_add((30000ULL - 250ULL) * 1000000ULL, std::memory_order_relaxed);
            assert(gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            assert(tv && t == 269 && mv == 11400U && ma == -1200 && pct == 80U && !ac && !chg);
            gBatteryTtlSawFresh30s = true;

            // +1 ms -> age == 30,001 ms > 30 s TTL: MUST expire to false without clobbering outputs!
            gNowNs.fetch_add(1ULL * 1000000ULL, std::memory_order_relaxed);
            t = 999; tv = true; mv = 7777U; ma = 123; pct = 55U; ac = true; chg = true;
            assert(!gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            assert(t == 999 && tv && mv == 7777U && ma == 123 && pct == 55U && ac && chg);

            gBatteryTtlSawExpired = true;
        } else if (gLidConsumed == 10U) {
            // Lid-only ticks 1..19 do NOT refresh battery telemetry -> stays expired.
            assert(!gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            gBatteryTtlSawStillStale = true;
        } else if (gLidConsumed == 21U) {
            // Tick 20 runs readEcStatus() + publishSnapshot() -> refreshes updatedMs -> recovers!
            assert(gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            assert(tv && t == 269 && mv == 11400U && ma == -1200 && pct == 80U && !ac && !chg);
            gBatteryTtlSawRecovered = true;
            // Suspend stops mach_absolute_time. A 60,001 ms gap must still
            // expire both caches before the worker can perform another read.
            int16_t channels[20]{};
            assert(gaokun_ec_ntc_telemetry(channels, nullptr, nullptr) != 0U);
            gSleepNs += 60001ULL * 1000000ULL;
            assert(!gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            assert(gaokun_ec_ntc_telemetry(channels, nullptr, nullptr) == 0U);
        } else if (gLidConsumed == 22U) {
            // The first post-sleep lid read failed. The due poll must stay pending.
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            assert(bat != nullptr && bat->installed && bat->curCap == 80U);
            assertMeasurementsCleared(bat);
            char pack[40]{};
            assert(gaokun_pack_read(pack, sizeof(pack)) > 0 && !strcmp(pack, "seq=3 uw=0"));
        } else if (gLidConsumed == 23U) {
            assert(gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            assert(tv && t == 325 && mv == 10800U && ma == 2100 && pct == 45U && ac && chg);
            assert(gInfoReads == 2U);
            gSleepNs += 60000ULL * 1000000ULL;
        } else if (gLidConsumed == 24U) {
            // A successful wake also refreshes metadata without waiting twenty ticks.
            assert(gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg));
            assert(tv && t == 269 && mv == 11400U && ma == -1200 && pct == 80U && !ac && !chg);
            assert(gInfoReads == 3U);
            char pack[40]{};
            assert(gaokun_pack_read(pack, sizeof(pack)) > 0 && !strcmp(pack, "seq=5 uw=13680000"));
        }
        if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
        return;
    }
    if (gCellVoltageMode) {
        auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
        assert(bat != nullptr);
        auto *bd = dynamic_cast<OSDictionary *>(bat->properties->getObject("BatteryData"));
        if (gLidConsumed == 1U) {
            assert(bd != nullptr);
            auto *cv = dynamic_cast<OSArray *>(bd->getObject("CellVoltage"));
            assert(cv != nullptr && cv->getCount() == 2U);
            assert(dynamic_cast<OSNumber *>(cv->getObject(0))->unsigned32BitValue() == 4233U);
            assert(dynamic_cast<OSNumber *>(cv->getObject(1))->unsigned32BitValue() == 4230U);
            gCellSawValidDischarge = true;
            // Next status poll (tick 20): inject skewed cells (3000+3000 != 8463).
            gMockCell0Mv = 3000U; gMockCell1Mv = 3000U;
        } else if (gLidConsumed == 21U) {
            assert(bd != nullptr);
            assert(dynamic_cast<OSNumber *>(bd->getObject("Voltage"))->unsigned32BitValue() == 8463U);
            assert(bd->getObject("CellVoltage") == nullptr);
            gCellSawSkewOmitted = true;
            // Next status poll (tick 40): inject EC I2C error on 0x5A (fail-open!).
            gMockCell0Mv = 4233U; gMockCell1Mv = 4230U;
            gMockFailCellRead = true;
        } else if (gLidConsumed == 41U) {
            assert(bd != nullptr);
            assert(dynamic_cast<OSNumber *>(bd->getObject("Voltage"))->unsigned32BitValue() == 8463U);
            assert(bd->getObject("CellVoltage") == nullptr);
            gCellSawErrFailOpen = true;
            // Next status poll (tick 60): valid 2S AC charge (4315 + 4315 == 8630).
            gMockFailCellRead = false;
            gMockPackMv = 8630U; gMockCell0Mv = 4315U; gMockCell1Mv = 4315U;
        } else if (gLidConsumed == 61U) {
            assert(bd != nullptr);
            auto *cv = dynamic_cast<OSArray *>(bd->getObject("CellVoltage"));
            assert(cv != nullptr && cv->getCount() == 2U);
            assert(dynamic_cast<OSNumber *>(cv->getObject(0))->unsigned32BitValue() == 4315U);
            assert(dynamic_cast<OSNumber *>(cv->getObject(1))->unsigned32BitValue() == 4315U);
            gCellSawValidCharge = true;
        } else if (gLidConsumed == 81U) {
            assert(bd == nullptr);
            gCellSawAbsentCleared = true;
        }
        if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
        return;
    }
    if (gSmartChargeMode) {
        bool en = false, ver = false;
        uint8_t sp = 0U, ep = 0U;
        auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
        if (!gSmartChargeSubMode) {
            if (gLidConsumed == 1U) {
                assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
                assert(ver && en && sp == 75U && ep == 80U);
                assert(gSmartChgE4[0] == 0x01U && gSmartChgE4[1] == 0x48U &&
                       gSmartChgE4[2] == 75U && gSmartChgE4[3] == 80U);
                gSmartChgSaw80 = true;
                assert(gaokun_ec_set_charge_limit(49U) == -22);
                assert(gaokun_ec_set_charge_limit(100U) == 0);
            } else if (gLidConsumed == 2U) {
                assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
                assert(ver && !en && sp == 95U && ep == 100U);
                assert(gSmartChgE4[0] == 0x01U && gSmartChgE4[1] == 0x48U &&
                       gSmartChgE4[2] == 95U && gSmartChgE4[3] == 100U);
                gSmartChgSaw100 = true;
            }
        } else if (!strcmp(gSmartChargeSubMode, "repro-a")) {
            if (gLidConsumed == 1U) {
                assert(!gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver) && !ver);
                assert(bat != nullptr);
                auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
                assert(p && strstr(p->getCStringNoCopy(), "ver=0 lim=0") != nullptr &&
                       strstr(p->getCStringNoCopy(), "rc=-5") != nullptr);
                assert(gSmartChgE4[2] == 75U && gSmartChgE4[3] == 80U);
                gSmartChgSawMidCheck = true;
            } else if (gLidConsumed == 20U) {
                assert(gSmartChgE3Writes == 2U); // waiting for 20-tick recovery backoff
            }
        } else if (!strcmp(gSmartChargeSubMode, "repro-b")) {
            if (gLidConsumed == 1U) {
                assert(!gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver) && !ver);
                assert(bat != nullptr);
                auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
                assert(p && strstr(p->getCStringNoCopy(), "ver=0 lim=0") != nullptr &&
                       strstr(p->getCStringNoCopy(), "rc=-5") != nullptr);
                assert(gSmartChgE4[2] == 75U && gSmartChgE4[3] == 80U);
                gSmartChgSawMidCheck = true;
            }
        } else if (!strcmp(gSmartChargeSubMode, "corrupt-preread")) {
            if (gLidConsumed == 1U) {
                assert(gSmartChgE3Writes == 0U); // zero writes on invalid pre-read for 80%
                assert(!gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver) && !ver);
                assert(bat != nullptr);
                auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
                assert(p && strstr(p->getCStringNoCopy(), "rc=-71") != nullptr &&
                       strstr(p->getCStringNoCopy(), "rb=(1:ff,a5,00,00)") != nullptr);
                gSmartChgSawMidCheck = true;
                // Now request 100% recovery while EC still holds corrupt ff a5 00 00:
                // must fall back to 0x48 default delay rather than copying corrupt 0xA5.
                assert(gaokun_ec_set_charge_limit(100U) == 0);
            }
        } else if (!strcmp(gSmartChargeSubMode, "delay-mismatch")) {
            if (gLidConsumed == 1U) {
                assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
                assert(ver && !en && sp == 95U && ep == 100U);
                assert(bat != nullptr);
                auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
                assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=0 range=95..100 rc=-71 apply=0") != nullptr);
                assert(gSmartChgE3Writes == 2U && gSmartChgE4Reads == 3U);
                gSmartChgSawMidCheck = true;
            }
        }
        if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
        return;
    }
    if (gNtcInvalidStatusMode) {
        int16_t ch[20]{}, mx = 0, med = 0;
        const uint32_t mask = gaokun_ec_ntc_telemetry(ch, &mx, &med);
        const uint32_t expectedMask = ((1U << 20U) - 1U) & ~(1U << 2U);
        if (gLidConsumed == 101U) {
            assert(mask == expectedMask && mx == 700 && med == 700);
            gSawHotNtcSweep = true;
        } else if (gLidConsumed >= 121U) {
            // Lid reads keep succeeding (failures==0) while battery status is InvalidVoltage:
            // NTC telemetry MUST clear immediately on the first invalid status poll and remain
            // invalid across the entire >77 s window so PressureGovernor stays Nominal!
            assert(mask == 0U && mx == -32768 && med == -32768);
            gSawNtcClearedOnInvalidStatus = true;
            const uint64_t tMs = gNowNs.load(std::memory_order_relaxed) / 1000000ULL;
            gaokun::thermal::PressureInput pin{500, true, med, mask != 0U, 300, true, tMs};
            const uint32_t lvl = gNtcGov.step(pin);
            const auto dec = gNtcIopm.step(lvl, tMs);
            assert(lvl == gaokun::thermal::kLevelNominal && !dec.sendOverTemp);
        }
        if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
        return;
    }
    if (gIdentityNtcMode) {
        // The mock advances 206 ticks without sleeping. A ready reader
        // can miss every valid sample on a single scheduled CPU. Hold
        // the first full sweep before the fault sequence until it sees
        // real telemetry. Never wait indefinitely for a broken producer.
        if (gLidConsumed == 101U) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (ntcReads.load(std::memory_order_acquire) == 0 &&
                   std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            assert(ntcReads.load(std::memory_order_acquire) > 0);
        }
        if (gLidConsumed == 104U) { // right after 3 consecutive EC faults in NTC mode
            int16_t ch[20]{}, mx = 0, med = 0;
            assert(gaokun_ec_ntc_telemetry(ch, &mx, &med) == 0U);
            assert(mx == -32768 && med == -32768);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            assert(bat != nullptr);
            assertMeasurementsCleared(bat);
            gSawNtcFaultCleared = true;
        }
        if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
        return;
    }
    if (!gConcurrentMode) {
        gPollSleeps.push_back(ms);
        auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
        if (gLidConsumed == 6U) { // right after 3rd consecutive error
            char stats[160] = {};
            gaokun_ec_stats(stats, sizeof(stats));
            assert(strstr(stats, "stage=-6") != nullptr);
            assert(gaokun_ec_is_lid_closed() == 1U);
            assert(bat != nullptr);
            assertNoSyntheticKeys(bat);
            assertMeasurementsCleared(bat);
            assert(gaokun_ec_lid_recheck_ms() == 125U);
            gSawFaultClearedAll = true;
            gSawFaultStageAndClosedTouch = gBacklightLidEvents.size() == 1U && gBacklightLidEvents[0];
            gSawFaultClearedEstimate = bat->timeRem == 0xffffU && !bat->properties->getObject("GaokunBatteryDeciC");
        } else if (gLidConsumed == 7U) {
            assert(gaokun_ec_lid_recheck_ms() == 16U && gaokun_ec_is_lid_closed() == 1U);
            assert(gBacklightLidEvents.size() == 1U && gBacklightLidEvents[0]);
        } else if (gLidConsumed == 8U) {
            // Check the original eight-poll recovery before the extended battery trace.
            assert(gSawFaultStageAndClosedTouch);
            assert(gSawFaultClearedEstimate);
            assert(gPollSleeps.size() == 8U);
            assert(IOService::gRootDomain.notifications.size() == 2U);
            assert(IOService::gRootDomain.notifications[0] == kIOPMClamshellClosed);
            assert(IOService::gRootDomain.notifications[1] == (kIOPMClamshellOpened | (1U << 16)));
            assert(bat != nullptr);
            auto *tv = dynamic_cast<OSBoolean *>(bat->properties->getObject("GaokunBatteryTempValid"));
            assert(tv != nullptr && tv->getValue());
            auto *cs = dynamic_cast<OSBoolean *>(bat->properties->getObject("AppleClamshellState"));
            assert(cs != nullptr && !cs->getValue());
            char stats[160] = {};
            gaokun_ec_stats(stats, sizeof(stats));
            assert(strstr(stats, "stage=4") != nullptr);
            assert(strstr(stats, "lid=1") != nullptr);
            assert(gaokun_ec_is_lid_closed() == 0U && gBacklightLidEvents.size() == 2U);
        } else if (gLidConsumed == 21U) { // tick=20 with BatMode::Absent
            assert(bat != nullptr);
            assert(!bat->installed);
            assert(gInfoReads == 2U);
            assert(bat->extConn);
            assert(bat->curCap == 0U && bat->voltage == 0U && bat->amperage == 0 && bat->cycles == 0U);
            assertNoSyntheticKeys(bat);
            assertMeasurementsCleared(bat);
            gSawAbsentClearedAll = true;
        } else if (gLidConsumed == 61U) { // tick=60 with BatMode::InvalidVoltage
            assert(bat != nullptr);
            assertNoSyntheticKeys(bat);
            assertMeasurementsCleared(bat);
            gSawInvalidClearedAll = true;
        }
    }
    if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
}

static uint32_t gFakeGcc[0x1000 / 4] = {};
static uint32_t gFakeTlmm[0x1000 / 4] = {};
static uint32_t gFakeSe[0x1000 / 4] = {};
static uint8_t gLastReqCmd = 0;
static uint8_t gLastReqReg = 0;
static bool gFailCurrentXfer = false;
static bool gWriteDone = false;
static bool gCancelDone = false;
static uint16_t gRespWord = 0;

void *mock_map_range(uint64_t base, uint64_t) {
    if (base == 0x00100000ULL) return gFakeGcc;
    if (base == 0x0F100000ULL) return gFakeTlmm;
    if (base == 0x00A9C000ULL) return gFakeSe;
    return nullptr;
}

static uint8_t ecRegValue(uint8_t reg) {
    if (reg == 0xA2U) ++gInfoReads;
    // EC_LID_STATE = 0x80: bit 1 set => open (0x02), cleared => closed (0x00).
    if (reg == 0x80U) {
        assert(gLidConsumed < gLidFeed.size());
        const auto s = gLidFeed[gLidConsumed++];
        gBatMode = s.mode;
        if (s.err) { gFailCurrentXfer = true; return 0; }
        return s.val;
    }
    if (gBatMode == BatMode::Absent) {
        if (reg == 0x81U) return 0x01; // AC online, battery absent (bit 1 clear)
        return 0;
    }
    if (gIdentityCacheMode) {
        const bool first = gLidConsumed == 1U;
        const bool blank = gLidConsumed >= 82U;
        if (reg == 0xA6U) ++gSerialReads;
        if (reg == 0x01U) ++gVendorReads;
        if (reg == 0x11U) ++gModelReads;
        // Fail the last byte of two independent fields after the pack swap.
        if (gLidConsumed == 2U && (reg == 0xA7U || reg == 0x1FU)) {
            gFailCurrentXfer = true;
            return 0;
        }
        if (reg == 0xA6U) return blank ? 0xFFU : first ? 1U : 2U;
        if (reg == 0xA7U) return blank ? 0xFFU : first ? 0xA0U : 0xB0U;
        static const char vendors[][15] = {"VENDOR-A", "VENDOR-B"};
        static const char models[][15] = {"PACK-A", "PACK-B"};
        if (reg >= 0x01U && reg <= 0x0FU) return blank ? 0xFFU : vendors[!first][reg - 0x01U];
        if (reg >= 0x11U && reg <= 0x1FU) return blank ? 0U : models[!first][reg - 0x11U];
    }
    if (gBatMode == BatMode::ProfileB) {
        // Consistent charging profile B: 45%, 10800 mV, +2100 mA, 3056 dK (32.5 C), AC on, charging.
        switch (reg) {
            case 0x81U: return 0x03; // battery present + AC online
            case 0x82U: return 0x02; // charging
            case 0x90U: return 45;   case 0x91U: return 0;
            case 0x92U: return 0x30; case 0x93U: return 0x2A; // 10800 mV
            case 0x94U: return 0xCA; case 0x95U: return 0x08; // 2250 mAh
            case 0x96U: return 0x88; case 0x97U: return 0x13; // 5000 mAh full
            case 0x9AU: return 0x34; case 0x9BU: return 0x08; // +2100 mA
            case 0x9CU: return 0xF0; case 0x9DU: return 0x0B; // 3056 dK (32.5 C)
            case 0xA2U: return 0x88; case 0xA3U: return 0x13; // 5000 mAh design
            case 0xA4U: return 0x38; case 0xA5U: return 0x2D;
            case 0xAAU: return 12;   case 0xABU: return 0;
            default: return 0;
        }
    }
    // Huawei EC register map (0x81..0x82, 0x90..0x9D status, 0xA0..0xAB info):
    switch (reg) {
        case 0x81U: return 0x02; // EC_ADP_STATUS: battery present, AC off
        case 0x82U: return 0x01; // EC_BAT_STATUS: discharging
        // EC_BAT_STATUS_START = 0x90 (14 bytes: pct, mV, cap, full, ?, mA, temp_dK)
        case 0x90U: return 80;   case 0x91U: return 0;    // 80%
        case 0x92U:
            if (gBatMode == BatMode::InvalidVoltage) return 0;
            return gCellVoltageMode ? static_cast<uint8_t>(gMockPackMv & 0xFFU) : 0x88;
        case 0x93U:
            if (gBatMode == BatMode::InvalidVoltage) return 0;
            return gCellVoltageMode ? static_cast<uint8_t>((gMockPackMv >> 8) & 0xFFU) : 0x2C;
        case 0x5AU:
            if (gCellVoltageMode) {
                if (gMockFailCellRead) { gFailCurrentXfer = true; return 0; }
                return static_cast<uint8_t>(gMockCell0Mv & 0xFFU);
            }
            return 0;
        case 0x5BU: return gCellVoltageMode ? static_cast<uint8_t>((gMockCell0Mv >> 8) & 0xFFU) : 0;
        case 0x5CU: return gCellVoltageMode ? static_cast<uint8_t>(gMockCell1Mv & 0xFFU) : 0;
        case 0x5DU: return gCellVoltageMode ? static_cast<uint8_t>((gMockCell1Mv >> 8) & 0xFFU) : 0;
        case 0x94U: return 0xA0; case 0x95U: return 0x0F; // 4000 mAh
        case 0x96U: return 0x88; case 0x97U: return 0x13; // 5000 mAh full
        case 0x9AU: return 0x50; case 0x9BU: return 0xFB; // -1200 mA
        case 0x9CU: return 0xB8; case 0x9DU: return 0x0B; // 3000 dK (26.9 C)
        // EC_BAT_INFO_START = 0xA0 (12 bytes: +2 designMah, +4 designMv, +6 serial, +10 cycles)
        case 0xA2U: return 0x88; case 0xA3U: return 0x13; // 5000 mAh design
        case 0xA4U: return 0x38; case 0xA5U: return 0x2D; // 11576 mV design
        case 0xA6U: return gIdentityNtcMode ? 0x2B : 0;   // 0x1A2B serial when identity enabled
        case 0xA7U: return gIdentityNtcMode ? 0x1A : 0;
        case 0xAAU: return 12;   case 0xABU: return 0;    // 12 cycles
        default:
            if (gIdentityNtcMode) {
                static const char kVendor[15] = "SUNWODA";
                static const char kModel[16]  = "HB30A8P9ECW-22A";
                if (reg >= 0x01U && reg <= 0x0FU) return static_cast<uint8_t>(kVendor[reg - 0x01U]);
                if (reg >= 0x11U && reg <= 0x1FU) return static_cast<uint8_t>(kModel[reg - 0x11U]);
            }
            return 0;
    }
}

static uint16_t ecNtcValue(uint8_t sensorId) {
    if (gNtcInvalidStatusMode) {
        if (sensorId == 0x08U) return 2500U; // out-of-range open NTC filtered
        return 700U; // 70.0 C (> 68.0 C Sleeping skin threshold)
    }
    if (!gIdentityNtcMode && !gBatteryTtlStallMode) return 0U;
    if (sensorId == 0x08U) return 2500U; // out-of-range open NTC must be filtered
    return static_cast<uint16_t>(260U + uint16_t(sensorId) * 4U);
}

extern "C" uint32_t mock_ec_rd32(volatile uint32_t *b, uint32_t o) {
    if (b == gFakeGcc) {
        if (o == 0x00000U) return (1U << 31); // kGccGpll0Mode locked
        return 0;
    }
    if (b == gFakeSe) {
        if (o == 0x0068U) return (3U << 8);   // GENI_FW_REVISION_RO proto=3 (I2C)
        if (o == 0x0E24U) return (16U << 16); // SE_HW_PARAM_0 txFifoDepth=16
        if (o == 0x0040U) return 0U;          // SE_GENI_STATUS idle
        if (o == 0x0610U) {
            if (gCancelDone) return (1U << 4) | (1U << 5); // M_CMD_CANCEL_DN | M_CMD_ABORT_DN
            if (gFailCurrentXfer) return (1U << 6);        // M_GP_IRQ_1 (NACK)
            return gWriteDone ? 1U : 0U;                   // M_CMD_DONE
        }
        if (o == 0x0804U) return gFailCurrentXfer ? 0U : (gRxWordIdx < gRespWordCount ? (gRespWordCount - gRxWordIdx) : 0U);
        if (o == 0x0780U) return gRxWordIdx < gRespWordCount ? gRespWords[gRxWordIdx++] : 0U;
        return 0;
    }
    return 0;
}

extern "C" void mock_ec_wr32(volatile uint32_t *b, uint32_t o, uint32_t v) {
    if (b != gFakeSe) return;
    if (o == 0x0600U) { // SE_GENI_M_CMD0
        gCancelDone = false;
        const uint32_t op = v >> 27;
        if (op == 1U) {
            gFailCurrentXfer = false; // new WRITE clears prior transfer error
            gTxWordIdx = 0U;
        } else if (op == 2U) {
            gRxWordIdx = 0U;
        }
        gWriteDone = (op == 2U); // I2C_OP_READ completes immediately; WRITE waits for TX FIFO
    } else if (o == 0x0604U) { // SE_GENI_M_CMD_CTRL_REG (cancel/abort)
        gCancelDone = true;
    } else if (o == 0x0700U) { // SE_GENI_TX_FIFOn
        if (gTxWordIdx == 0U) {
            gLastReqCmd = static_cast<uint8_t>((v >> 8) & 0xFFU);
            gLastReqReg = static_cast<uint8_t>((v >> 24) & 0xFFU);
            gFailCurrentXfer = false;
            gRespWordCount = 1U;
            if (gLastReqCmd == 0xE5U || gLastReqCmd == 0xE6U) {
                gSawForbiddenE5E6 = true;
            }
            if (gLastReqCmd == 0x61U) {
                gRespWord = ecNtcValue(gLastReqReg);
                gRespWords[0] = uint32_t(gRespWord) << 16;
            } else if (gLastReqCmd == 0xE4U) {
                const uint32_t rIdx = gSmartChgE4Reads++;
                if (gFailAllE4Reads || (rIdx < 64U && ((gFailE4ReadMask >> rIdx) & 1ULL))) {
                    gFailCurrentXfer = true;
                    gRespWordCount = 0U;
                } else {
                    uint8_t d1 = gSmartChgE4[1];
                    if (rIdx == gMutateE4DelayOnReadIdx) d1 = static_cast<uint8_t>(d1 + 1U);
                    gRespWords[0] = (uint32_t(gSmartChgE4[0]) << 16) | (uint32_t(d1) << 24);
                    gRespWords[1] = uint32_t(gSmartChgE4[2]) | (uint32_t(gSmartChgE4[3]) << 8);
                    gRespWordCount = 2U;
                }
            } else if (gLastReqCmd == 0xE3U) {
                gPendingE3Mode = gLastReqReg; // byte 3 of word 0 is mode
                gRespWords[0] = 0U;
            } else {
                gRespWord = ecRegValue(gLastReqReg);
                gRespWords[0] = uint32_t(gRespWord) << 16;
            }
            gWriteDone = (gLastReqCmd != 0xE3U);
        } else if (gTxWordIdx == 1U && gLastReqCmd == 0xE3U) {
            const uint32_t wIdx = gSmartChgE3Writes++;
            if (gFailAllE3Writes || (wIdx < 64U && ((gFailE3WriteMask >> wIdx) & 1ULL))) {
                gFailCurrentXfer = true;
            } else {
                gSmartChgE4[0] = gPendingE3Mode;
                gSmartChgE4[1] = static_cast<uint8_t>(v & 0xFFU);
                gSmartChgE4[2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
                gSmartChgE4[3] = static_cast<uint8_t>((v >> 16) & 0xFFU);
                if (wIdx == gSupersedeOnE3WriteIdx) {
                    assert(gaokun_ec_set_charge_limit(gSupersedeTargetPct) == 0);
                }
            }
            gRespWords[0] = 0U;
            gWriteDone = true;
        }
        ++gTxWordIdx;
    }
}

static void replayLidGaps(bool intermittent) {
    const auto lid = [](bool err, uint8_t val, unsigned edges, unsigned delay = 250U) {
        return LidSample{err, val, BatMode::ProfileA, edges, delay};
    };
    if (intermittent) {
        // A full fault must discard both pending opens. After recovery every
        // other poll fails, but three matching readings must still wake once.
        gLidFeed = {
            lid(false, 2, 0), lid(false, 0, 0), lid(false, 0, 1),
            lid(false, 2, 1), lid(true, 0, 1), lid(false, 2, 1),
            lid(true, 0, 1), lid(true, 0, 1), lid(true, 0, 1, 500),
            lid(true, 0, 1, 1000), lid(true, 0, 1, 2000), lid(true, 0, 1, 2000),
            lid(false, 2, 1), lid(true, 0, 1), lid(false, 2, 1), lid(true, 0, 1), lid(false, 2, 2),
        };
        for (unsigned i = 0; i < 64; ++i) {
            gLidFeed.push_back(lid(true, 0, 2));
            gLidFeed.push_back(lid(false, 2, 2));
        }
    } else {
        // The third argument counts confirmed edges after each poll. A failed read
        // separates isolated close/open glitches even below the fault threshold.
        gLidFeed = {
            lid(false, 2, 0), lid(false, 0, 0), lid(true, 0, 0), lid(false, 0, 0), lid(false, 2, 0),
            lid(false, 0, 0), lid(false, 0, 1),
            lid(false, 2, 1), lid(true, 0, 1), lid(true, 0, 1), lid(false, 2, 1), lid(false, 0, 1),
            lid(false, 2, 1), lid(false, 2, 2),
        };
    }

    gaokun_ec_battery_probe();
    assert(gThreadFn != nullptr);
    try {
        gThreadFn(gThreadArg, 0);
    } catch (const StopLoop &) {}

    assert(gLidConsumed == gLidFeed.size());
    assert(gPollSleeps.size() == gLidFeed.size());
    assert(gBacklightLidEvents.size() == 2U);
    assert(IOService::gRootDomain.notifications.size() == 2U);
    assert(gBacklightLidEvents[0] && !gBacklightLidEvents[1]);
    assert(IOService::gRootDomain.notifications[0] == kIOPMClamshellClosed);
    assert(IOService::gRootDomain.notifications[1] == (kIOPMClamshellOpened | (1U << 16)));
    puts(intermittent ? "PASS generated GaokunEcBattery intermittent lid recovery" :
                        "PASS generated GaokunEcBattery short lid read gaps");
}

int main(int argc, char **argv) {
    const bool intermittent = argc > 1 && !strcmp(argv[1], "--lid-intermittent");
    gCheckGaps = intermittent || (argc > 1 && !strcmp(argv[1], "--lid-gaps"));
    if (gCheckGaps) {
        replayLidGaps(intermittent);
        return 0;
    }
    const bool optOut = (argc > 1 && !strcmp(argv[1], "--lid-off"));
    gConcurrentMode = (argc > 1 && !strcmp(argv[1], "--concurrent"));
    gIdentityNtcMode = (argc > 1 && !strcmp(argv[1], "--ntc-and-identity"));
    gNtcInvalidStatusMode = (argc > 1 && !strcmp(argv[1], "--ntc-invalid-status"));
    gCellVoltageMode = (argc > 1 && !strcmp(argv[1], "--cell-voltage"));
    gBatteryTtlStallMode = (argc > 1 && !strcmp(argv[1], "--battery-ttl-stall"));
    gSmartChargeMode = (argc > 1 && !strncmp(argv[1], "--smart-charge", 14));
    if (gSmartChargeMode && argv[1][14] == '-') gSmartChargeSubMode = argv[1] + 15;

    gIdentityCacheMode = (argc > 1 && !strcmp(argv[1], "--identity-cache"));
    if (gIdentityCacheMode) {
        // A -> suspend -> B with partial reads -> absent -> unprogrammed pack.
        for (unsigned n = 1; n <= 102; ++n) {
            const auto mode = n == 1 || n >= 82 ? BatMode::ProfileA :
                              n >= 62 ? BatMode::Absent : BatMode::ProfileB;
            gLidFeed.push_back({false, uint8_t(n == 3 || n == 4 ? 0 : 2), mode});
        }
        gaokun_ec_battery_probe();
        assert(gThreadFn);
        try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
        assert(gLidConsumed == 102U && gBacklightLidEvents.size() == 2U);
        uint32_t errs = 0;
        gaokun_ec_bus_stats(nullptr, &errs, nullptr, nullptr);
        assert(errs == 2U);
        puts("PASS generated GaokunEcBattery identity cache, resume swap, partial reads and blanks");
        return 0;
    }

    if (gBatteryTtlStallMode) {
        for (int i = 0; i < 21; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
        gLidFeed.push_back({true, 0x02, BatMode::ProfileB});
        gLidFeed.push_back({false, 0x02, BatMode::ProfileB});
        gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
        gaokun_ec_battery_probe();
        assert(gThreadFn != nullptr);
        try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
        assert(gLidConsumed == 24U);
        assert(gBatteryTtlSawFresh30s && gBatteryTtlSawExpired &&
               gBatteryTtlSawStillStale && gBatteryTtlSawRecovered);
        puts("PASS generated GaokunEcBattery producer-stall 30s TTL expiry, tick-20 recovery & suspend refresh");
        return 0;
    }

    if (gCellVoltageMode) {
        for (int i = 0; i < 80; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
        gLidFeed.push_back({false, 0x02, BatMode::Absent}); // tick 80: clears BatteryData
        gaokun_ec_battery_probe();
        assert(gThreadFn != nullptr);
        try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
        assert(gCellSawValidDischarge && gCellSawSkewOmitted && gCellSawErrFailOpen &&
               gCellSawValidCharge && gCellSawAbsentCleared);
        puts("PASS generated GaokunEcBattery EC 0x5A/0x5C BatteryData.CellVoltage + skew/fail-open/absent suite");
        return 0;
    }

    if (gSmartChargeMode) {
        if (!gSmartChargeSubMode) {
            gBootSmartChgArg = 80U;
            for (int i = 0; i < 4; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
            gaokun_ec_battery_probe();
            assert(gThreadFn != nullptr);
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(gSmartChgSaw80 && gSmartChgSaw100);
            assert(!gSawForbiddenE5E6);
            assert(gSmartChgE3Writes == 2U && gSmartChgE4Reads == 4U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            assert(bat != nullptr);
            auto *scProp = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(scProp != nullptr && strstr(scProp->getCStringNoCopy(), "lim=0 range=95..100 rc=0") != nullptr);
            puts("PASS generated GaokunEcBattery 0xE3/0xE4-only smart-charge 80%->100% (zero 0xE5/0xE6)");
            return 0;
        }
        bool en = false, ver = false;
        uint8_t sp = 0U, ep = 0U;
        if (!strcmp(gSmartChargeSubMode, "repro-a")) {
            gBootSmartChgArg = 80U;
            gFailE4ReadMask = (1ULL << 1);  // post-write verify fails after 80% write
            gFailE3WriteMask = (1ULL << 1); // rollback write fails -> leaves EC at 75..80 until tick 20
            for (int i = 0; i < 26; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
            gaokun_ec_battery_probe();
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(gSmartChgSawMidCheck && !gSawForbiddenE5E6);
            assert(gSmartChgE3Writes == 3U && gSmartChgE4Reads == 4U);
            assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
            assert(ver && !en && sp == 95U && ep == 100U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=0 range=95..100 rc=-5 apply=0") != nullptr);
            puts("PASS generated GaokunEcBattery smart-charge Repro A verified retry recovery");
            return 0;
        }
        if (!strcmp(gSmartChargeSubMode, "repro-a-exhaust")) {
            gBootSmartChgArg = 80U;
            gFailE4ReadMask = (1ULL << 1);
            gFailE3WriteMask = (1ULL << 1) | (1ULL << 2) | (1ULL << 3) | (1ULL << 4) | (1ULL << 5);
            for (int i = 0; i < 171; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
            gaokun_ec_battery_probe();
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(!gSawForbiddenE5E6 && gSmartChgE3Writes == 6U);
            assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
            assert(ver && en && sp == 75U && ep == 80U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=1 range=75..80 rc=-5 apply=0") != nullptr);
            puts("PASS generated GaokunEcBattery smart-charge Repro A exhaustion truthful probe + rc preserved");
            return 0;
        }
        if (!strcmp(gSmartChargeSubMode, "repro-b")) {
            gBootSmartChgArg = 100U;
            gSmartChgE4[2] = 75U; gSmartChgE4[3] = 80U;
            gFailE3WriteMask = (1ULL << 0); // initial 100% apply fails -> retries at tick 20
            for (int i = 0; i < 26; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
            gaokun_ec_battery_probe();
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(gSmartChgSawMidCheck && !gSawForbiddenE5E6 && gSmartChgE3Writes == 2U);
            assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
            assert(ver && !en && sp == 95U && ep == 100U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=0 range=95..100 rc=0 apply=1") != nullptr);
            puts("PASS generated GaokunEcBattery smart-charge Repro B explicit 100% retry recovery");
            return 0;
        }
        if (!strcmp(gSmartChargeSubMode, "repro-b-exhaust")) {
            gBootSmartChgArg = 100U;
            gSmartChgE4[2] = 75U; gSmartChgE4[3] = 80U;
            gFailAllE3Writes = true;
            for (int i = 0; i < 171; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
            gaokun_ec_battery_probe();
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(!gSawForbiddenE5E6 && gSmartChgE3Writes == 5U);
            assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
            assert(ver && en && sp == 75U && ep == 80U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=1 range=75..80 rc=-5 apply=0") != nullptr);
            puts("PASS generated GaokunEcBattery smart-charge Repro B exhaustion truthful probe + rc preserved");
            return 0;
        }
        if (!strcmp(gSmartChargeSubMode, "supersede")) {
            gBootSmartChgArg = 80U;
            gSupersedeOnE3WriteIdx = 0U; // enqueue 70% mid-in-flight 80% write (proves no lock inversion & no clobber)
            gSupersedeTargetPct = 70U;
            for (int i = 0; i < 5; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
            gaokun_ec_battery_probe();
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(!gSawForbiddenE5E6 && gSmartChgE3Writes == 2U);
            assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
            assert(ver && en && sp == 65U && ep == 70U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=1 range=65..70 rc=0 apply=2") != nullptr);
            puts("PASS generated GaokunEcBattery smart-charge mid-flight supersede");
            return 0;
        }
        if (!strcmp(gSmartChargeSubMode, "corrupt-preread")) {
            gBootSmartChgArg = 80U;
            gSmartChgE4[0] = 0xFFU; gSmartChgE4[1] = 0xA5U; gSmartChgE4[2] = 0x00U; gSmartChgE4[3] = 0x00U;
            for (int i = 0; i < 4; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
            gaokun_ec_battery_probe();
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(gSmartChgSawMidCheck && !gSawForbiddenE5E6 && gSmartChgE3Writes == 1U);
            assert(gSmartChgE4[0] == 0x01U && gSmartChgE4[1] == 0x48U &&
                   gSmartChgE4[2] == 95U && gSmartChgE4[3] == 100U);
            assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
            assert(ver && !en && sp == 95U && ep == 100U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=0 range=95..100 rc=0 apply=1 fail=1 rb=(1:01,48,5f,64)") != nullptr);
            puts("PASS generated GaokunEcBattery smart-charge corrupt pre-read rejection + 100% 0x48 fallback");
            return 0;
        }
        if (!strcmp(gSmartChargeSubMode, "delay-mismatch")) {
            gBootSmartChgArg = 80U;
            gMutateE4DelayOnReadIdx = 1U; // verify readback returns 0x49 instead of 0x48 -> verified rollback
            gLidFeed.push_back({false, 0x02, BatMode::ProfileA}); // tick 0: mismatch + verified rollback
            gLidFeed.push_back({true,  0x02, BatMode::ProfileA}); // tick 1..3: 3 lid faults -> !busHealthy
            gLidFeed.push_back({true,  0x02, BatMode::ProfileA});
            gLidFeed.push_back({true,  0x02, BatMode::ProfileA});
            gLidFeed.push_back({false, 0x02, BatMode::ProfileA}); // tick 4: recovered -> doProbe (NO replay write)
            gLidFeed.push_back({false, 0x02, BatMode::ProfileA}); // tick 5: steady
            gaokun_ec_battery_probe();
            try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
            assert(gSmartChgSawMidCheck && !gSawForbiddenE5E6);
            assert(gSmartChgE3Writes == 2U && gSmartChgE4Reads == 4U);
            assert(gaokun_ec_smart_charge_state(&en, &sp, &ep, &ver));
            assert(ver && !en && sp == 95U && ep == 100U);
            auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
            auto *p = dynamic_cast<OSString *>(bat->props->getObject("GaokunSmartCharge"));
            assert(p && strstr(p->getCStringNoCopy(), "ver=1 lim=0 range=95..100 rc=-71 apply=0") != nullptr);
            puts("PASS generated GaokunEcBattery smart-charge delay-byte mismatch verified rollback + bus recovery");
            return 0;
        }
        assert(false && "unknown --smart-charge submode");
        return 1;
    }

    if (gNtcInvalidStatusMode) {
        // PR #92 follow-up regression: 0..100 sweep all 20 NTC channels @ 70.0 C, then
        // 101..410 (>77 s) keep EC_LID_STATE succeeding while status returns InvalidVoltage.
        for (int i = 0; i <= 100; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
        for (int i = 101; i <= 410; ++i) gLidFeed.push_back({false, 0x02, BatMode::InvalidVoltage});

        gaokun_ec_battery_probe();
        assert(gThreadFn != nullptr);
        try {
            gThreadFn(gThreadArg, 0);
        } catch (const StopLoop &) {}

        assert(gSawHotNtcSweep && gSawNtcClearedOnInvalidStatus);
        assert(gNtcGov.highest == gaokun::thermal::kLevelNominal && !gNtcIopm.overTempSent);
        puts("PASS generated GaokunEcBattery lid-OK/InvalidVoltage NTC invalidation + PressureGovernor safety");
        return 0;
    }

    if (gIdentityNtcMode) {
        // 0..100: 101 normal ticks (ticks 20, 40, 60, 80, 100 sweep all 20 NTC channels)
        // 101..103: 3 consecutive EC faults -> must clear NTC & battery properties
        // 104..205: recovery + full 20-channel re-sweep
        for (int i = 0; i <= 100; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
        gLidFeed.push_back({true, 0x02, BatMode::ProfileA});
        gLidFeed.push_back({true, 0x02, BatMode::ProfileA});
        gLidFeed.push_back({true, 0x02, BatMode::ProfileA});
        for (int i = 104; i <= 205; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});

        gaokun_ec_battery_probe();
        assert(gThreadFn != nullptr);
        std::atomic<bool> done{false};
        std::atomic<bool> readerReady{false};
        auto ntcReader = [&]() {
            readerReady.store(true, std::memory_order_release);
            while (!done.load(std::memory_order_acquire)) {
                int16_t ch[20]{}, mx = 0, med = 0;
                const uint32_t mask = gaokun_ec_ntc_telemetry(ch, &mx, &med);
                if (mask == 0U) {
                    assert(mx == -32768 && med == -32768);
                } else {
                    assert((mask & (1U << 2U)) == 0U); // 0x08 open NTC filtered
                    assert(mx >= -200 && mx <= 1200 && med >= -200 && med <= 1200 && med <= mx);
                    ntcReads.fetch_add(1, std::memory_order_release);
                }
            }
        };
        std::thread nr(ntcReader);
        while (!readerReady.load(std::memory_order_acquire)) std::this_thread::yield();
        try {
            gThreadFn(gThreadArg, 0);
        } catch (const StopLoop &) {}
        done.store(true, std::memory_order_release);
        nr.join();

        assert(gSawNtcFaultCleared);
        assert(ntcReads.load() > 0);
        int16_t ch[20]{}, mx = 0, med = 0;
        const uint32_t mask = gaokun_ec_ntc_telemetry(ch, &mx, &med);
        const uint32_t expectedMask = ((1U << 20U) - 1U) & ~(1U << 2U); // all 20 except ch2 (0x08)
        assert(mask == expectedMask);
        assert(ch[0] == 280 && ch[2] == -32768 && ch[19] == 428); // 260 + 0x05*4 = 280, 260 + 0x2A*4 = 428
        assert(mx == 428);
        assert(med == 392); // 19 valid channels -> middle element is index 9 = sensor 0x21 (33) -> 260+132=392

        auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
        assert(bat != nullptr && bat->installed);
        auto *mfr = dynamic_cast<OSString *>(bat->properties->getObject("Manufacturer"));
        auto *dev = dynamic_cast<OSString *>(bat->properties->getObject("DeviceName"));
        auto *ser = dynamic_cast<OSString *>(bat->properties->getObject("Serial"));
        auto *bser = dynamic_cast<OSString *>(bat->properties->getObject("BatterySerialNumber"));
        auto *temp = dynamic_cast<OSNumber *>(bat->properties->getObject("Temperature"));
        auto *hPct = dynamic_cast<OSNumber *>(bat->properties->getObject("MaximumCapacityPercent"));
        assert(mfr && mfr->str == "SUNWODA");
        assert(dev && dev->str == "HB30A8P9ECW-22A");
        assert(ser && ser->str == "1A2B");
        assert(bser && bser->str == "1A2B");
        assert(temp && temp->unsigned32BitValue() == 2690U); // 26.90 C centi-Celsius
        assert(hPct && hPct->unsigned32BitValue() == 100U);
        auto *bd = dynamic_cast<OSDictionary *>(bat->properties->getObject("BatteryData"));
        assert(bd != nullptr);
        assert(dynamic_cast<OSNumber *>(bd->getObject("Temperature"))->unsigned32BitValue() == 2690U);
        assert(dynamic_cast<OSNumber *>(bd->getObject("Voltage"))->unsigned32BitValue() == 11400U);
        assert(dynamic_cast<OSNumber *>(bd->getObject("DesignVoltage"))->unsigned32BitValue() == 11576U);
        assert(dynamic_cast<OSNumber *>(bd->getObject("CycleCount"))->unsigned32BitValue() == 12U);
        assert(dynamic_cast<OSString *>(bd->getObject("Serial"))->str == "1A2B");

        uint32_t tx = 0, errs = 0, waits = 0, topups = 0;
        gaokun_ec_bus_stats(&tx, &errs, &waits, &topups);
        assert(tx > 200U && errs == 3U);
        printf("PASS generated GaokunEcBattery identity + 20ch NTC + bus pacing (tx=%u ntcReads=%llu)\n",
               tx, (unsigned long long)ntcReads.load());
        return 0;
    }

    if (gConcurrentMode) {
        // 4000 ticks -> 200 status publishes cycling ProfileA -> ProfileB -> Absent -> InvalidVoltage
        // while two concurrent reader threads continuously read gaokun_ec_battery_telemetry().
        const BatMode modes[4] = {
            BatMode::ProfileA, BatMode::ProfileB, BatMode::Absent, BatMode::InvalidVoltage
        };
        gLidFeed.reserve(4000);
        for (size_t i = 0; i < 4000; ++i) {
            gLidFeed.push_back({false, 0x02, modes[(i / 20) % 4]});
        }
        gaokun_ec_battery_probe();
        assert(gThreadFn != nullptr);
        std::atomic<bool> done{false};
        std::atomic<uint64_t> sawA{0}, sawB{0}, sawEmpty{0};
        auto reader = [&]() {
            while (!done.load(std::memory_order_acquire)) {
                int t = 0, ma = 0;
                bool tv = false, ac = false, chg = false;
                unsigned mv = 0, pct = 0;
                if (gaokun_ec_battery_telemetry(&t, &tv, &mv, &ma, &pct, &ac, &chg)) {
                    const bool isA = (pct == 80U && mv == 11400U && ma == -1200 &&
                                      tv && t == 269 && !ac && !chg);
                    const bool isB = (pct == 45U && mv == 10800U && ma == 2100 &&
                                      tv && t == 325 && ac && chg);
                    assert((isA || isB) && "Torn EC telemetry snapshot observed!");
                    if (isA) sawA.fetch_add(1, std::memory_order_relaxed);
                    else sawB.fetch_add(1, std::memory_order_relaxed);
                } else {
                    sawEmpty.fetch_add(1, std::memory_order_relaxed);
                }
            }
        };
        std::thread r1(reader), r2(reader);
        try {
            gThreadFn(gThreadArg, 0);
        } catch (const StopLoop &) {}
        done.store(true, std::memory_order_release);
        r1.join();
        r2.join();
        assert(sawA.load() > 0 && sawB.load() > 0 && sawEmpty.load() > 0);
        printf("PASS generated GaokunEcBattery concurrent telemetry consistency (A=%llu B=%llu empty=%llu)\n",
               (unsigned long long)sawA.load(), (unsigned long long)sawB.load(),
               (unsigned long long)sawEmpty.load());
        return 0;
    }

    if (optOut) {
        gBootLidArg = 0U;
        gLidFeed = { {false, 0x02}, {false, 0x00}, {false, 0x00} };
    } else {
        // 0..7: open, closed, closed, err, err, err, open, open (EC fault recovery + lid)
        // 8..20: open; tick=20 (gLidConsumed=21) tests present -> absent transition
        // 21..40: tick=40 (gLidConsumed=41) tests absent -> present recovery
        // 41..60: tick=60 (gLidConsumed=61) tests present -> invalid voltage clearing
        // 61..80: tick=80 (gLidConsumed=81) tests invalid -> present final recovery
        gLidFeed = {
            {false, 0x02, BatMode::ProfileA}, {false, 0x00, BatMode::ProfileA}, {false, 0x00, BatMode::ProfileA},
            {true,  0x00, BatMode::ProfileA}, {true,  0x00, BatMode::ProfileA}, {true,  0x00, BatMode::ProfileA},
            {false, 0x02, BatMode::ProfileA}, {false, 0x02, BatMode::ProfileA},
        };
        for (int i = 8; i < 20; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
        gLidFeed.push_back({false, 0x02, BatMode::Absent});         // tick=20 (gLidConsumed=21)
        for (int i = 21; i < 40; ++i) gLidFeed.push_back({false, 0x02, BatMode::Absent});
        gLidFeed.push_back({false, 0x02, BatMode::ProfileA});       // tick=40 (gLidConsumed=41)
        for (int i = 41; i < 60; ++i) gLidFeed.push_back({false, 0x02, BatMode::ProfileA});
        gLidFeed.push_back({false, 0x02, BatMode::InvalidVoltage}); // tick=60 (gLidConsumed=61)
        for (int i = 61; i < 80; ++i) gLidFeed.push_back({false, 0x02, BatMode::InvalidVoltage});
        gLidFeed.push_back({false, 0x02, BatMode::ProfileA});       // tick=80 (gLidConsumed=81)
    }

    gaokun_ec_battery_probe();
    assert(gThreadFn != nullptr);
    try {
        gThreadFn(gThreadArg, 0);
    } catch (const StopLoop &) {}

    assert(gLidConsumed == gLidFeed.size());
    if (optOut) {
        assert(IOService::gRootDomain.notifications.empty());
        assert(gBacklightLidEvents.empty());
        assert(gaokun_ec_is_lid_closed() == 0U);
        puts("PASS generated GaokunEcBattery gaokun-lid=0 alignment");
    } else {
        assert(gSawFaultClearedAll);
        assert(gSawAbsentClearedAll);
        assert(gSawInvalidClearedAll && gInfoReads == 4U);
        assert(gPollSleeps.size() == gLidFeed.size());
        assert(gPollSleeps[3] == 250U && gPollSleeps[4] == 250U && gPollSleeps[5] == 500U);
        // Clamshell closed then opened notifications delivered to IOPMrootDomain & GaokunBacklight.
        assert(IOService::gRootDomain.notifications.size() == 2U);
        assert(IOService::gRootDomain.notifications[0] == kIOPMClamshellClosed);
        assert(IOService::gRootDomain.notifications[1] == (kIOPMClamshellOpened | (1U << 16)));
        assert(gBacklightLidEvents.size() == 2U);
        assert(gBacklightLidEvents[0] == true && gBacklightLidEvents[1] == false);
        assert(gaokun_ec_is_lid_closed() == 0U);
        // Stage and measured battery properties recovered cleanly after fault, absence, and invalid read.
        char stats[160] = {};
        gaokun_ec_stats(stats, sizeof(stats));
        assert(strstr(stats, "stage=4") != nullptr);
        assert(strstr(stats, "lid=1") != nullptr);
        auto *bat = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
        assert(bat != nullptr);
        assert(bat->name == "AppleSmartBattery");
        assert(bat->installed);
        assertNoSyntheticKeys(bat);
        auto *tv = dynamic_cast<OSBoolean *>(bat->properties->getObject("GaokunBatteryTempValid"));
        assert(tv != nullptr && tv->getValue());
        auto *cs = dynamic_cast<OSBoolean *>(bat->properties->getObject("AppleClamshellState"));
        assert(cs != nullptr && !cs->getValue());
        auto *rv = dynamic_cast<OSNumber *>(bat->properties->getObject("AppleRawBatteryVoltage"));
        assert(rv != nullptr && rv->unsigned32BitValue() == 11400U);
        auto *bd = dynamic_cast<OSDictionary *>(bat->properties->getObject("BatteryData"));
        assert(bd != nullptr);
        auto *bdNom = dynamic_cast<OSNumber *>(bd->getObject("NominalChargeCapacity"));
        assert(bdNom != nullptr && bdNom->unsigned32BitValue() == 5000U);
        auto *bdDes = dynamic_cast<OSNumber *>(bd->getObject("DesignCapacity"));
        assert(bdDes != nullptr && bdDes->unsigned32BitValue() == 5000U);
        int tDeciC = 0, curMa = 0;
        bool tValid = false, ac = true, chg = true;
        unsigned vMv = 0, pct = 0;
        assert(gaokun_ec_battery_telemetry(&tDeciC, &tValid, &vMv, &curMa, &pct, &ac, &chg));
        assert(tValid && tDeciC == 269 && vMv == 11400U && curMa == -1200 && pct == 80U && !ac && !chg);
        puts("PASS generated GaokunEcBattery ASan/UBSan EC fault, absent/invalid clear & recovery suite");
    }
    return 0;
}
""")
            exe = work / "test_ec"
            subprocess.run([
                "clang++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter",
                "-pthread", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                "-I", stubs, "-I", ROOT / "board/gaokun3/native",
                gen / "GaokunEcTest.cpp", harness, "-o", exe,
            ], check=True)
            subprocess.run([exe], check=True)
            subprocess.run([exe, "--lid-off"], check=True)
            subprocess.run([exe, "--lid-gaps"], check=True)
            subprocess.run([exe, "--lid-intermittent"], check=True)
            subprocess.run([exe, "--concurrent"], check=True)
            subprocess.run([exe, "--ntc-and-identity"], check=True)
            subprocess.run([exe, "--ntc-invalid-status"], check=True)
            subprocess.run([exe, "--cell-voltage"], check=True)
            subprocess.run([exe, "--battery-ttl-stall"], check=True)
            subprocess.run([exe, "--identity-cache"], check=True)
            subprocess.run([exe, "--smart-charge"], check=True)
            for mode in (
                "--smart-charge-repro-a",
                "--smart-charge-repro-a-exhaust",
                "--smart-charge-repro-b",
                "--smart-charge-repro-b-exhaust",
                "--smart-charge-supersede",
                "--smart-charge-corrupt-preread",
                "--smart-charge-delay-mismatch",
            ):
                subprocess.run([exe, mode], check=True)

    def test_device_package_smart_charge_options_whitelist(self):
        with tempfile.TemporaryDirectory() as work:
            layout = Path(work) / "layout.json"
            volumes = {k: str(uuid.uuid4()) for k in ("os", "data", "app", "systemos", "container")}
            layout.write_text(json.dumps(dict(volumes, bytes=4096)))
            env = {"GK3_OS": "26C62", "GK3_APFS_LAYOUT": str(layout)}
            with mock.patch.dict(os.environ, env):
                import device_package as package

                daily = (ROOT / "board/gaokun3/configs/rework-daily.args").read_text().strip()
                base_menu = tomllib.loads(package.menu(single=True, flags=daily).decode())["entry"][0]["args"]
                self.assertNotIn("gk-smart-chg=", base_menu)

                for val in ("0", "1", "50", "80", "100"):
                    with self.subTest(valid=val):
                        flags = f"{daily} gk-smart-chg={val}"
                        eff = package.effective(flags)
                        self.assertEqual(eff[package.SMART_CHG], val)
                        self.assertEqual(package.effective(package.compact(package.expand(flags))), eff)
                        menu_args = tomllib.loads(package.menu(single=True, flags=flags).decode())["entry"][0]["args"]
                        self.assertLess(len(menu_args.encode()), 1024)
                        tokens = dict(t.partition("=")[::2] for t in menu_args.split())
                        self.assertEqual(tokens[package.SMART_CHG], val)

                # Dependency guard: non-zero gk-smart-chg requires gaokun-ec=1; 0 is allowed without it.
                self.assertEqual(package.options("gk-smart-chg=0")[package.SMART_CHG], "0")
                for missing_ec in ("gk-smart-chg=1", "gk-smart-chg=80", "gk-smart-chg=100",
                                   "gaokun-ec=0 gk-smart-chg=80"):
                    with self.subTest(missing_ec=missing_ec), self.assertRaises(ValueError):
                        package.options(missing_ec)

                # Reject out-of-range, leading-zero, non-ASCII, malformed, and duplicate values.
                for bad in ("2", "49", "101", "080", "050", "00", "01", "abc", "-80", "+80",
                            "", "80.0", "\u0668\u0660"):
                    with self.subTest(bad=bad), self.assertRaises(ValueError):
                        package.options(f"gaokun-ec=1 gk-smart-chg={bad}")
                for dup in ("gaokun-ec=1 gk-smart-chg=80 gk-smart-chg=100",
                            "gaokun-ec=1 gk-smart-chg=1 gk-smart-chg=0",
                            "gaokun-ec=1 gk-smart-chg"):
                    with self.subTest(dup=dup), self.assertRaises(ValueError):
                        package.options(dup)


if __name__ == "__main__":
    unittest.main()
