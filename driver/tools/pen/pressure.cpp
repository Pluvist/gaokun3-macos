// SPDX-License-Identifier: BSD-2-Clause-Patent
// A foreground, non-seizing input-only probe for the Gaokun3 IF0 child.
// No generic HID enumeration, persistent service, file access or network.
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDLib.h>
#include <chrono>
#include <cstdio>
#include <cstring>
#include "PressureProbe.h"

namespace {
struct Object {
    io_object_t value = IO_OBJECT_NULL;
    Object() = default;
    Object(const Object &) = delete;
    Object &operator=(const Object &) = delete;
    ~Object() { if (value) IOObjectRelease(value); }
    bool is(const char *type) const { return value && IOObjectConformsTo(value, type); }
    bool parentOf(const Object &child) {
        return IORegistryEntryGetParentEntry(child.value, kIOServicePlane, &value) == KERN_SUCCESS;
    }
    bool number(CFStringRef key, int wanted) const {
        CFTypeRef p = IORegistryEntryCreateCFProperty(value, key, kCFAllocatorDefault, 0);
        if (!p) return false;
        int v = 0;
        const bool ok = CFGetTypeID(p) == CFNumberGetTypeID() &&
            CFNumberGetValue(static_cast<CFNumberRef>(p), kCFNumberIntType, &v) && v == wanted;
        CFRelease(p);
        return ok;
    }
};

bool uniqueChild(Object &child) {
    Object it;
    auto match = IOServiceMatching("GaokunStylus");
    if (!match || IOServiceGetMatchingServices(kIOMainPortDefault, match, &it.value) != KERN_SUCCESS)
        return false;
    child.value = IOIteratorNext(it.value);
    Object extra;
    extra.value = IOIteratorNext(it.value);
    return !extra.value && IOIteratorIsValid(it.value) && child.is("GaokunStylus") &&
        child.is("IOHIDDevice") && child.number(CFSTR("VendorID"), 0x12d1) &&
        child.number(CFSTR("ProductID"), 0x10b8);
}

bool checkCover(const Object &child) {
    Object cover, iface;
    if (!cover.parentOf(child) || !cover.is("GaokunCoverIf") ||
        !iface.parentOf(cover) || !iface.is("IOUSBHostInterface") ||
        !iface.number(CFSTR("bInterfaceClass"), 3) ||
        !iface.number(CFSTR("bInterfaceNumber"), 0)) return false;

    // Mirror the driver's physical-device and host checks. Never accept a
    // different interface just because the composite device IDs match.
    Object chain[32];
    const Object *current = &iface;
    bool matched = false;
    for (Object &entry : chain) {
        if (!entry.parentOf(*current)) return false;
        if (!matched && entry.is("IOUSBHostDevice")) {
            if (!entry.number(CFSTR("idVendor"), 0x12d1) ||
                !entry.number(CFSTR("idProduct"), 0x10b8)) return false;
            matched = true;
        }
        if (matched && entry.is("GaokunCoverHost")) return true;
        current = &entry;
    }
    return false;
}

struct Session {
    uint8_t report[gkpen::maxBytes]{};
    gkprobe::PressureProbe probe;
    bool disconnected = false;
    bool configure(const Object &child) {
        CFTypeRef d = IORegistryEntryCreateCFProperty(child.value, CFSTR("ReportDescriptor"),
                                                     kCFAllocatorDefault, 0);
        if (!d) return false;
        bool ok = false;
        if (CFGetTypeID(d) == CFDataGetTypeID()) {
            auto data = static_cast<CFDataRef>(d);
            CFIndex n = CFDataGetLength(data);
            ok = n > 0 && n <= gkpen::descriptorLimit &&
                probe.configure(CFDataGetBytePtr(data), unsigned(n));
        }
        CFRelease(d);
        return ok;
    }
    static void input(void *ctx, IOReturn status, void *, IOHIDReportType type,
                      uint32_t id, uint8_t *data, CFIndex length) {
        auto &s = *static_cast<Session *>(ctx);
        if (s.disconnected) return;
        if (status != kIOReturnSuccess || type != kIOHIDReportTypeInput ||
            length <= 0 || length > gkpen::maxBytes) return s.probe.reject();
        s.probe.receive(id, data, unsigned(length));
    }
    static void removed(void *ctx, IOReturn, void *) {
        static_cast<Session *>(ctx)->disconnected = true;
        CFRunLoopStop(CFRunLoopGetCurrent());
    }
};

int observe() {
    Object child;
    Session session;
    if (!uniqueChild(child) || !checkCover(child)) {
        std::puts("未找到唯一且归属匹配的键盘盖 IF0 压力服务。请确认使用第 9 版内层 5，并接好键盘盖。");
        return 2;
    }
    if (!session.configure(child)) {
        std::puts("未能确认当前压力报告的格式，已停止。");
        return 3;
    }
    IOHIDDeviceRef device = IOHIDDeviceCreate(kCFAllocatorDefault, child.value);
    if (!device || IOHIDDeviceOpen(device, kIOHIDOptionsTypeNone) != kIOReturnSuccess) {
        if (device) CFRelease(device);
        std::puts("系统未能以共享模式打开压力服务，未采集。");
        return 4;
    }
    CFRunLoopRef loop = CFRunLoopGetCurrent();
    IOHIDDeviceRegisterInputReportCallback(device, session.report, sizeof(session.report),
                                           Session::input, &session);
    IOHIDDeviceRegisterRemovalCallback(device, Session::removed, &session);
    IOHIDDeviceScheduleWithRunLoop(device, loop, kCFRunLoopDefaultMode);
    std::puts("请在空白区域轻触、加压、抬笔并重复。15 秒后显示统计。");
    std::fflush(stdout);
    using Clock = std::chrono::steady_clock;
    auto end = Clock::now() + std::chrono::seconds(15);
    while (!session.disconnected) {
        const auto remaining = std::chrono::duration<double>(end - Clock::now()).count();
        if (remaining <= 0) break;
        auto rc = CFRunLoopRunInMode(kCFRunLoopDefaultMode, remaining, false);
        if (rc == kCFRunLoopRunFinished || rc == kCFRunLoopRunStopped) {
            session.disconnected = true;
            break;
        }
    }
    IOHIDDeviceUnscheduleFromRunLoop(device, loop, kCFRunLoopDefaultMode);
    IOReturn closed = IOHIDDeviceClose(device, kIOHIDOptionsTypeNone);
    CFRelease(device);
    Object after;
    if (closed != kIOReturnSuccess || session.disconnected || !uniqueChild(after) ||
        !IOObjectIsEqualTo(child.value, after.value) || !checkCover(after)) {
        std::puts("测试中断或设备有变化，本次结果作废。请重新运行。");
        return 5;
    }
    const auto &p = session.probe;
    std::printf("IF0 reports=%u zero=%u nonzero=%u changes=%u nonzero_to_zero=%u rejected=%u\n",
                p.reports, p.zero, p.nonzero, p.changes, p.releases, p.rejected);
    if (!p.reports) {
        std::puts("没有收到可解析的完整压力报告，无法判断笔压。");
        return 6;
    }
    std::printf("最新压力槽原始峰值 %u，未换算为压感等级。\n", p.peak);
    std::puts("这些统计只反映压力数据，不能确认笔尖位置、书写或防误触。");
    return 0;
}
} // namespace

int main(int argc, char **argv) {
    if (argc != 2 || std::strcmp(argv[1], "--pressure") != 0) {
        std::puts("Usage: gk3-pressure --pressure");
        return 1;
    }
    return observe();
}
