// SPDX-License-Identifier: BSD-2-Clause-Patent
// Appended to the generated R35 fixture. Direct CurrentLux injection is a
// negative control, not a claim that macOS routes HID properties this way.
#include "GaokunLidStandby.h"

static void checkDbv(size_t i, uint32_t level) {
    const auto &p = gDcsLog.at(i);
    assert(p.w0 == 0xC0390003U && p.w1 == gaokun_bl::payload(level) && p.dmaLen == 8);
}

static void checkControl(size_t i, bool enabled) {
    const auto &p = gDcsLog.at(i);
    assert(p.w0 == (enabled ? 0x80152453U : 0x80150053U) && p.dmaLen == 4);
}

static void setNumber(IOService *svc, const char *key, uint32_t value) {
    auto *d = OSDictionary::withCapacity(1);
    auto *n = OSNumber::withNumber(value, 32);
    d->setObject(key, n);
    n->release();
    assert(svc->setProperties(d) == kIOReturnSuccess);
    d->release();
}

int main() {
    for (auto &host : gHost) {
        host.regs[0] = 0x20040000U;
        host.regs[1] = 3;
        host.regs[2] = 8;
    }
    gaokun_backlight_probe();
    auto *svc = IOService::gLastRegistered;
    assert(svc && sendBrightness(svc, 1800) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 1800 && gPanelWrOn);
    std::vector<int> trace;
    int lux;
    while (scanf("%d", &lux) == 1) trace.push_back(lux);
    const std::vector<int> expected{68, 0, 100000, 2, -1, 320, -1, 0, -1, 77, 77, -1, 0};
    assert(feof(stdin) && trace == expected);
    auto probe = [&](int level, bool partialWake = false) {
        const size_t writes = gDcsLog.size();
        char before[192], after[192];
        gaokun_bl_stats(before, sizeof(before));
        for (int reading : trace) {
            if (reading >= 0) setNumber(svc, "CurrentLux", uint32_t(reading));
            fireAllReady();
            assert(gDcsLog.size() == writes && gPanelDbv == level);
            assert(gPanelWrOn == (level != 0 || partialWake));
            assert(gaokun_bl_is_off() == (level == 0));
        }
        gaokun_bl_stats(after, sizeof(after));
        assert(!strcmp(before, after)); // including the actual request count
    };
    auto closeVisiblePanel = [] {
        assert(gPanelDbv > 0 && gPanelWrOn);
        const size_t closeStart = gDcsLog.size();
        gaokun_backlight_set_lid(true);
        fireAllReady();
        assert(gDcsLog.size() == closeStart + 2);
        checkDbv(closeStart, 0);
        checkControl(closeStart + 1, false);
    };
    probe(1800);

    // Positive controls use explicit requests, independent of sensor inputs.
    setNumber(svc, "brightness-nits", 5U << 16);
    fireAllReady();
    assert(gPanelDbv == 82 && gPanelWrOn);
    const size_t before = gDcsLog.size();
    for (int level : {4095, 1, 3900, 95}) {
        assert(sendBrightness(svc, level) == kIOReturnSuccess);
    }
    fireAllReady();
    assert(gDcsLog.size() == before + 1 && gPanelDbv == 95);

    // Close mid-fade. A pending request during closure supersedes both the
    // interpolated value and old target. No lux-only update may relight it.
    assert(sendBrightness(svc, 3100, 500) == kIOReturnSuccess);
    fireAllReady();
    auto *fade = findArmedByDelayMs(16);
    assert(fade);
    gNowNs += 16000000ULL;
    fade->fire();
    assert(gPanelDbv > 95 && gPanelDbv < 3100);
    closeVisiblePanel();
    assert(!findArmedByDelayMs(16));
    probe(0);
    const size_t closed = gDcsLog.size();
    assert(sendBrightness(svc, 2400) == kIOReturnSuccess);
    fireAllReady();
    assert(gDcsLog.size() == closed);
    probe(0);
    gaokun_backlight_set_lid(false);
    fireAllReady();
    assert(gDcsLog.size() == closed + 2);
    checkControl(closed, true);
    checkDbv(closed + 1, 2400);
    probe(2400);

    // Force one full busy precheck budget before WRCTRLD or just after it.
    // Compress the lux trace into the retry window. An ignored property
    // must neither steal the timer nor cause a second enable or a flash.
    for (bool partial : {false, true}) {
        closeVisiblePanel();
        const size_t start = gDcsLog.size();
        gBusyAfterWrites = gDsi0WrCount + int(partial);
        gBusyRemaining = gaokun_standby::kDsiBusyRetries + 1;
        gaokun_backlight_set_lid(false);
        fireAllReady();
        auto *retry = findArmedByDelayMs(gaokun_standby::kDsiRetryDelayMs);
        assert(retry && !gBusyRemaining && gDcsLog.size() == start + size_t(partial));
        probe(0, partial);
        assert(retry->armed && retry->delayUs == 10000);
        gNowNs += retry->delayUs * 1000ULL;
        assert(retry->fire() && !retry->armed);
        assert(gDcsLog.size() == start + 2);
        checkControl(start, true);
        checkDbv(start + 1, 2400);
        probe(2400);
    }
    const size_t sleepStart = gDcsLog.size();
    assert(sendBrightness(svc, 0) == kIOReturnSuccess);
    fireAllReady();
    gaokun_backlight_set_lid(true);
    fireAllReady();
    gaokun_backlight_set_lid(false);
    fireAllReady();
    probe(0);
    assert(gDcsLog.size() == sleepStart + 2);
    checkDbv(sleepStart, 0);
    checkControl(sleepStart + 1, false);
    for (auto *timer : IOTimerEventSource::all) assert(!timer->armed);
    assert(gDcsLog.size() == gDcs1.size());
    for (size_t i = 0; i < gDcsLog.size(); ++i) {
        const auto &a = gDcsLog[i], &b = gDcs1[i];
        assert(a.w0 == b.w0 && a.w1 == b.w1 && a.dmaLen == b.dmaLen);
    }
    printf("PASS CurrentLux alone: no request or DCS. Burst, lid, two wake retries, off. "
           "%zu matching packets per DSI host.\n", gDcsLog.size());
}
