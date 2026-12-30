// SPDX-License-Identifier: BSD-2-Clause-Patent
static IOService *screen;
static unsigned busy, timerCount;
static unsigned gapMs;
static uint64_t readDeadline;
static bool delayedFirstClose;
static bool original, reopened, stayedDark;
static unsigned target = 1800;
static std::string states, batteryStates, scenario;
static IOTimerEventSource *deferred;
static void request(int level) {
    assert(sendBrightness(screen, level) == kIOReturnSuccess);
    fireAllReady();
}

static void fireAfter(IOTimerEventSource *timer, unsigned ms) {
    assert(timer && timer->armed && timer->delayUs == uint64_t(ms) * 1000);
    ++timerCount;
    gNowNs += timer->delayUs * 1000ULL;
    assert(timer->fire());
}

// Run after the second valid open read, before its real lid callback.
// Busy is a time interval independent of how often the driver polls.
static void replayReopen() {
    reopened = true;
    assert(gaokun_bl_is_off() && !gPanelDbv && !gPanelWrOn);
    assert(IOService::gRootDomain.notifications.size() == 2);
    const size_t perf = gPerfPanelOffEvents.size();
    const bool partial = scenario == "partial";
    if (partial) gBusyAfterWrites = gDsi0WrCount + 1;
    gBusyUntilNs = mach_absolute_time() + uint64_t(busy) * NSEC_PER_MSEC;
    fireAllReady();
    for (unsigned i = 0; i < 3; ++i) {
        assert(gaokun_bl_is_off() && !gPanelDbv && gPanelWrOn == partial);
        assert(gPerfPanelOffEvents.size() == perf);
        fireAfter(findArmedByDelayMs(10), 10);
    }
    assert(!findArmedByDelayMs(10));
    deferred = findArmedByDelayMs(50);
    assert(bool(deferred) == (!original && busy > 32));
    if (scenario == "timed") {
        // Four initial attempts of four 200 us-spaced prechecks. Subsequent
        // one-shot retries are a single precheck at 82.4 / 182.4 / 332.4 / 532.4 ms.
        for (unsigned delay : {50U, 100U, 150U, 200U}) {
            if (original || !gaokun_bl_is_off()) break;
            fireAfter(findArmedByDelayMs(delay), delay);
        }
        stayedDark = busy > (original ? 32U : 532U);
    } else if (scenario == "reclose") {
        // Delay the timer until the worker confirms another close.
        stayedDark = true;
        return;
    } else if (scenario == "hard") {
        gInjectHardAckFault = true;
        if (deferred) {
            fireAfter(deferred, 50);
            assert(sendBrightness(screen, 1800) == kIOReturnNotReady);
        }
        stayedDark = true;
    } else {
        const int updated = scenario == "retarget" ? 2200 : 0;
        const size_t packets = gDcsLog.size();
        assert(sendBrightness(screen, updated) == kIOReturnSuccess);
        if (deferred) fireAfter(deferred, 50);
        else gNowNs += 50 * NSEC_PER_MSEC;
        assert(gDcsLog.size() == packets && gPerfPanelOffEvents.size() == perf);
        fireAllReady();
        stayedDark = !updated;
        if (updated) target = updated;
    }
    for (auto *t : IOTimerEventSource::all) assert(!t->armed);
    assert(gPerfPanelOffEvents.size() == perf + (stayedDark ? 0 : 1));
}

void IOSleep(unsigned ms) {
    gNowNs += uint64_t(ms) * NSEC_PER_MSEC;
    if (ms <= 3) {
        // The first close is already on the wire, but its post-transfer
        // pacing sleep can stall before ecReadByte returns to the worker.
        if (scenario == "first-tail" && gLidConsumed == 2 && gLastReqReg == 0x80U) {
            assert(!delayedFirstClose);
            gSleepNs += uint64_t(gapMs) * NSEC_PER_MSEC;
            delayedFirstClose = true;
        }
        // Complete the third lid transaction late, after the worker's poll check.
        if (readDeadline && gLidConsumed == 3) {
            assert(gLastReqReg == 0x80U && mach_continuous_time() <= readDeadline);
            gNowNs += readDeadline - mach_continuous_time();
            readDeadline = 0;
        }
        return;
    }
    assert(gLidConsumed && gLidConsumed <= gLidFeed.size());
    const char c = gTrace[gLidConsumed-1];
    if (c == 'S') gSleepNs += 60001ULL * NSEC_PER_MSEC;
    if (gapMs && gLidConsumed == 2) {
        const uint64_t gap = uint64_t(gapMs) * NSEC_PER_MSEC;
        if (scenario == "read-gap") {
            readDeadline = mach_continuous_time() - uint64_t(ms) * NSEC_PER_MSEC + gap;
        } else if (scenario == "suspend") {
            gSleepNs += gap;
        } else if (scenario == "panel" || scenario == "switch") {
            if (scenario == "panel") {
                request(0);
                assert(gaokun_bl_is_off() && !gPanelDbv && !gPanelWrOn);
            }
            gNowNs += gap;
            if (scenario == "panel") request(1800);
        }
    }
    const bool wakeTest = busy && scenario != "normal";
    if (wakeTest && gLidConsumed == 5) replayReopen();
    if (scenario == "reclose" && gLidConsumed == 7) {
        assert(gaokun_ec_is_lid_closed());
        const size_t perf = gPerfPanelOffEvents.size();
        if (deferred) {
            assert(deferred->armed);
            ++timerCount;
            assert(deferred->fire());
        }
        assert(gPerfPanelOffEvents.size() == perf && !gPanelDbv && !gPanelWrOn);
        stayedDark = false;
    }
    fireAllReady();
    const bool closed = gaokun_ec_is_lid_closed();
    states += closed ? 'C' : 'O';
    auto *battery = dynamic_cast<IOPMPowerSource *>(IOService::gLastRegistered);
    if (scenario == "switch" && (gLidConsumed == 3 || gLidConsumed == 4)) {
        // A short stall alone must not refresh battery history. The next
        // real lid edge reads and publishes the switched charging profile.
        const bool switchedToAc = gBatMode == BatMode::ProfileB;
        const bool ac = gLidConsumed == 4 ? switchedToAc : !switchedToAc;
        assert(battery && battery->extConn == ac && battery->charging == ac);
    }
    auto *flag = battery ? dynamic_cast<OSBoolean *>(battery->properties->getObject("AppleClamshellState"))
                         : nullptr;
    batteryStates += flag ? (flag->getValue() ? 'C' : 'O') : '-';
    if (gLidConsumed == 1 && c == 'O') {
        int temp, ma;
        unsigned mv, pct;
        bool valid, ac, charging;
        const bool ok = gaokun_ec_battery_telemetry(&temp, &valid, &mv, &ma, &pct, &ac, &charging);
        assert(ok == (gBatMode != BatMode::InvalidVoltage));
        if (ok) {
            assert(ac == (gBatMode == BatMode::ProfileB) && charging == ac);
            assert(ma == (ac ? 2100 : -1200));
        }
        request(0);
        assert(!gPanelWrOn && !gPanelDbv && gaokun_bl_is_off());
        gBusyRemaining = wakeTest ? 0 : busy;
        request(1800);
        for (auto *t : IOTimerEventSource::all) {
            while (t->armed) {
                assert(timerCount < (original ? 3U : 7U));
                fireAfter(t, timerCount < 3 ? 10 : 50 * (timerCount - 2));
            }
        }
        // Once the bus is idle again, only the worker keeps running.
        gBusyRemaining = 0;
    }
    const bool stranded = wakeTest ? stayedDark : busy >= (original ? 16U : 20U);
    assert(bool(gaokun_bl_is_off()) == (closed || stranded));
    assert(gPanelDbv == (closed || stranded ? 0 : int(target)));
    assert(gPanelWrOn == (!closed && !stranded));
    if (closed) {
        request(1800);
        assert(!gPanelDbv && !gPanelWrOn);
    }
    if (gLidConsumed >= gLidFeed.size()) throw StopLoop{};
}

int main(int argc, char **argv) {
    assert(argc == 8);
    gTrace = argv[1];
    const BatMode mode = !strcmp(argv[2], "ac") ? BatMode::ProfileB :
                         !strcmp(argv[2], "battery") ? BatMode::ProfileA : BatMode::InvalidVoltage;
    original = !strcmp(argv[3], "original");
    busy = unsigned(atoi(argv[4]));
    scenario = argv[5];
    gapMs = unsigned(atoi(argv[6]));
    if (scenario == "before-reply") gBeforeReplyMs = gapMs;
    if (scenario == "optout") gBootLidArg = 0;
    unsigned waits = 0, errors = 0;
    for (char c : std::string(gTrace)) {
        waits += c == 'T' ? 50000 : c == 'D' ? 49999 : 0;
        errors += c == 'T' || c == 'N';
        const bool stale = scenario == "stale" && gLidFeed.size() == 4;
        const bool switched = scenario == "switch" && gLidFeed.size() >= 2;
        const auto other = mode == BatMode::ProfileA ? BatMode::ProfileB : BatMode::ProfileA;
        gLidFeed.push_back({c == 'N', uint8_t(c == 'C' || c == 'S' ? 0 : 2),
                            stale ? BatMode::InvalidVoltage : switched ? other : mode});
    }
    for (auto &h : gHost) {
        h.regs[0] = 0x20040000U;
        h.regs[1] = 3U;
        h.regs[2] = 8U;
    }
    gaokun_backlight_probe();
    screen = IOService::gLastRegistered;
    assert(screen);
    request(1800);
    gaokun_ec_battery_probe();
    assert(gThreadFn);
    try { gThreadFn(gThreadArg, 0); } catch (const StopLoop &) {}
    uint32_t errs = 0;
    gaokun_ec_bus_stats(nullptr, &errs, nullptr, nullptr);
    assert(gLidConsumed == gLidFeed.size() && waits == gWaited && errors == errs);
    auto &events = IOService::gRootDomain.notifications;
    const std::string trace(gTrace);
    std::string expected(trace.size(), 'O');
    if (trace == "OCCOOCCOO") expected = "OOCCOOCCO";
    // A single intermittent read needs one more open before resuming.
    if (trace == "OCCOTO") expected = original ? "OOCCCO" : "OOCCCC";
    if (trace == "OCCOTOO") expected = original ? "OOCCCOO" : "OOCCCCO";
    if (trace == "OCTCTCTCCOO") expected = original ? "OOOCCCCCCCO" : "OOOOOOOOCCO";
    if (trace == "TTTCOO") expected = "OOOCCO";
    if (trace == "OCCTTTTTT") expected = "OOCCCCCCC";
    if (trace == "OCTCCOO") expected = original ? "OOOCCCO" : "OOOOCCO";
    if (trace == "COO") expected = "CCO";
    if (trace == "OCCNTTTOO") expected = "OOCCCCCCO";
    if (trace == "OCCOO") expected = "OOCCO";
    if (trace == "OCCOOOO") expected = "OOCCOOO";
    if (original && (trace == "OCTC" || trace == "OCNC" || trace == "OCTTC"))
        expected.back() = 'C';
    if (original && trace == "OSCO") expected = "OOCC";
    if (scenario == "stale") expected = "OOCC" + std::string(17, 'O');
    if (gapMs) {
        assert(delayedFirstClose == (scenario == "first-tail"));
        assert(!gBeforeReplyMs && !readDeadline && strlen(argv[7]) == trace.size());
        expected = argv[7];
        if (states != expected)
            fprintf(stderr, "%s %ums %s: expected %s, got %s\n", argv[5], gapMs, gTrace,
                    expected.c_str(), states.c_str());
    }
    assert(states == expected);
    if (scenario == "stale") {
        assert(batteryStates == "OO" + std::string(18, 'C') + "O");
    } else if (mode == BatMode::InvalidVoltage || trace == "TTTTTT") {
        assert(batteryStates == std::string(trace.size(), '-'));
    } else if (scenario == "optout") {
        assert(batteryStates == "OOCCOO");
    } else if (trace == "TTTCOO") {
        assert(batteryStates == "---CCO");
    } else {
        assert(batteryStates == expected);
    }
    size_t n = 0;
    char last = 'O';
    for (char s : expected) {
        if (s != last) {
            assert(n < events.size());
            assert(events[n++] == (s == 'C' ? kIOPMClamshellClosed : kIOPMClamshellOpened | (1U<<16)));
            last = s;
        }
    }
    assert(n == events.size());
    if (trace == "TTTTTT") assert(gPerfPanelOffEvents.empty());
    else assert(!gPerfPanelOffEvents.empty() && gPerfPanelOffEvents.back() == bool(gaokun_bl_is_off()));
    assert(reopened == (busy && scenario != "normal"));
    printf("%s %s %s %s batteryLid=%s errs=%u events=%zu %s %s=%u timers=%u dbv=%d\n",
           argv[3], argv[2], gTrace, states.c_str(), batteryStates.c_str(), errs, n, argv[5],
           reopened ? "busyMs" : "busyReads", busy, timerCount, gPanelDbv);
    if (busy && !gPanelDbv && (scenario == "normal" || scenario == "timed")) {
        if (gBusyUntilNs > mach_absolute_time()) gNowNs = gBusyUntilNs;
        request(1800);
        assert(gPanelWrOn && gPanelDbv == 1800 && !gaokun_bl_is_off());
    }
}
