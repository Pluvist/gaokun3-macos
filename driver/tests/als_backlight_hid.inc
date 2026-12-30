// SPDX-License-Identifier: BSD-2-Clause-Patent
// Appended to the IOHID host fixture. Each output line is an observation,
// not a brightness request. A missing reading never becomes a zero-lux event.
#include "GaokunSlpiQmi.h"
namespace {
using namespace gaokun::slpi_qmi;
#include "qmi_packet.inc"
}

int main(int argc, char **argv) {
    assert(argc == 2);
    gPlatform = new IOService();
    gSlpiReady = true;
    auto sample = [](uint32_t seq, int32_t mlux) {
        gLiveSample = {seq, mlux, 0, 3, gClockMs, gClockMs * 1000000ULL, false};
    };
    sample(1, 68000);
    gPrePresent = !strcmp(argv[1], "enabled");
    gPreValue = 0;
    gaokun_slpi_als_poll_start();
    if (!gPrePresent) {
        assert(gRegisteredAls.empty() && !gLastTimer && !gKextLoads);
        gPlatform->release();
        return 0;
    }
    assert(gRegisteredAls.size() == 1 && gRegisteredNubs.size() == 1);
    auto *als = gRegisteredAls.front();
    auto read = [&](int lux) {
        auto *ev = als->copyEvent(kEventTypeAmbientLight, nullptr, 0);
        if (lux < 0) {
            assert(!ev);
            return;
        }
        assert(ev && static_cast<FakeAlsEvent *>(ev)->level == uint32_t(lux));
        ev->release();
    };
    auto tick = [&](int lux) {
        read(lux);
        assert(gLastTimer && gLastTimer->armed_);
        const size_t before = gDispatched.size();
        gLastTimer->fire();
        if (lux < 0) {
            assert(!als->getProperty("CurrentLux") && gDispatched.size() == before);
            puts("-1");
        } else {
            assert(getU32Prop(als, "CurrentLux") == uint32_t(lux));
            assert(gDispatched.size() == before + 1);
            const auto &e = gDispatched.back();
            assert(e.level == uint32_t(lux) && e.ts == gLiveSample.sampleAbs);
            printf("%u\n", e.level);
        }
        assert(gLastTimer->armed_ && gLastTimer->lastTimeoutMs_ == 500);
    };
    gClockMs += 50;
    tick(68);
    gClockMs += 500;
    sample(2, 0);
    tick(0); // full cover, still a valid reading
    gClockMs += 500;
    sample(3, 100000000);
    tick(100000);

    // Multiple changes between two ticks are visible to synchronous reads.
    // The timer publishes the latest snapshot, not a queue of all samples.
    gClockMs += 100;
    sample(4, 1000);
    read(1);
    gClockMs += 100;
    sample(5, 90000000);
    read(90000);
    gClockMs += 300;
    sample(6, 2000);
    tick(2);
    assert(gDispatched.size() == 4);

    gClockMs += 500;
    sample(7, -1);
    tick(-1);
    gClockMs += 500;
    sample(8, 320000);
    tick(320);
    gClockMs += 500;
    gLiveSample.fault = true;
    tick(-1);
    // A rejected wire measurement differs from an explicitly failed read.
    // Exercise the real parser. Model only the timestamp handoff from the
    // SLPI worker, which advances on a changed measurement count.
    SscTracker tracker{};
    tracker.alsFound = true;
    tracker.alsSuid = {1, 2};
    tracker.alsMeasCnt = gLiveSample.seq;
    // The DSP stamps measurements independently of the host's clock.
    uint64_t sequenceTime = 12345678;
    auto measure = [&](uint32_t bits, bool repeat = false) {
        uint8_t data[16];
        PbWriter w{data, 0, sizeof(data), false};
        w.putTag(1, 5);
        w.putFixed32(bits);
        w.putTag(2, 0);
        w.putVarint(3);
        assert(!w.err);
        if (!repeat) ++sequenceTime;
        auto packet = buildIndicationQmi(kQmiMsgRepSmall, tracker.alsSuid, kMsgRepMeas,
                                         data, w.pos, false, sequenceTime);
        assert(tracker.parseSdu(packet.data(), static_cast<uint32_t>(packet.size())));
        if (tracker.alsMeasCnt != gLiveSample.seq)
            sample(tracker.alsMeasCnt, tracker.alsMilliLux);
    };
    gClockMs += 500;
    measure(0);
    assert(tracker.alsMeasCnt == 9 && tracker.alsMilliLux == 0);
    tick(0);
    const auto coveredAt = gClockMs;
    // Replaying the same valid measurement must not extend the HID lifetime.
    ++gClockMs;
    measure(0, true);
    assert(tracker.alsMeasCnt == 9 && gLiveSample.sampleMs == coveredAt);
    for (uint32_t bad : {0xbf800000U, 0x7fc00000U}) { // -1 lux, NaN
        gClockMs += 500;
        measure(bad);
        assert(tracker.alsMeasCnt == 9 && tracker.alsMilliLux == 0);
        assert(gLiveSample.sampleMs == coveredAt);
        read(0);
    }
    // Delayed timer after a gap. Bad frames cannot renew the covered sample.
    gClockMs = coveredAt + 10000;
    read(0);
    ++gClockMs;
    tick(-1);
    gClockMs += 500;
    measure(0x42990000U); // 76.5 lux
    assert(tracker.alsMeasCnt == 10 && tracker.alsMilliLux == 76500);
    tick(77);

    // A previously dark sample alone cannot expose accidental zeroing.
    // Reject bad frames over a nonzero sample while the timer keeps running.
    const auto brightAt = gClockMs;
    const size_t published = gDispatched.size();
    for (uint32_t bad : {0xbf800000U, 0x7fc00000U}) {
        gClockMs += 500;
        measure(bad);
        assert(tracker.alsMeasCnt == 10 && tracker.alsMilliLux == 76500);
        assert(gLiveSample.sampleMs == brightAt);
        if (gClockMs == brightAt + 500) {
            read(77);
            gLastTimer->fire();
            assert(gDispatched.size() == published && getU32Prop(als, "CurrentLux") == 77);
        } else {
            tick(77); // one heartbeat, still bearing the old timestamp
            assert(gDispatched.back().ts == brightAt * 1000000ULL);
        }
    }
    gClockMs = brightAt + 10000;
    read(77);
    ++gClockMs;
    tick(-1);
    gClockMs += 500;
    measure(0);
    assert(tracker.alsMeasCnt == 11 && tracker.alsMilliLux == 0);
    tick(0); // fresh darkness after expiry is a real reading
    als->stop(gRegisteredNubs.front());
    als->detach(gRegisteredNubs.front());
    gRegisteredNubs.front()->stop(gPlatform);
    gRegisteredNubs.front()->detach(gPlatform);
    delete gFakeEsMeta;
    gPlatform->release();
}
