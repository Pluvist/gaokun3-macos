# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay pen/hand transitions with real snapshot and both palm policies."""

import subprocess
import tempfile
import unittest
from pathlib import Path

NATIVE = Path(__file__).resolve().parents[1] / "board/gaokun3/native"

HOST = r"""
#include "GaokunPenProtocol.h"
#include "GaokunPenSolver.h"
#include "Himax/GaokunTouchPitchPalm.h"
#include "GaokunPenPalm.h"
#include <cstdio>
#include <initializer_list>

namespace ego_pen {
// Synthetic clock, worker state and mailbox storage. Use 256 ticks per ms
// so the IF0 stamp's discarded low byte doesn't round a boundary case.
static uint64_t nowMs, gLastProximityTime, gLastTipDownTime, gStylusPose, gMcuPacked;
static uint64_t gMcuSlots, gRx0Count, gPressCount;
static uint32_t gMcuSeq, gMcuLiftSeq;
static uint64_t gStylusNoiseHoldTicks = 200 * 256, gStylusNoiseUntil;
static uint32_t gStylusNoiseDrops;
static void storePacket(uint64_t, uint64_t) {} // diagnostic ring only
static PenCtrl gCtrl{};
static int lock, *gLock = &lock;
static uint64_t mach_absolute_time() { return nowMs * 256; }
static void absolutetime_to_nanoseconds(uint64_t dt, uint64_t *ns) {
    *ns = dt * 1000000 / 256;
}
#include "snapshot.inc"
}

using namespace ego_pen;
using namespace gaokun::touch_opt;
#include "if0.inc"
static unsigned failures;
#define CHECK(e) do { if (!(e)) { \
    std::fprintf(stderr, "FAIL line %d (time %llu ms): %s\n", __LINE__, \
                 static_cast<unsigned long long>(nowMs), #e); ++failures; \
} } while (0)

static void handoff(int side, unsigned poseAge) {
    const auto previous = failures;
    StylusPalmFilter filter{};
    StylusPalmState st{};
    const int32_t ids[] = {10, 1};
    const int32_t xs[] = {1280 + side * 570, 1280 - side * 780};
    const int32_t ys[] = {1200, 800};
    bool rejected[kMaxTouchSlots]{};
    gCtrl.flags = kCtrlPalmReject;
    gLastProximityTime = (5000 - poseAge) * 256;
    gLastTipDownTime = 0;
    gStylusPose = packStylusPose(1280, 800, side * 35, 25, true, false);
    gMcuPacked = (5000ULL << 16) | 512; // pressure without matching new XY
    for (unsigned elapsed : {0u, 199u, 200u, 800u}) {
        nowMs = 5000 + elapsed;
        palmSnapshot(st);
        auto r = filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
        CHECK(r.fullWithdraw == (elapsed < 200));
        CHECK(rejected[1] == (elapsed < 200));
        // Only a still-live pose at the initial landing can latch this wrist.
        CHECK(rejected[0] == (elapsed < 200 || poseAge < 800));
        CHECK(r.anyFanRejected == (elapsed >= 200 && poseAge < 800));
        if (elapsed == 200) {
            StylusPalmFilter late{};
            auto first = late.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
            CHECK(!first.fullWithdraw && !first.anyFanRejected && !rejected[0] && !rejected[1]);
        }
    }
    filter.evaluate(st, nullptr, nullptr, nullptr, nullptr, 0, rejected);
    filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
    CHECK(!rejected[0] && !rejected[1]); // lift and ID reuse
    gLastProximityTime = mach_absolute_time();
    palmSnapshot(st);
    filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
    CHECK(rejected[0] && !rejected[1]); // fresh hover re-arms the fan
    if (failures != previous)
        std::fprintf(stderr, "tilt side %d, initial pose age %u ms\n", side, poseAge);
}

static void pressureWithoutPose() {
    StylusPalmFilter filter{};
    StylusPalmState st{};
    const int32_t id = 2, x = 100, y = 200;
    bool rejected[kMaxTouchSlots]{};
    gStylusPose = gLastProximityTime = gLastTipDownTime = 0;
    gMcuPacked = (5000ULL << 16) | 512;
    gCtrl.flags = kCtrlPalmReject;
    for (unsigned elapsed : {0u, 199u, 200u}) {
        nowMs = 5000 + elapsed;
        palmSnapshot(st);
        auto r = filter.evaluate(st, &id, &x, &y, nullptr, 1, rejected);
        CHECK(!st.poseValid && !r.anyFanRejected);
        CHECK(r.fullWithdraw == (elapsed < 200) && rejected[0] == r.fullWithdraw);
    }
    gCtrl.flags = 0;
    gMcuPacked = (nowMs << 16) | 512;
    palmSnapshot(st);
    CHECK(!st.enabled);
}

static void tipExpiry() {
    StylusPalmState st{};
    gCtrl.flags = kCtrlPalmReject;
    gLastProximityTime = gLastTipDownTime = 5000 * 256;
    gStylusPose = packStylusPose(1280, 800, 35, 25, true, true);
    gMcuPacked = 5199ULL << 16; // a zero-pressure packet must not extend either window
    const int32_t ids[] = {1, 10}, xs[] = {500, 1850}, ys[] = {800, 1200};
    bool rejected[kMaxTouchSlots]{};
    for (unsigned elapsed : {199u, 200u, 799u, 800u}) {
        nowMs = 5000 + elapsed;
        palmSnapshot(st);
        CHECK(st.tipDown == (elapsed < 200));
        // Independent landings distinguish expiry from prior sticky decisions.
        StylusPalmFilter first{};
        first.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
        CHECK(rejected[0] == (elapsed < 200) && rejected[1] == (elapsed < 800));
    }
}

static void streamingHandoff(bool newPose) {
    // Same IF0 stream in both trials. Only one trial pairs it with fresh XY.
    // ID 10 was already a wrist. ID 1 arrives in the same sector exactly
    // when the pose expires, while pressure still forces full withdrawal.
    const auto previous = failures;
    StylusPalmFilter filter{};
    StylusPalmState st{};
    const int32_t ids[] = {10, 1}, xs[] = {1850, 1700}, ys[] = {1200, 1100};
    const uint8_t report[] = {0x55, 0, 0, 0, 0, 1, 0, 2, 0, 0, 2};
    bool rejected[kMaxTouchSlots]{};
    gCtrl.flags = kCtrlPalmReject;
    const auto seq = gMcuSeq;
    for (nowMs = 6000; nowMs <= 7000; nowMs += 100) {
        gaokun_pen_report(report, sizeof(report));
        if (nowMs == 6000 || (newPose && nowMs == 6900)) {
            gStylusPose = packStylusPose(1280, 800, 35, 25, true, true);
            gLastProximityTime = gLastTipDownTime = mach_absolute_time();
        }
        palmSnapshot(st);
        const unsigned count = nowMs < 6800 ? 1 : 2;
        auto r = filter.evaluate(st, ids, xs, ys, nullptr, count, rejected);
        CHECK(r.fullWithdraw && rejected[0] && (count == 1 || rejected[1]));
    }
    nowMs = 7199;
    gaokun_pen_report(report, sizeof(report) - 1); // truncated, must not renew
    CHECK(gMcuSeq == seq + 11 && uint16_t(gMcuPacked) == 512);
    palmSnapshot(st);
    const auto held = filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
    CHECK(st.sinceTipMs == 199 && held.fullWithdraw);
    nowMs = 7200;
    palmSnapshot(st);
    auto r = filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
    CHECK(!r.fullWithdraw && r.anyFanRejected && rejected[0]);
    CHECK(rejected[1] == newPose);
    gaokun_pen_disconnected();
    CHECK(!gMcuPacked && !gMcuSlots && !(gStylusPose & kPoseBitTipDown));
    nowMs = 7800; // both poses expired, preserve only prior valid latches
    palmSnapshot(st);
    filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
    CHECK(rejected[0] && rejected[1] == newPose);
    if (failures != previous)
        std::fprintf(stderr, "stream newPose=%d\n", int(newPose));
}

// Feed a real, checksummed SPI payload. The transfer itself is simulated:
// deliver USB during the transfer, then run the worker's post-read logic.
struct BusyRead {
    uint8_t prevFrame[FrameBytes]{};
    solver::TiltState tilt{};
    solver::StaleFilter stale{};
    solver::SmoothFilter smooth{};
    bool inRange = false, touching = false;
    int lastX = 0, lastY = 0, lastTx = 0, lastTy = 0;
    uint64_t validTime = 0, lastActiveTime = 0, releaseAt = 0;
    unsigned playIdx = 0;
    uint32_t lastLiftSeq = gMcuLiftSeq;
    void read(uint64_t endMs, int pressure, unsigned peak, unsigned expectedLeaves = 0) {
        const uint64_t pressMaxAge = 200 * 256, releaseDelay = 30 * 256;
        const PenCtrl ctrl = gCtrl;
        uint64_t now = mach_absolute_time();
        playIdx = 0;
        #include "pre.inc"
        uint8_t frame[FrameBytes] = {0x5a, 0xa5, 0, 0, 20, 0, 30};
        frame[88] = uint8_t(peak);
        frame[89] = uint8_t(peak >> 8);
        unsigned sum = 0;
        for (unsigned i = 4; i < sizeof(frame); i += 2) sum += le16(frame + i);
        frame[2] = uint8_t(0u - sum);
        frame[3] = uint8_t((0u - sum) >> 8);
        const bool hdrOk = frameValid(frame, sizeof(frame));
        CHECK(hdrOk);
        const uint64_t staleLimit = 150 * 256;
        if (pressure >= 0) {
            nowMs = endMs - 1;
            const uint8_t pkt[] = {0x55,0,0,1,0,2,0,3,0,uint8_t(pressure),uint8_t(pressure >> 8)};
            gaokun_pen_report(pkt, sizeof(pkt));
        }
        nowMs = endMs;
        const unsigned pauseMs = 0;
        auto waitScan = [](unsigned) {};
        unsigned leaves = 0;
        auto emitLeave = [&](bool retry = false, uint64_t at = 0) {
            CHECK(!retry && at == mach_absolute_time() && inRange);
            ++leaves;
            #include "clear_pose.inc"
        };
        do {
            #include "post.inc"
        } while (false);
        CHECK(leaves == expectedLeaves);
    }
};

static void busyLease() {
    const auto previous = failures;
    BusyRead worker{};
    StylusPalmState st{};
    StylusPalmFilter filter{};
    gCtrl.flags = kCtrlPalmReject;
    gMcuPacked = gStylusPose = gLastProximityTime = gLastTipDownTime = 0;
    nowMs = 9000;
    worker.read(9050, 512, 1200);
    CHECK(worker.playIdx == 4 && worker.touching && gLastTipDownTime == 9050 * 256);
    worker.read(9060, 0, 1210);
    CHECK(worker.playIdx == 4 && !worker.touching && gLastTipDownTime == 9050 * 256);
    CHECK(gLastProximityTime == 9060 * 256);
    worker.read(9800, 512, 1210, 1); // expired hover, identical SPI despite new pressure
    CHECK(!worker.inRange && !worker.touching);
    CHECK(gLastProximityTime == 9060 * 256 && gLastTipDownTime == 9050 * 256);
    setStylusNoiseHigh(true);
    worker.read(9859, 512, 1300);
    palmSnapshot(st);
    CHECK(st.sinceRangeMs == 799 && st.sinceTipMs == 1);
    const int32_t ids[] = {10, 1}, xs[] = {1280, 1400}, ys[] = {800, 850};
    bool rejected[kMaxTouchSlots]{};
    CHECK(filter.evaluate(st, ids, xs, ys, nullptr, 1, rejected).fullWithdraw);
    worker.read(9860, 512, 1301); // second track arrives at exact pose expiry
    palmSnapshot(st);
    CHECK(gStylusNoiseDrops == 2 && gLastProximityTime == 9060 * 256);
    CHECK(st.sinceRangeMs == 800 && st.sinceTipMs == 1);
    CHECK(filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected).fullWithdraw);
    nowMs = 9999;
    CHECK(isStylusNoiseGated(mach_absolute_time()));
    nowMs = 10000; // noise lease ends before the independent pressure lease
    CHECK(!isStylusNoiseGated(mach_absolute_time()));
    nowMs = 10058;
    palmSnapshot(st);
    CHECK(st.sinceTipMs == 199 && filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected).fullWithdraw);
    nowMs = 10059; // 200 ms since the last IF0 packet, no new accepted XY
    palmSnapshot(st);
    auto r = filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
    CHECK(!r.fullWithdraw && r.anyFanRejected && rejected[0] && !rejected[1]);
    CHECK(!isStylusNoiseGated(mach_absolute_time()));
    worker.read(10060, -1, 1302); // pressure is 201 ms old, fresh hover can latch ID 1
    palmSnapshot(st);
    CHECK(!worker.touching && !st.tipDown && st.sinceRangeMs == 0);
    filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected);
    CHECK(rejected[0] && rejected[1]);
    // Worker admits an IF0 sample at exactly 200 ms; the snapshot counts
    // withdrawal from the last accepted contact, not from its original packet.
    worker.read(10200, 512, 1303);
    worker.read(10399, -1, 1304, 1); // stale XY, but pressure is exactly 200 ms old
    CHECK(worker.touching && gLastTipDownTime == 10399 * 256);
    worker.read(10400, -1, 1305);
    palmSnapshot(st);
    CHECK(!worker.touching && st.sinceTipMs == 1 && st.sinceRangeMs == 0);
    nowMs = 10599;
    palmSnapshot(st);
    CHECK(st.sinceTipMs == 200 && !filter.evaluate(st, ids, xs, ys, nullptr, 2, rejected).fullWithdraw);
    if (failures != previous) std::fprintf(stderr, "busy lease failures=%u\n", failures - previous);
}

static void verifiedWriter() {
    using namespace gkpen;
    // The independent, normalized policy requires a matched tip and verified
    // footprint. A pressure packet alone must not renew that matched pair.
    const PalmCalibration cal{500, 1000, 4000, 5, 10, true, 7};
    const PalmPen pen{1000, 2000, 95, 90, true, true, true, true, 7};
    PalmContact c[] = {{35, 1300, 2800, 4000, true}, {22, 1300, 2800, 4000, true},
                       {73, 1300, 2800, 4000, true}};
    PenPalm gate;
    CHECK(gate.frame(c, 1, false, 99, nullptr, cal) == 0);
    CHECK(gate.frame(c, 2, false, 100, &pen, cal) == 2);
    CHECK(gate.frame(c, 3, false, 101, &pen, cal) == 2); // expired, third track passes
    const PalmContact reordered[] = {c[1], c[2], c[0]};
    CHECK(gate.frame(reordered, 3, false, 102, nullptr, cal) == 1);
    CHECK(gate.frame(nullptr, 0, false, 103, nullptr, cal) == 0);
    CHECK(gate.frame(c, 3, false, 104, nullptr, cal) == 0);
}

int main() {
    for (int side : {-1, 1})
        for (unsigned age : {799u, 800u, 4000u}) handoff(side, age);
    pressureWithoutPose();
    tipExpiry();
    streamingHandoff(false);
    streamingHandoff(true);
    busyLease();
    verifiedWriter();
    if (failures) return 1;
    std::puts("PASS pen palm handoff");
    return 0;
}
"""


class TestPenPalmHandoff(unittest.TestCase):
    def test_handoff(self):
        pen = (NATIVE / "GaokunPen.inc").read_text(encoding="utf-8")

        def function(signature):
            start = pen.index(signature)
            return pen[start:pen.index("\n}", start) + 2] + "\n"

        def section(begin, end):
            start = pen.index(begin)
            return pen[start:pen.index(end, start)]

        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            (work / "snapshot.inc").write_text(
                function("static inline bool isStylusNoiseGated(") +
                function("inline void setStylusNoiseHigh(") +
                function("inline void palmSnapshot("), encoding="utf-8")
            (work / "pre.inc").write_text(section("const uint64_t packed = __atomic_load_n(&gMcuPacked,",
                                                 "if (mseq != lastMcuSeq)"), encoding="utf-8")
            # Omit the diagnostic copy and synchronous HID submission.
            (work / "clear_pose.inc").write_text(
                section("inRange = false;\n        touching = false;", "IOLockLock(gLock);"), encoding="utf-8")
            (work / "post.inc").write_text(
                section("auto leaveDue =", "auto emitLeave =") +
                section("uint64_t latest = __atomic_load_n(&gMcuPacked,", "if (!hdrOk) {") +
                section("const bool same = (memcmp(frame,", "// Publish snapshot for") +
                section("if (same) {", "// 4-slot incell pressure playback") +
                section("inRange = true;\n                touching = contact;", "releaseAt = 0;") +
                "}\n", encoding="utf-8")
            (work / "if0.inc").write_text(
                function('extern "C" void gaokun_pen_report(') +
                function('extern "C" void gaokun_pen_disconnected('), encoding="utf-8")
            src, exe = work / "handoff.cpp", work / "handoff.exe"
            src.write_text(HOST, encoding="utf-8")
            subprocess.run([
                "clang++", "-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                "-I", str(NATIVE), str(src), "-o", str(exe),
            ], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
