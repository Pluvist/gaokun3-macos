// SPDX-License-Identifier: BSD-2-Clause-Patent
// The driver supplies the whole worker, mailbox callbacks, point ring, solver,
// pressure decoder, pose packing and frame validation. No device is opened.
#include "GaokunPenProtocol.h"
#include "GaokunPenSolver.h"
#include "Himax/GaokunTouchPitchPalm.h"
#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <string>

using wait_result_t = int;
using IOLock = int;
static int lockDepth = 0;
static void IOLockLock(IOLock *) { assert(++lockDepth == 1); }
static void IOLockUnlock(IOLock *) { assert(--lockDepth == 0); }
static int current_thread() { return 0; }
static void thread_set_thread_name(int, const char *) {}
static void IOLog(const char *, ...) {}
static void gaokun_input_activity() {}
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *ticks) { *ticks = ns; }
static uint64_t clockNs;
static uint64_t mach_absolute_time() { return clockNs; }
static struct { bool ready; } gTouch;
namespace GaokunTouchStats { static bool get(bool flag) { return flag; } }

namespace ego_pen {
namespace {
#include "pen_state.inc"
}
}
#include "pen_if0.inc"

namespace ego_pen {
namespace {
struct StreamRequest { GkStream *oldptr; size_t oldlen; };
static int exportBytes(StreamRequest *req, const void *p, size_t n) {
    assert(!lockDepth && n == sizeof(GkStream) && n == req->oldlen);
    std::memcpy(req->oldptr, p, n);
    return 0;
}
#define SYSCTL_HANDLER_ARGS (StreamRequest *req)
#define SYSCTL_OUT exportBytes
#include "pen_stream.inc"
#undef SYSCTL_OUT
#undef SYSCTL_HANDLER_ARGS

static GkStream readStream() {
    GkStream stream{};
    StreamRequest request{&stream, sizeof(stream)};
    assert(sysctlStream(&request) == 0);
    assert(stream.version == 4 && stream.total == gPositionCount);
    return stream;
}

enum : unsigned {
    Reject = 1, HidOff = 2, Lid = 4, NotReady = 8, ZeroFirst = 16,
    DetachFirst = 32, Eraser = 64, DuringRead = 128, Truncate = 256,
    Foreign = 512, InspectLeave = 1024, ZeroInLeave = 2048,
    DetachInLeave = 4096, RetouchInLeave = 8192, ExpectCurrent = 16384,
    Tilt = 32768, Tx2 = 65536, ExpectTilt = 131072, InspectPoint = 262144,
    InspectBeforeRead = 524288, Barrel = 1U << 20, Adaptive = 1U << 21,
    FlatPressure = 1U << 22, InspectBarrelUp = 1U << 23, RetouchInBarrel = 1U << 24
};
struct Scan {
    int column;          // 0 = bad checksum, -1 = valid frame without anchor
    int force = -1;      // -1 = IF0 silent
    unsigned actions = 0;
    unsigned deltaMs = 5;
    unsigned stallMs = 0; // synchronous handleReport time on a leave or barrel retry
    unsigned readMs = 0;  // elapsed time between IF0 and completed SPI read
    int wantFlags = -1, wantPressure = -1; // optional exact in-range HID values
    int peak = 4000, right = 0, below = 0, barrelSide = 1, barrelPeak = 4000;
};
static Scan sample(int column, int force, unsigned actions, int flags, int pressure) {
    return {column, force, actions | InspectPoint, 5, 0, 0, flags, pressure};
}
struct Done {};
static const Scan *nextScan, *endScan;
static Scan scan;
static std::string accepted, attempts;
static PenHidReport last;
static PenHidReport trace[12];
static bool hidValid, visibleOnLeave;
static unsigned inspected;

static void inspectLeave() {
    const auto stream = readStream();
    ++inspected;
    if (!stream.total) {
        visibleOnLeave = false;
        return;
    }
    const auto &point = stream.points[(stream.total - 1) % 12];
    // An aged-out slot is also zero-filled, but is not evidence of a leave.
    if (!point.time || point.flags || point.pressure) visibleOnLeave = false;
}

static void packet(int pressure) {
    uint8_t bytes[11] = {0x55, 7, 13, 255, 1, 33, 0, 17, 0,
                         uint8_t(pressure), uint8_t(pressure >> 8)};
    if (scan.actions & FlatPressure) {
        for (unsigned i = 3; i < 9; i += 2) {
            bytes[i] = bytes[9];
            bytes[i + 1] = bytes[10];
        }
    }
    if (scan.actions & Foreign) bytes[0] = 0x54;
    gaokun_pen_report(bytes, (scan.actions & Truncate) ? 10 : 11);
}
static void updateIF0() {
    if (scan.actions & ZeroFirst) packet(0);
    if (scan.actions & DetachFirst) gaokun_pen_disconnected();
    if (scan.force >= 0) packet(scan.force);
}
static void advance() {
    if (nextScan == endScan) throw Done{};
    scan = *nextScan++;
    clockNs += uint64_t(scan.deltaMs) * 1000000;
    gTouch.ready = !(scan.actions & NotReady);
    gCtrl.flags = (scan.actions & Adaptive ? 0U : (1U << 8))
                 | (scan.actions & HidOff ? 0U : kCtrlHidEnable)
                 | (scan.actions & Barrel ? kCtrlBarrel : 0U)
                 | (scan.actions & Tilt ? kCtrlTiltEnable : 0U)
                 | (scan.actions & Eraser ? kCtrlEraser : 0U);
    if (!(scan.actions & DuringRead)) updateIF0();
}
static unsigned gaokun_ec_is_lid_closed() { return scan.actions & Lid; }
static bool opening;
static unsigned lidSleep;
static unsigned gaokun_ec_lid_recheck_ms() { return opening ? 16U : 125U; }
static void IOSleep(unsigned ms) {
    if (scan.actions & Lid) lidSleep = ms;
    assert(!lockDepth); advance();
}

struct Slave {
    State open() const { return ready; }
    State initSlaveRegs() const { return ready; }
    unsigned icid() const { return 0; }
    unsigned rawOutSel() const { return 0; }
    const unsigned *savedPins() const { static unsigned pins[5]{}; return pins; }
    bool irqLatched() const { return false; }
    bool edgePending() const { return false; }
    bool levelLow() const { return false; }
    FrameStatus lastFrameStatus() const { return kFrameValid; }
    unsigned csumBadCount() const { return 0; }
    unsigned busFillerCount() const { return 0; }
    void frame(uint8_t *p) const {
        if (scan.actions & InspectBeforeRead) inspectLeave();
        if (scan.actions & DuringRead) updateIF0();
        clockNs += uint64_t(scan.readMs) * 1000000;
        std::memset(p, 0, FrameBytes);
        p[0] = 0x5a; p[1] = 0xa5;
        p[4] = scan.column < 0 ? 0xff : 15;
        p[6] = uint8_t(scan.column);
        p[170] = p[172] = 0xff;
        auto put = [&](unsigned offset, int value) {
            p[offset] = uint8_t(value);
            p[offset + 1] = uint8_t(value >> 8);
        };
        put(88, scan.peak);
        put(90, scan.right);
        put(106, scan.below);
        if (scan.actions & Tx2) {
            // Offset barrel in both axes, leaving the tip grid identical.
            p[170] = uint8_t(15 - scan.barrelSide);
            p[172] = uint8_t(scan.column + scan.barrelSide);
            put(254, scan.barrelPeak);
        }
        unsigned sum = 0;
        for (unsigned i = 4; i < FrameBytes; i += 2) sum += le16(p + i);
        p[2] = uint8_t(-sum); p[3] = uint8_t((-sum) >> 8);
        if (!scan.column) p[2] ^= 1;
        assert(frameValid(p, FrameBytes) == (scan.column != 0));
    }
};

struct GaokunPen {
    struct Buffer {
        PenHidReport report{};
        void *getBytesNoCopy() { return &report; }
        void setLength(unsigned n) { assert(n == sizeof(report)); }
    } storage, *reportBuf = &storage;
    enum { kIOHIDReportTypeInput = 1, kIOReturnSuccess = 0 };
    bool isInactive() const { return false; }
    void reportIrqStats(bool, unsigned, unsigned, unsigned, unsigned, unsigned) {}
    int handleReport(Buffer *buffer, int type, int options) const {
        assert(type == kIOHIDReportTypeInput && options == 0);
        const auto &r = buffer->report;
        assert(!lockDepth && r.reportId == 1);
        const char kind = !r.flags ? '-' : (r.flags & 8) ? 'E' : (r.flags & 1) ? 'D' : 'H';
        attempts += kind;
        if (r.flags) {
            if (scan.actions & InspectBarrelUp) {
                ++inspected;
                PenHidReport up = last;
                up.flags &= ~2U;
                if (!(last.flags & 2U) || std::memcmp(&up, &r, sizeof(up))) hidValid = false;
                if (scan.actions & RetouchInBarrel) {
                    clockNs += uint64_t(scan.stallMs) * 1000000;
                    packet(0);
                    packet(1);
                }
            }
            if (scan.wantFlags >= 0 && (r.flags != scan.wantFlags || r.pressure != scan.wantPressure)) {
                std::printf("HID col=%d flags=%02x/%02x pressure=%u/%d\n", scan.column,
                            unsigned(r.flags), unsigned(scan.wantFlags), unsigned(r.pressure), scan.wantPressure);
                hidValid = false;
            }
            gaokun::touch_opt::StylusPalmState pose{};
            gaokun::touch_opt::unpackStylusPose(gStylusPose, pose);
            if (bool(r.tiltX || r.tiltY) != bool(scan.actions & ExpectTilt) ||
                r.tiltX != -pose.palmTiltX || r.tiltY != -pose.palmTiltY) {
                std::printf("TILT hid=%d,%d palm=%d,%d flags=%u\n", r.tiltX, r.tiltY,
                            pose.palmTiltX, pose.palmTiltY, scan.actions);
                hidValid = false;
            }
            if (scan.actions & InspectPoint) {
                const auto stream = readStream();
                ++inspected;
                assert(stream.total);
                const auto &p = stream.points[(stream.total - 1) % 12];
                assert(p.x == r.x && p.y == r.y && p.flags == (r.pressure ? 3U : 1U));
                if (scan.wantFlags >= 0 && scan.force >= 0) assert(p.pressure == unsigned(scan.force));
            }
        }
        if (!r.flags) {
            // IF0 and a reader can run while the worker waits in handleReport.
            if (scan.actions & InspectLeave) inspectLeave();
            if (!(scan.actions & RetouchInBarrel)) clockNs += uint64_t(scan.stallMs) * 1000000;
            if (scan.actions & ZeroInLeave) packet(0);
            if (scan.actions & DetachInLeave) gaokun_pen_disconnected();
            if (scan.actions & RetouchInLeave) { packet(0); packet(3700); }
        }
        if (scan.actions & Reject) return 1;
        if (!r.flags && (!last.flags || r.x != last.x || r.y != last.y)) hidValid = false;
        if (bool(r.pressure) != bool(r.flags & 9) || r.pressure > 4095) hidValid = false;
        last = r;
        assert(accepted.size() < 12);
        trace[accepted.size()] = r;
        accepted += kind;
        return kIOReturnSuccess;
    }
#include "pen_emit.inc"
};
static GaokunPen *publishPenHid() { static GaokunPen device; return &device; }
#include "pen_worker.inc"

static unsigned cases, failures;
static void check(const char *name, std::initializer_list<Scan> input,
                  const char *wantHid, const char *wantStream, const char *wantAttempts = nullptr) {
    static IOLock lock;
    gLock = &lock;
    clockNs = 1000000000;
    gaokun_pen_disconnected();
    std::memset(gPositions, 0, sizeof(gPositions));
    std::memset(gPackets, 0, sizeof(gPackets));
    gPalmWindowTicks = 160000000;
    gSerial = gLastSysctlRead = gStylusPose = 0;
    gPositionCount = 0;
    gDiag = {};
    accepted.clear();
    std::memset(trace, 0, sizeof(trace));
    attempts.clear();
    last = {};
    hidValid = visibleOnLeave = true;
    inspected = 0;
    nextScan = input.begin();
    endScan = input.end();
    advance();
    try { worker(nullptr, 0); }
    catch (Done &) {}
    assert(!lockDepth && gPositionCount <= 12);
    const auto stream = readStream();
    const bool current = !(scan.actions & ExpectCurrent) ||
                         (stream.total && stream.points[(stream.total - 1) % 12].time == clockNs &&
                          stream.points[(stream.total - 1) % 12].pressure == unsigned(scan.force));
    uint64_t reversalNs = 0;
    unsigned expectInspect = 0;
    for (const Scan &step : input) {
        if (step.actions & InspectLeave) ++expectInspect;
        if (step.actions & InspectPoint) ++expectInspect;
        if (step.actions & InspectBeforeRead) ++expectInspect;
        if (step.actions & InspectBarrelUp) ++expectInspect;
    }
    std::string points;
    for (unsigned i = 0; i < gPositionCount; ++i) {
        const auto &p = gPositions[i];
        assert(p.flags == 0 || p.flags == 1 || p.flags == 3);
        assert(bool(p.pressure) == bool(p.flags & 2));
        if (i && gPositions[i-1].time > p.time) reversalNs = gPositions[i-1].time - p.time;
        assert(p.time && clockNs >= p.time);
        if (clockNs - p.time <= 160000000) {
            const auto &s = stream.points[i];
            assert(s.time == p.time && s.x == p.x && s.y == p.y &&
                   s.pressure == p.pressure && s.flags == p.flags);
        } else assert(stream.points[i].time == 0);
        points += !p.flags ? '-' : p.flags == 3 ? 'D' : 'H';
    }
    ++cases;
    const bool ok = hidValid && !reversalNs && visibleOnLeave && inspected == expectInspect && current &&
                    accepted == wantHid && points == wantStream &&
                    attempts == (wantAttempts ? wantAttempts : wantHid) &&
                    gDiag.hidReports == accepted.size();
    if (!ok) ++failures;
    std::printf("%s %s hid=[%s] points=[%s] attempts=[%s] valid=%d reversal_ns=%llu observed=%u/%u current=%d\n",
                ok ? "PASS" : "FAIL", name, accepted.c_str(), points.c_str(), attempts.c_str(),
                hidValid, static_cast<unsigned long long>(reversalNs),
                visibleOnLeave ? inspected : 0, expectInspect, current);
}

// Synthetic TX1 weights, fixed anchor and flat IF0. A fresh single-frame
// replay gives the unsmoothed target, not a measurement of physical accuracy.
static Scan diagonal(int i, unsigned ms = 5) {
    Scan s{25, 600, FlatPressure | InspectPoint, ms};
    s.peak = 8000 + i;
    s.right = 200 + 32 * i;
    s.below = 180 + 20 * i;
    return s;
}

static Scan pose(int i, int side, bool down = true) {
    Scan s{25, down ? 600 : 0, FlatPressure | Tilt | InspectPoint | ExpectTilt};
    s.peak += i; // change ADC value, keep the same TX1 centroid
    if (side) {
        s.actions |= Tx2;
        s.barrelSide = side;
    }
    return s;
}

static int xyError(const PenHidReport &a, const PenHidReport &b) {
    return std::max(std::abs(int(a.x) - b.x), std::abs(int(a.y) - b.y));
}
static int tiltError(const PenHidReport &a, const PenHidReport &b) {
    return std::max(std::abs(int(a.tiltX) - b.tiltX), std::abs(int(a.tiltY) - b.tiltY));
}

static void delayedTilt(int side) {
    const Scan fresh = pose(6, -side);
    check("fresh_reference", {fresh}, "D", "D");
    const auto cold = last;
    Scan weak = pose(5, -side);
    weak.barrelPeak = 99; // TX2 anchor present, below solveTx2's first accepted peak
    for (int peak : {2, 3}) {
        const Scan missing = pose(4, 0);
        // Fill the point ring. Exercise both absent and unusable first TX2.
        check("delayed_retouch", {pose(1,side),pose(2,side),pose(peak,0,false),
                                  peak == 2 ? weak : missing,peak == 2 ? missing : weak,
                                  fresh,pose(7,-side),pose(8,-side),pose(9,-side),
                                  pose(10,-side),pose(11,-side),pose(12,-side)},
              "DDHDDDDDDDDD", "DDHDDDDDDDDD");
        // The first two new points have no usable TX2. Once TX2 returns,
        // the angle must catch up, while revise() still limits XY movement
        // within the stroke (15 sensor units per axis, at most 7 HID units).
        int angle = 0, step = 0;
        bool monotone = true;
        for (int i = 5; i < 12; ++i) {
            angle = std::max(angle, tiltError(trace[i], cold));
            step = std::max(step, xyError(trace[i], trace[i-1]));
            if (xyError(trace[i], cold) > xyError(trace[i-1], cold)) monotone = false;
        }
        std::printf("METRIC delayed side=%d held=%d deg=%d xy=%d step=%d end_xy=%d\n",
                    side, peak == 2, angle, xyError(trace[5], cold), step, xyError(trace[11], cold));
        ++cases;
        if (tiltError(trace[3], trace[1]) || tiltError(trace[4], trace[1]) ||
            xyError(trace[3], trace[1]) || xyError(trace[4], trace[1]) ||
            angle || step > 7 || !monotone || xyError(trace[11], cold) >= xyError(trace[4], cold)) {
            ++failures;
            std::printf("FAIL delayed_retouch held=(%d,%d) resumed=(%d,%d) cold=(%d,%d) step=%d\n",
                        trace[4].tiltX, trace[4].tiltY, trace[5].tiltX, trace[5].tiltY,
                        cold.tiltX, cold.tiltY, step);
        }
    }
    // Removing the lift must keep the same angle history as uninterrupted
    // contact. Missing TX2 alone is not a stroke boundary.
    check("tilt_continuous", {pose(1,side),pose(2,side),fresh}, "DDD", "DDD");
    const auto continuous = last;
    check("tilt_gap_in_stroke", {pose(1,side),pose(2,side),pose(4,0),weak,fresh},
          "DDDDD", "DDDDD");
    assert(tiltError(continuous, cold) > 0 && !tiltError(last, continuous));
}

// Two in-range lifts one sample apart. A changed TX2 can make the second
// hover a distinct frame while its TX1 is held by the stale filter.
static void interleavedRetouch(int side) {
    Scan first = pose(1, side), hover = pose(2, 0, false);
    first.actions |= Barrel;
    hover.actions |= Barrel;
    Scan missed = hover;
    missed.actions &= ~(Barrel | InspectPoint);
    Scan resumed = pose(4, -side);
    resumed.column = 26;
    resumed.force = 1;
    check("interleave_reference", {resumed}, "D", "D");
    const auto cold = last;
    Scan held = pose(3, side);
    held.column = 26;
    check("interleave_held_reference", {held}, "D", "D");
    const auto sameAngle = last;
    // A real expiry must drop the old angle, even when IF0 retouches
    // inside the deferred release and the first new TX1 arrives alone.
    Scan eraser = sample(26, 1, Eraser|Tilt|Barrel, 0x1e, 1);
    Scan follow = resumed;
    follow.actions |= Barrel;
    follow.force = -1; // Tool stays latched after the control changes back.
    check("expired_eraser_reference", {eraser, follow}, "EE", "DD");
    const PenHidReport reference[] = {trace[0], trace[1]};
    eraser.force = -1;
    const Scan stalled{0,0,Tilt|ExpectTilt|InspectBarrelUp|RetouchInBarrel|InspectLeave,5,141};
    check("expired_eraser_retouch", {first,hover,missed,stalled,eraser,follow},
          "DHH-EE", "DH-DD");
    if (accepted == "DHH-EE" && gPositionCount == 5) {
        assert(!std::memcmp(trace + 4, reference, sizeof(reference)));
        std::printf("METRIC interleave expired side=%d leave_to_entry_ns=%llu\n", side,
                    static_cast<unsigned long long>(gPositions[3].time - gPositions[2].time));
    }
    for (bool weak : {false, true}) {
        Scan entry = pose(3, weak ? -side : 0);
        entry.barrelPeak = 99;
        entry.column = 26;
        entry.force = 1;
        entry.actions |= Eraser | DuringRead;
        Scan lift = pose(3, -side, false);
        lift.column = 26;
        lift.actions |= Eraser;
        // No button retry here. Isolate correction history from HID ordering.
        check("double_retouch", {first, hover, entry, lift, resumed}, "DHEHD", "DHDHD");
        const int lag = xyError(last, cold);
        const int angle = tiltError(last, cold);
        std::printf("METRIC interleave side=%d weak=%d first_xy=%d deg=%d\n",
                    side, weak, lag, angle);
        ++cases;
        if (lag || angle || xyError(trace[2], sameAngle) || tiltError(trace[2], sameAngle) ||
            trace[2].flags != 0x1c || trace[2].pressure != 1 || trace[3].flags != 0x14 ||
            last.flags != 0x11 || last.pressure != 1) {
            ++failures;
            std::printf("FAIL double_retouch_xy side=%d weak=%d\n", side, weak);
        }
        // The button was released on a duplicate. A fresh contact can
        // carry that release without first replaying the old hover.
        check("interleave_barrel", {first, hover, missed, entry, lift, resumed},
              "DHEHD", "DHDHD");
        if (accepted == "DHEHD") {
            assert(trace[1].flags == 0x12 && trace[2].flags == 0x1c && trace[2].pressure == 1);
            assert(!xyError(trace[2], sameAngle) && !xyError(last, cold));
        }
    }
}

static void motionCases() {
    PenHidReport raw[9];
    for (int i = 0; i < 9; ++i) {
        check("diagonal_single", {diagonal(i)}, "D", "D");
        raw[i] = last;
    }
    check("diagonal_slow", {diagonal(0),diagonal(1),diagonal(2),diagonal(3),diagonal(4),
                            diagonal(5),diagonal(6),diagonal(7),diagonal(8)}, "DDDDDDDDD", "DDDDDDDDD");
    int lag = 0;
    for (int i = 1; i < 9; ++i) {
        assert(trace[i-1].x <= trace[i].x && trace[i].x <= raw[i].x);
        assert(trace[i-1].y <= trace[i].y && trace[i].y <= raw[i].y);
        lag = std::max(lag, xyError(trace[i], raw[i]));
    }
    assert(trace[8].x > trace[0].x && trace[8].y > trace[0].y);
    std::printf("METRIC diagonal peak_lag=%d\n", lag);
    assert(lag > 0 && lag <= 6);

    // One missing anchor. At exactly 30 ms the worker retains smoothing.
    // At 31 ms it restarts, before the anchorless leave deadline (35 ms).
    for (unsigned dt : {25U, 26U}) {
        check("reverse_gap", {diagonal(0),diagonal(12),diagonal(24),{-1},
                              diagonal(6,dt),diagonal(3),diagonal(0)}, "DDDDDD", "DDDDDD");
        const int first = xyError(trace[3], raw[6]);
        std::printf("METRIC reverse gap_ms=%u first=%d end=%d\n",
                    dt + 5, first, xyError(trace[5], raw[0]));
        assert(dt == 25 ? first > 0 && first <= 9 : first == 0);
        assert(xyError(trace[5], raw[0]) <= (dt == 25 ? 10 : 8));
        assert(trace[5].x < trace[3].x && trace[5].y < trace[3].y);
    }

    for (int side : {-1, 1}) {
        interleavedRetouch(side);
        delayedTilt(side);
        const Scan next = pose(4, -side);
        check("tilt_single", {next}, "D", "D");
        const auto cold = last;
        // A valid in-range lift without TX2 can either pass the TX1 filter
        // or match the preceding peak (same TX1, different full frame).
        for (int peak : {2, 3}) {
            check("short_retouch", {pose(1,side),pose(2,side),pose(peak,0,false),next,
                                    pose(5,-side)}, "DDHDD", "DDHDD");
            const int xy = xyError(trace[3], cold), tilt = tiltError(trace[3], cold);
            std::printf("METRIC retouch side=%d held=%d xy=%d deg=%d second_xy=%d\n",
                        side, peak == 2, xy, tilt, xyError(trace[4], cold));
            ++cases;
            if (xy || tilt || xyError(trace[4], cold) || tiltError(trace[4], cold)) {
                ++failures;
                std::printf("FAIL short_retouch cold=(%d,%d,%d,%d) got=(%d,%d,%d,%d)\n",
                            cold.x, cold.y, cold.tiltX, cold.tiltY,
                            trace[3].x, trace[3].y, trace[3].tiltX, trace[3].tiltY);
            }
        }
        // Keep a held angle while TX2 is unavailable, including the first
        // contact after hover. There is no replacement angle to seed yet.
        check("tilt_hold_no_tx2", {pose(1,side),pose(2,0),pose(3,0,false),pose(4,0)},
              "DDHD", "DDHD");
        for (int i = 1; i < 4; ++i)
            assert(!xyError(trace[i], trace[0]) && !tiltError(trace[i], trace[0]));
        check("stationary_lift", {pose(1,side),pose(2,side),pose(3,side,false),
                                  pose(4,0,false),pose(5,side,false),pose(6,side,false),
                                  {-1},{-1,-1,0,30}}, "DDHHHH-", "DDHHHH-");
        int drift = 0, angle = 0;
        for (int i = 2; i < 6; ++i) {
            drift = std::max(drift, xyError(trace[i], trace[1]));
            angle = std::max(angle, tiltError(trace[i], trace[1]));
        }
        std::printf("METRIC lift side=%d hover_xy=%d hover_deg=%d\n", side, drift, angle);
        assert(!drift && !angle && !xyError(trace[6], trace[5]));
    }
}
}
}

int main() {
    using namespace ego_pen;
    const Scan down{25, 3500};
    check("normal", {down,{26,3400},{27,0},{28,-1,Lid}}, "DDH-", "DDH-");
    check("duplicates", {down,{25,2500},{25,0},{25,0}}, "D-", "D-");
    check("bad_if0", {down,{26,0,Truncate},{27,0,Foreign},{28,0}}, "DDDH", "DDDH");
    check("no_anchor_grace", {down,{-1},{-1,-1,0,29},{26,3400,0,1}}, "D-D", "D-D");
    check("brief_dropout", {down,{-1},{26,-1,0,29}}, "DD", "DD");
    check("repeated_pressure", {down,{26,3500},{27,3500},{28,3500},{29,0}}, "DDDDH", "DDDDH");
    // Check actual report bytes. The point ring retains the newest unscaled slot.
    check("adaptive_light", {sample(25,0,Adaptive,0x10,0), sample(26,1,Adaptive,0x11,1),
          sample(27,11,Adaptive,0x11,1), sample(28,12,Adaptive,0x11,1),
          sample(29,16,Adaptive,0x11,2), sample(30,127,Adaptive,0x11,127),
          sample(31,128,Adaptive,0x11,128), sample(32,0,Adaptive,0x10,0)}, "HDDDDDDH", "HDDDDDDH");
    // P1's first IF0 packet can have nonzero history from before contact.
    // With no second packet, successive coordinates must keep the new light force.
    check("p1_light_start", {sample(25,0,0,0x10,0), sample(26,1,0,0x11,1),
          sample(27,-1,0,0x11,1), sample(28,-1,0,0x11,1), sample(29,-1,0,0x11,1),
          sample(30,0,0,0x10,0)}, "HDDDDH", "HDDDDH");
    // During SPI the worker sees the newest force before loading that packet's
    // history on the next scan. This is still the same first packet.
    check("p1_light_during_read", {sample(25,0,0,0x10,0), sample(26,1,DuringRead,0x11,1),
          sample(27,-1,0,0x11,1), sample(28,-1,0,0x11,1), sample(29,-1,0,0x11,1),
          sample(30,1,0,0x11,1506), sample(31,0,0,0x10,0)}, "HDDDDDH", "HDDDDDH");
    check("p1_thin_line", {sample(25,1,FlatPressure,0x11,1), sample(26,1,FlatPressure,0x11,1),
          sample(27,1,FlatPressure,0x11,1), sample(28,-1,0,0x11,1), sample(29,-1,0,0x11,1),
          sample(30,0,0,0x10,0)}, "DDDDDH", "DDDDDH");
    // The *next* IF0 packet during contact still plays 511, 33, 17, 1, then holds 1.
    check("p1_resume_history", {sample(25,1,FlatPressure,0x11,1), sample(26,1,0,0x11,1506),
          sample(27,-1,0,0x11,8), sample(28,-1,0,0x11,2), sample(29,-1,0,0x11,1),
          sample(30,-1,0,0x11,1), sample(31,0,0,0x10,0)}, "DDDDDDH", "DDDDDDH");
    // A packet seen mid-transfer has already supplied its newest value.
    // Do not go back to slot 0 on the next scan, even mid-stroke.
    check("p1_late_consumed", {sample(25,1,FlatPressure,0x11,1), sample(26,1,DuringRead,0x11,1),
          sample(27,-1,0,0x11,1), sample(28,-1,0,0x11,1), sample(29,-1,0,0x11,1),
          sample(30,1,0,0x11,1506), sample(31,0,0,0x10,0)}, "DDDDDDH", "DDDDDDH");
    // A bad SPI frame did not publish that packet. Its history is still usable.
    check("p1_late_unpublished", {sample(25,1,FlatPressure,0x11,1), {0,1,DuringRead},
          sample(26,-1,0,0x11,1506), sample(27,-1,0,0x11,8), sample(28,0,0,0x10,0)},
          "DDDH", "DDDH");
    check("p1_from_adaptive", {sample(25,1,Adaptive,0x11,1), sample(26,1,Adaptive,0x11,1),
          sample(27,-1,0,0x11,1), sample(28,-1,0,0x11,1), sample(29,1,0,0x11,1506),
          sample(30,0,0,0x10,0)}, "DDDDDH", "DDDDDH");
    check("eraser_first_down", {sample(25,1,Eraser|Barrel,0x1e,1), sample(26,1,FlatPressure,0x1c,1),
          sample(27,0,Barrel,0x12,0), sample(28,0,0,0x10,0)}, "EEHH", "DDHH");
    check("tool_latch", {sample(25,0,Barrel,0x12,0), sample(26,1,FlatPressure,0x11,1),
          sample(27,1,FlatPressure|Eraser|Barrel,0x13,1), sample(28,0,Eraser|Barrel,0x16,0),
          sample(29,1,FlatPressure|Eraser,0x1c,1), sample(30,0,0,0x10,0)}, "HDDHEH", "HDDHDH");
    check("eraser_retouch", {sample(25,0,Eraser,0x14,0), sample(26,1,FlatPressure|Eraser,0x1c,1),
          sample(27,1,ZeroFirst|DuringRead|Barrel,0x13,1), sample(28,0,0,0x10,0)}, "HE-DH", "HD-DH");
    // A rejected eraser leave delays HID only. The point stream has already
    // started a pen stroke when the tool changes again during the retry.
    check("eraser_retouch_retry", {sample(25,1,Eraser|Barrel|FlatPressure,0x1e,1),
          {26,1,DuringRead|ZeroFirst|Reject}, sample(27,-1,Eraser|Barrel,0x13,1),
          sample(28,0,Eraser,0x14,0)}, "E-DH", "D-DDH", "E--DH");
    // Losing a barrel-up hover followed by a duplicate would otherwise
    // merge two button presses. A rejected move with the button held must
    // not synthesize an extra release.
    check("barrel_up_retry", {sample(25,0,Eraser|Barrel,0x16,0), sample(26,0,Eraser|Reject,0x14,0),
          {26,-1,Eraser}, sample(27,0,Eraser|Barrel,0x16,0)}, "H-H", "HHH", "HH-H");
    check("barrel_held_reject", {sample(25,0,Eraser|Barrel,0x16,0),
          sample(26,0,Eraser|Barrel|Reject,0x16,0), {26,-1,Eraser|Barrel},
          sample(27,0,Eraser,0x14,0)}, "HH", "HHH", "HHH");
    // A missed barrel-up must precede a re-press, without lifting the tip,
    // replaying a rejected coordinate or inserting a synthetic stream point.
    for (unsigned tool : {0U, unsigned(Eraser)}) {
        const bool eraser = tool != 0;
        const int flags = eraser ? 0x1c : 0x11;
        const Scan start = sample(25,1,tool|Barrel,flags|2,1);
        const Scan held = sample(27,1,tool|Barrel|FlatPressure,flags|2,1);
        const Scan up = sample(28,0,0,0x10,0);
        for (Scan miss : {Scan{25,1}, Scan{0,1,DuringRead}, Scan{-1,1},
                          Scan{26,128,Reject|FlatPressure}}) {
            const bool rejected = miss.actions & Reject;
            const char *name = rejected ? "barrel_move_reject" : miss.column == 25 ?
                "barrel_duplicate" : miss.column ? "barrel_no_anchor" : "barrel_bad_checksum";
            check(name, {start, miss, {miss.column,-1,Barrel|InspectBarrelUp}, held, up},
                  eraser ? "EEEH" : "DDDH", rejected ? "DDDH" : "DDH",
                  rejected ? (eraser ? "EEEEH" : "DDDDH") : nullptr);
        }
        check("barrel_busy", {start,{25,-1},{0,-1,Barrel|Reject|InspectBarrelUp},
              {25,-1,Barrel|InspectBarrelUp},held,up}, eraser ? "EEEH" : "DDDH",
              "DDH", eraser ? "EEEEH" : "DDDDH");
        // A real tip-up or a zero followed by a light new stroke supersedes
        // the button retry. Never replay a pressed report across that lift.
        check("fast_barrel_zero", {start,{26,128,Reject|FlatPressure},{0,0},{27,0}},
              eraser ? "E-H" : "D-H", "DD-H", eraser ? "EE-H" : "DD-H");
        check("fast_barrel_expired_xy", {start,{-1,-1},{0,1,Barrel,30}},
              eraser ? "E-" : "D-", "D-");
        check("fast_barrel_expired_if0", {start,{26,-1,Barrel,150},{26,-1,0,45},{0,-1,Barrel,6}},
              eraser ? "EE-" : "DD-", "DD-");
        check("fast_barrel_retouch", {start,{26,128,Reject|FlatPressure},
              sample(27,1,ZeroFirst|Barrel,0x13,1),sample(28,-1,0,0x11,1),sample(29,0,0,0x10,0)},
              eraser ? "E-DDH" : "D-DDH", "DD-DDH", eraser ? "EE-DDH" : "DD-DDH");
        // A light retouch during synchronous button delivery still needs one
        // old-stroke leave, even if the next SPI read fails or the retry stalls.
        for (unsigned stall : {0U, 151U}) {
            check(stall ? "barrel_slow_retouch" : "barrel_immediate_retouch",
                  {start,{25,-1},{0,-1,InspectBarrelUp|RetouchInBarrel|InspectLeave,5,stall},
                   sample(26,-1,Barrel,0x13,1),sample(27,-1,0,0x11,1),up},
                  eraser ? "EE-DDH" : "DD-DDH", "D-DDH");
        }

        // A rejected move refreshes the point ring, not the accepted HID
        // position. A new IF0 packet cannot renew the old report's pressure
        // either. Test the exact inclusive limits, then one ms beyond each.
        const Scan fresh = sample(27,128,FlatPressure,flags,128);
        const Scan again = sample(28,1,Barrel|FlatPressure,flags|2,1);
        const Scan lift = sample(29,0,0,0x10,0);
        for (unsigned extra : {0U, 1U}) {
            const Scan gap{0,128,FlatPressure | (extra ? 0U : InspectBarrelUp),5 + extra};
            const char *three = eraser ? "EEEH" : "DDDH";
            const char *four = eraser ? "EEEEH" : "DDDDH";
            const char *five = eraser ? "EEEEEH" : "DDDDDH";
            check(extra ? "barrel_old_xy" : "barrel_xy_at_limit",
                  {start,{26,128,Reject|FlatPressure,145},gap,fresh,again,lift},
                  extra ? three : four, "DDDDH", extra ? four : five);
            Scan aligned = start;
            aligned.deltaMs = 4; // 1004 ms is a multiple of the packed 256 ticks.
            Scan carry = sample(26,-1,Barrel,flags|2,1);
            carry.deltaMs = 150;
            check(extra ? "barrel_old_force" : "barrel_force_at_limit",
                  {aligned,carry,{26,128,DuringRead|FlatPressure,45},gap,fresh,again,lift},
                  extra ? four : five, "DDDDH");
        }
    }
    check("barrel_hover_pause", {sample(25,0,Barrel,0x12,0),{25,0},
          {25,1,Barrel|InspectBarrelUp},sample(26,-1,Barrel,0x13,1),{27,0}}, "HHDH", "HDH");
    // No fresh XY to carry a pending hover release. Even with positive
    // IF0, release only the old button until the first valid new frame.
    const Scan buttonHover = sample(25,0,Barrel,0x12,0);
    for (int column : {0, -1, 25}) {
        check("hover_up_fallback", {buttonHover,{25,0},{column,1,DuringRead|InspectBarrelUp},
              sample(26,-1,Eraser,0x1c,1)}, "HHE", "HD");
    }
    check("hover_up_busy", {buttonHover,{25,0},{0,0,InspectBarrelUp|Reject},
          {25,1,Barrel|InspectBarrelUp},sample(26,-1,Eraser|Barrel,0x1e,1)}, "HHE", "HD", "HHHE");
    check("hover_up_rejected_entry", {buttonHover,{25,0},{26,1,Eraser|Reject},
          {26,-1,Barrel|InspectBarrelUp},sample(27,-1,Barrel,0x1e,1)}, "HHE", "HDD", "HEHE");
    check("hover_up_read_limit", {buttonHover,{25,0},{0,0,InspectBarrelUp,144,0,1}}, "HH", "H");
    check("hover_up_read_expired", {buttonHover,{25,0},{0,0,InspectLeave,145,0,1}}, "H-", "H-");
    // A pending hover release is synchronous. IF0 can retouch while HID
    // stalls. End an expired hover before sleeping, even if HID rejects
    // both attempts, without assigning the new pressure to the old XY.
    const unsigned busyHover = InspectBarrelUp | RetouchInBarrel;
    check("hover_stall_at_limit", {buttonHover,{25,0},{0,0,busyHover,5,140}}, "HH", "H");
    check("hover_stall_expired", {buttonHover,{25,0},{0,0,busyHover|InspectLeave|ExpectCurrent,5,141}},
          "HH-", "H-");
    check("hover_stall_under_grace", {buttonHover,{-1,0},{0,0,busyHover,5,24}}, "HH", "H");
    check("hover_stall_at_grace", {buttonHover,{-1,0},{0,0,busyHover|InspectLeave,5,25},
          sample(26,-1,Eraser,0x1c,1)}, "HH-E", "H-D");
    check("hover_stall_rejected", {buttonHover,{-1,0},{0,0,busyHover|InspectLeave|Reject,5,25},
          sample(26,-1,Eraser|Barrel,0x1e,1)}, "H-E", "H-D", "HH--E");
    check("stale_limit", {down,{0,-1,0,150},{0,-1,0,1},{0}}, "D-", "D-");
    check("pressure_only", {{0,3000},{-1,3300},{0,0}}, "", "");
    check("rapid_retouch", {down,{26,3600,ZeroFirst},{27,0}}, "D-DH", "D-DH");
    check("during_transfer", {down,{26,3600,ZeroFirst|DuringRead}}, "D-D", "D-D");
    check("rapid_reconnect", {down,{26,3600,DetachFirst}}, "D-D", "D-D");
    check("same_retouch", {down,{25,3600,ZeroFirst},{26}}, "D-D", "D-D");
    check("bad_frame_zero", {down,{0,0},{0}}, "D-", "D-");
    check("no_anchor_zero", {down,{-1,0}}, "D-", "D-");
    check("disconnect_bad_frame", {down,{0,-1,DetachFirst},{0}}, "D-", "D-");
    check("disable", {down,{26,3300,HidOff},{27,0,HidOff},{28,-1,Lid}}, "D-", "DDH-");
    check("disable_duplicate", {down,{25,-1,HidOff},{25,-1,HidOff}}, "D-", "D");
    check("disable_retry", {down,{25,-1,HidOff|Reject},{26,3300}}, "D-D", "DD", "D--D");
    check("disable_lift_retry", {down,{25,0,HidOff|Reject},{26,3300}}, "D-D", "D-D", "D--D");
    check("burst_retry", {down,{26,3600,ZeroFirst|Reject},{27,3600}}, "D-D", "D-DD", "D--D");
    check("disabled_only", {{25,3300,HidOff},{26,0,HidOff},{27,-1,Lid}}, "", "DH-");
    check("rejected_down", {{25,3300,Reject},{26,-1,Lid}}, "", "D-", "D");
    check("rejected_move", {down,{32,3300,Reject},{26,-1,Lid}}, "D-", "DD-", "DD-");
    check("lid_retry", {down,{26,-1,Lid|Reject},{26,-1,Lid},{26,-1,Lid}}, "D-", "D-", "D--");
    assert(lidSleep == 100);
    check("lid_pending", {down,{26,-1,Lid|Reject}}, "D", "D-", "D-");
    assert(lidSleep == 100);
    opening = true;
    check("lid_open_hint", {down,{26,-1,Lid},{27,3300,ZeroFirst}}, "D-D", "D-D");
    assert(lidSleep == 16);
    opening = false;
    check("ready_retry", {down,{26,-1,NotReady|Reject},{26,-1,NotReady}}, "D-", "D-", "D--");
    check("retry_barrier", {down,{25,0,Reject},{26,3400,Reject},{27,3500}}, "D-D", "D-DD", "D---D");
    check("hover_retry", {down,{26,0,Reject},{27,3500}}, "D-D", "DHD", "DH-D");
    check("eraser_retry", {{25,0,Eraser},{26,3300,Eraser},{27,0,Reject},{28,3300}},
          "HE-D", "HDHD", "HEH-D");
    check("reader_in_leave", {down,{25,0,InspectLeave}}, "D-", "D-");
    check("slow_barrier", {down,{26,3600,ZeroFirst,5,3}}, "D-D", "D-D");
    check("zero_in_leave", {down,{26,3600,ZeroFirst|ZeroInLeave}}, "D-H", "D-H");
    check("detach_in_leave", {down,{26,3600,ZeroFirst|DetachInLeave}}, "D-H", "D-H");
    check("second_retouch", {down,{26,3600,ZeroFirst|RetouchInLeave,5,3},{27}}, "D-HD", "D-HD");
    check("barrier_at_limit", {down,{26,3600,ZeroFirst,5,150}}, "D-D", "D-D");
    check("barrier_expired", {down,{26,3600,ZeroFirst,5,151}}, "D-", "D-");
    check("barrier_resume", {down,{26,3600,ZeroFirst,5,151},{26,3700,ExpectCurrent,1}}, "D-D", "D-D");
    // The second IF0 stamp is 1012 ms, exactly aligned to the packed 256-tick unit.
    check("force_at_limit", {down,{26,3600,ZeroFirst,7,150,50}}, "D-D", "D-D");
    check("force_expired", {down,{26,3600,ZeroFirst,7,150,51}}, "D-H", "D-H");
    check("reject_and_zero", {down,{26,3600,ZeroFirst|Reject|ZeroInLeave|InspectLeave,5,3},
                              {27,3700,ExpectCurrent}}, "D-D", "D-HD", "D--D");
    check("same_cell_retouch", {down,{25,3700,ZeroFirst|DuringRead|Tx2|Tilt|ExpectTilt|InspectLeave|InspectPoint}},
          "D-D", "D-D");
    check("same_busy_zeros", {down,{25,3600,ZeroFirst|Reject|InspectLeave},{25,0,Reject},
                              {25,0},{25,3700},{26,3600,InspectPoint}}, "D-D", "D-D", "D---D");
    check("same_detach_replug", {down,{25,3600,DetachFirst|DuringRead|InspectLeave},{25,0},{25,0},
                                 {25,3500},{26,3100,InspectPoint}}, "D-D", "D-D");
    check("retry_at_limit", {down,{26,0,Reject|InspectPoint},{0,0,0,5,145}}, "D-", "DH", "DH-");
    check("retry_detach_busy", {down,{25,0,Reject|InspectLeave},
                                 {25,3600,DetachInLeave|Reject|InspectLeave},{26,0,InspectLeave|InspectPoint},
                                 {27,3600,InspectPoint}}, "D-HD", "D-HD", "D---HD");
    check("retry_stalled", {down,{26,0,Reject|InspectPoint},{0,0,InspectBeforeRead,5,151}}, "D-", "DH-", "DH-");
    // Retry ends at 150 ms, then the read takes one more millisecond.
    check("retry_cross_bad", {down,{26,0,Reject|InspectPoint},{0,0,0,5,145,1}}, "D-", "DH-", "DH-");
    check("read_at_limit", {down,{26,3500,InspectPoint,149,0,1}}, "DD", "DD");
    check("read_bad", {down,{0,3500,InspectLeave,150,0,1}}, "D-", "D-");
    check("read_duplicate", {down,{25,3500,InspectLeave,150,0,1}}, "D-", "D-");
    check("read_fresh", {down,{26,3500,InspectLeave|InspectPoint,150,0,1}}, "D-D", "D-D");
    check("read_grace", {down,{-1},{26,3500,InspectLeave|InspectPoint,29,0,1}}, "D-D", "D-D");
    check("read_grace_retouch", {down,{-1},{26,3500,RetouchInLeave|InspectLeave|InspectPoint,29,0,1},
                                 {27,-1,InspectPoint}}, "D-HD", "D-HD");
    check("read_busy_detach", {down,{26,3500,Reject|DetachInLeave|InspectLeave,150,0,1},
                               {27,3600,InspectPoint}}, "D-D", "D-HD", "D--D");
    const Scan aligned{25,3500,0,4}; // IF0 at 1004 ms, no truncation of the stamp.
    check("bad_at_200", {aligned,{26,-1,0,150},{0,-1,0,50}}, "DD", "DD");
    check("bad_at_201", {aligned,{26,-1,0,150},{0,-1,0,51}}, "DD-", "DD-");
    check("no_anchor_at_200", {aligned,{26,-1,0,150},{-1,-1,0,50}}, "DD", "DD");
    check("no_anchor_at_201", {aligned,{26,-1,0,150},{-1,-1,0,51}}, "DD-", "DD-");
    const Scan tilted{25,3500,Tilt|Tx2|ExpectTilt};
    check("tilt_disable_held", {tilted,{25,3400,InspectPoint}}, "DD", "DD");
    check("tilt_reenable_no_tx2", {tilted,{26,3400},{27,3300,Tilt}}, "DDD", "DDD");
    check("tilt_resume_tx2", {tilted,{26,3400},{27,3300,Tilt|Tx2|ExpectTilt}}, "DDD", "DDD");
    check("tilt_gap_enabled", {tilted,{26,3400,Tilt|ExpectTilt}}, "DD", "DD");
    // Even without a TX2 sample, a pressed TX1 can seed the correction filter.
    const Scan resume{33,3300,Tilt|Tx2|ExpectTilt|InspectPoint};
    check("tilt_cold", {down,{26,3400},resume}, "DDD", "DDD");
    const auto cold = last;
    check("tilt_no_prior_tx2", {{25,3500,Tilt},{26,3400},resume}, "DDD", "DDD");
    const bool matched = last.x == cold.x && last.y == cold.y &&
                         last.tiltX == cold.tiltX && last.tiltY == cold.tiltY;
    std::printf("%s tilt_reset_xy cold=(%d,%d) resumed=(%d,%d)\n",
                matched ? "PASS" : "FAIL", cold.x, cold.y, last.x, last.y);
    if (!matched) ++failures;
    ++cases;
    motionCases();
    std::printf("%u/%u dispatch cases passed\n", cases - failures, cases);
    return failures ? 1 : 0;
}
