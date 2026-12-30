// SPDX-License-Identifier: BSD-2-Clause-Patent
// See rpad_host.py. Only the host clock, IOKit calls and output sinks are simulated.
#include "GaokunTrackpad.h"
#include "codec.inc"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
using IOReturn = int;
using IOHIDReportType = unsigned;
using IOOptionBits = unsigned;
enum { kIOReturnSuccess, kIOReturnUnsupported, kIOHIDReportTypeFeature };
struct IOMemoryDescriptor {
    uint8_t id, value;
    unsigned getLength() { return 2; }
    unsigned readBytes(unsigned, uint8_t *p, unsigned n) {
        assert(n == 2);
        p[0] = id;
        p[1] = value;
        return n;
    }
};
unsigned get(unsigned &n) { return n; }
uint64_t now;
uint64_t mach_absolute_time() { return now; }
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t * 1000000; }
unsigned padFrames, keys, mtSets, mtFailed, pads, scrolls, buttonEdges;
void bump(unsigned &n) { ++n; }
void gaokun_input_activity() {}

struct IOService {
    bool isInactive() const { return false; }
};
struct Native {
    #include "trackpad.inc"
    bool isInactive() const { return false; }
    std::vector<gkpad::Input> reports;
    unsigned lose = 0, attempts = 0;
    bool send(const gkpad::Input &p) {
        assert(p.bytes[0] == 2 && p.bytes[1] == (p.bytes[9] & 1));
        ++attempts;
        if (lose) { --lose; return false; }
        reports.push_back(p);
        return true;
    }
    void mode(uint8_t id, uint8_t value) {
        IOMemoryDescriptor report{id, value};
        assert(setReport(&report, kIOHIDReportTypeFeature, id) == kIOReturnSuccess);
    }
};
struct Sink : IOService {
    int dx = 0, sx = 0, sy = 0;
    unsigned moves = 0;
    unsigned attempts = 0, rejectUps = 0;
    unsigned clicks = 0, buttons = 0, lastDown = 0;
    bool send(const uint8_t *b, unsigned n) {
        if (b[0] == WN8030_POINTER_ID) {
            assert(n == 8);
            ++attempts;
            if (buttons && !b[1] && rejectUps) {
                --rejectUps;
                return false;
            }
            moves += !!(b[2] | b[3] | b[4] | b[5] | b[6] | b[7]);
            dx += int16_t(gkpad::read16(b+2));
            sy += int8_t(b[6]);
            sx += int8_t(b[7]);
            if (b[1] && !buttons) lastDown = b[1];
            clicks += b[1] && !buttons;
            buttons = b[1];
        }
        return true;
    }
};
struct Cover {
    unsigned stopping = 0;
    Native mt, *trackpad = &mt;
    Sink sink, *hid = &sink, *ifaceRef = &sink;
    bool keyReady = false, coverReleased = false;
    wn8030_pointer pointer{};
    uint8_t consumerId = 0;
    void keyboardState(bool) { assert(false); }
    #include "cover.inc"
};
struct Scan {
    uint8_t b[29]{};
    Scan(unsigned ticks, bool pressed = false) {
        gkpad::write16(b+25, ticks);
        b[28] = pressed;
    }
    void put(unsigned index, unsigned id, unsigned x, unsigned y) {
        uint8_t *p = b+5*index;
        p[0] = uint8_t(id*4+3);
        gkpad::write16(p+1, x);
        gkpad::write16(p+3, y);
        ++b[27];
    }
};
void pair(Cover &c, const Scan &a, const Scan &b) {
    uint8_t bytes[58];
    std::memcpy(bytes, a.b, 29);
    std::memcpy(bytes+29, b.b, 29);
    const unsigned frames = padFrames;
    c.deliver(bytes, sizeof bytes);
    assert(padFrames == frames + 2);
}
unsigned stamp(const gkpad::Input &p) {
    return (p.bytes[9] >> 3) | (p.bytes[10] << 5) | (p.bytes[11] << 13);
}
int signed13(unsigned bits) { return int((bits & 8191) ^ 4096) - 4096; }
void point(const gkpad::Input &p, unsigned i, unsigned phase, int x, int y) {
    assert(p.length >= 21 + 9*i);
    const auto *q = p.bytes + 12 + i*9;
    assert((q[3] >> 5) == phase && (q[8] & 127u) == i + 1);
    assert(740 + signed13(gkpad::read16(q)) == x);
    assert(400 - signed13(q[1] >> 5 | q[2] << 3 | q[3] << 11) == y);
}

// Opposite one-count jitter on each finger, slow common motion, reversals,
// shuffled USB records, both scan and MT clock wrap, and a missing pair.
unsigned motion() {
    Cover c;
    unsigned wrong = 0, spikes = 0, prev = 0;
    for (unsigned k = 0; k < 800; ++k) {
        if (k == 340) continue;
        now = (1u << 21) - 300 + k*16;
        Scan scans[] = {Scan(65500+k*160), Scan(65580+k*160)};
        for (unsigned j = 0; j < 2; ++j) {
            const unsigned t = 2*k+j;
            const unsigned y = t <= 800 ? t : 1600-t;
            const int noise = (t%4 < 2 ? 1 : -1);
            scans[j].put(j, 1, 600+noise, y);
            scans[j].put(1-j, 7, 880-noise, y);
        }
        const auto start = c.mt.reports.size();
        pair(c, scans[0], scans[1]);
        assert(c.mt.reports.size() == start+2);
        for (unsigned j = 0; j < 2; ++j) {
            const unsigned t = 2*k+j;
            const auto &p = c.mt.reports[start+j];
            const int y = t <= 800 ? int(t) : 1600-int(t);
            const int noise = t%4 < 2 ? 1 : -1;
            assert(p.length == 30 && !p.bytes[1]);
            point(p, 0, t ? 4 : 3, 600+noise, y);
            point(p, 1, t ? 4 : 3, 880-noise, y);
            wrong += stamp(p) != ((now - 8 + j*8) & 0x1fffff);
            spikes += t && ((stamp(p)-prev) & 0x1fffff) == 1;
            prev = stamp(p);
        }
    }
    std::printf("MT motion reports=%zu wrong timestamps=%u 1ms intervals=%u\n",
                c.mt.reports.size(), wrong, spikes);
    return wrong + spikes;
}
unsigned drag() {
    Cover c;
    now = 100;
    Scan held(0, true);
    held.put(0, 7, 1480, 800);
    c.deliver(held.b, 29);
    for (unsigned i = 0; i < 64; ++i) {
        c.mt.mode(i & 1 ? 0 : 2, 1);
        now += 12;
        gkpad::write16(held.b+1, 1479-i);
        c.deliver(held.b, 29);
        const auto &p = c.mt.reports.back();
        assert(p.bytes[1] && (p.bytes[15] >> 5) != 7);
        point(p, 0, p.bytes[15] >> 5, 1479-i, 800);
    }
    c.allUp();
    unsigned clicks = 0, lifts = 0;
    bool pressed = false;
    for (const auto &p : c.mt.reports) {
        clicks += p.bytes[1] && !pressed;
        pressed = p.bytes[1];
        lifts += (p.bytes[15] >> 5) == 7;
    }
    assert(!pressed);
    std::printf("MT drag 64 enable writes clicks=%u lifts=%u\n", clicks, lifts);
    return clicks != 1 || lifts != 1;
}
unsigned recovery() {
    unsigned stuck = 0, split = 0, cases = 0;
    for (unsigned old = 1; old <= 5; ++old) {
        for (unsigned keep = 0; keep <= old; ++keep) {
            for (unsigned buttons = 0; buttons < 3; ++buttons) {
                if (keep == old && buttons != 1) continue;
                Cover c;
                Scan before(0, buttons != 0), after(80, buttons == 2);
                for (unsigned j = 0; j < old; ++j) before.put(j, 2*j, 10*j, 800);
                for (unsigned j = 0; j < keep; ++j) after.put(5-keep+j, 2*j, 1480-10*j, 0);
                now = 23;
                c.deliver(before.b, 29);
                c.mt.lose = 1;
                now += 8;
                c.deliver(after.b, 29);
                ++cases;
                if (c.mt.stream.resync || c.mt.stream.delivered.count() != keep ||
                    c.mt.stream.delivered.click != (buttons == 2)) ++stuck;
                else {
                    const auto &retry = c.mt.reports.back();
                    assert(c.mt.attempts == 3 && retry.length == 12+old*9);
                    for (unsigned j = 0; j < old; ++j) point(retry, j, j < keep ? 4 : 7, 10*j, 800);
                }
                if (!keep) continue;
                now += 8;
                c.deliver(after.b, 29);
                for (unsigned j = 0; j < keep; ++j) {
                    const auto &p = c.mt.reports.back();
                    split += (p.bytes[15+9*j] >> 5) == 3;
                    point(p, j, p.bytes[15+9*j] >> 5, 1480-10*j, 0);
                }
            }
        }
    }
    Cover c;
    Scan held(0, true);
    held.put(0, 3, 740, 400);
    c.deliver(held.b, 29);
    c.mt.lose = 2;
    c.mt.mode(2, 0);
    c.deliver(held.b, 29);
    assert(c.mt.stream.resync && c.mt.reports.size() == 1);
    c.allUp();
    const bool disabled = c.mt.stream.delivered.click || c.mt.stream.resync;
    c.mt.mode(0, 1);
    c.deliver(held.b, 29);
    assert(c.mt.reports.size() == 3 && !c.mt.reports[1].bytes[1] && c.mt.reports[2].bytes[1]);
    c.mt.mode(0, 0);
    c.mt.mode(2, 1);
    c.deliver(held.b, 29);
    assert(c.mt.reports.size() == 5 && !c.mt.reports[3].bytes[1] && c.mt.reports[4].bytes[1]);
    std::printf("MT dropped releases=%u stuck=%u restarted paths=%u stuck on disable=%u\n",
                cases, stuck, split, unsigned(disabled));
    return stuck + split + disabled;
}

unsigned boundaries() {
    unsigned wrong = 0;
    for (unsigned ticks : {0u, 1u, 4u, 5u, 14u, 15u, 84u, 85u, 599u, 600u, 610u, 65535u}) {
        Cover c;
        Scan a(65530, true), b(65530+ticks);
        a.put(0, 4, 0, 800);
        b.put(0, 4, 1480, 0);
        now = 100;
        pair(c, a, b);
        assert(c.mt.reports.size() == 2);
        const auto &p = c.mt.reports[0], &q = c.mt.reports[1];
        assert(p.bytes[1] && !q.bytes[1]);
        point(p, 0, 3, 0, 800);
        point(q, 0, 4, 1480, 0);
        const unsigned gap = (ticks+5)/10;
        const bool usable = gap && gap <= WN8030_POINTER_GAP_MS;
        wrong += stamp(p) != (usable ? 100-gap : 100) || stamp(q) != (usable ? 100u : 101u);
    }
    Cover c;
    Scan a(5), b(175);
    a.put(0, 1, 0, 0);
    b.put(0, 1, 1, 1);
    now = 3;
    pair(c, a, b);
    assert(stamp(c.mt.reports[0]) == 3 && stamp(c.mt.reports[1]) == 4);
    const uint8_t tagged[30] = {7, 7};
    c.deliver(tagged, 28);
    c.deliver(tagged, 30);
    assert(c.mt.reports.size() == 3 && stamp(c.mt.reports.back()) == 5);
    std::printf("MT scan wrap, rounding, rapid down/up boundary failures=%u\n", wrong);
    return wrong;
}

// Host arrival jitter and a device clock drifting 0.1 ms per scan.
// Verify absolute host anchoring instead of summing rounded intervals.
unsigned drift() {
    Cover c;
    unsigned wrong = 0;
    for (unsigned k = 0; k < 4096; ++k) {
        now = 300 + k*16 + k%5;
        Scan a(k*162), b(k*162+81);
        const unsigned y = 100 + (k/8)%512;
        a.put(0, 2, 300, y);
        b.put(0, 2, 300, y);
        a.put(1, 5, 900, y);
        b.put(1, 5, 900, y);
        pair(c, a, b);
        const auto &p = c.mt.reports.back();
        wrong += stamp(p) != now;
        point(p, 0, 4, 300, y);
        point(p, 1, 4, 900, y);
    }
    std::printf("MT jitter and drift 4096 pairs off host anchor=%u\n", wrong);
    return wrong;
}

void replacement() {
    Cover c;
    Scan a(0, true), b(80, true), up(160);
    a.put(0, 0, 0, 0);
    a.put(1, 1, 1480, 800);
    b.put(0, 2, 100, 700);
    b.put(1, 0, 1480, 800);
    now = 100;
    c.deliver(a.b, 29);
    c.mt.lose = 1;
    now += 8;
    c.deliver(b.b, 29);
    // Don't squeeze survivor motion into 1 ms after a failed handover.
    assert(c.mt.stream.resync && c.mt.reports.size() == 1);
    now += 8;
    c.deliver(b.b, 29);
    assert(c.mt.reports.size() == 3 && c.mt.reports[1].bytes[1] && c.mt.reports[2].bytes[1]);
    point(c.mt.reports[1], 0, 7, 0, 0);
    point(c.mt.reports[1], 1, 7, 1480, 800);
    point(c.mt.reports[2], 0, 3, 100, 700);
    point(c.mt.reports[2], 1, 3, 1480, 800);
    c.mt.lose = 2;
    now += 8;
    up.put(0, 2, 101, 700);
    c.deliver(up.b, 29);
    assert(c.mt.stream.resync && c.mt.stream.delivered.click);
    c.allUp();
    assert(!c.mt.stream.resync && !c.mt.stream.delivered.click && !c.mt.stream.delivered.count());
}

// Repeated fast reversals with one missed move and one missed press. The
// release following a missed press must not create a button-down event.
unsigned reversals() {
    Cover c;
    unsigned split = 0;
    for (unsigned j = 0; j < 512; ++j) {
        now = 100 + j*9;
        const unsigned x = j & 1 ? 1480 : 0;
        Scan scan(j*90, j <= 250 || j == 300);
        scan.put(4, 4, x, x ? 0 : 800);
        if (j == 77 || j == 300) c.mt.lose = 1;
        c.deliver(scan.b, 29);
        if (j != 77 && j != 300) {
            const auto &p = c.mt.reports.back();
            assert(p.bytes[1] == (j <= 250));
            if (j == 301 && (p.bytes[15] >> 5) == 3) ++split;
            point(p, 0, !j || (j == 301 && split) ? 3 : 4, x, x ? 0 : 800);
        }
    }
    unsigned clicks = 0;
    bool pressed = false;
    for (const auto &p : c.mt.reports) {
        clicks += p.bytes[1] && !pressed;
        pressed = p.bytes[1];
    }
    assert(clicks == 1 && !pressed);
    std::printf("MT 512 reversals clicks=%u path restarts after lost press=%u\n", clicks, split);
    return split;
}
// Exercise the actual enable generation, frame lock and disconnect path.
// Keep transport failure and recovery separate from suppressed idle scans.
void lifecycle() {
    Cover c;
    Scan idle(0), drag(80, true), lifted(160);
    drag.put(0, 2, 0, 800);
    drag.put(4, 6, 1480, 0);
    lifted.put(0, 6, 1479, 1);
    now = 0;
    c.allUp();
    for (unsigned t = 0; t < 128; ++t) {
        now += 8;
        c.deliver(idle.b, 29);
    }
    assert(c.mt.attempts == 0 && !c.mt.stream.resync && !c.mt.stream.lastMs);
    now += 8;
    c.deliver(drag.b, 29);
    assert(c.mt.reports.size() == 1 && c.mt.reports[0].bytes[1] && stamp(c.mt.reports[0]) == now);
    point(c.mt.reports[0], 0, 3, 0, 800);
    point(c.mt.reports[0], 1, 3, 1480, 0);
    std::puts("cold start: 128 idle scans silent, first two-contact drag delivered immediately");

    c.mt.lose = 2;
    now += 8;
    c.deliver(lifted.b, 29);
    assert(c.mt.stream.resync && c.mt.stream.delivered.click && c.mt.stream.delivered.count() == 2);
    assert(c.mt.reports.size() == 1 && c.mt.attempts <= 3);
    std::printf("mid-stream: failed partial-release attempts=%u accepted=0\n", c.mt.attempts-1);
    c.mt.lose = 0;
    now += 8;
    c.deliver(lifted.b, 29);
    assert(!c.mt.stream.resync && !c.mt.stream.delivered.click && c.mt.stream.delivered.count() == 1);
    assert(c.mt.reports.size() == 3 && !c.mt.reports[1].bytes[1] && !c.mt.reports[2].bytes[1]);
    point(c.mt.reports[1], 0, 7, 0, 800);
    point(c.mt.reports[1], 1, 7, 1480, 0);
    point(c.mt.reports[2], 0, 3, 1479, 1);
    std::puts("recovery: next scan lifted two stale contacts and restored one, no repeated click");

    c.allUp();
    for (unsigned cycle = 0; cycle < 256; ++cycle) {
        const auto start = c.mt.reports.size();
        c.mt.mode(2, 0);
        c.mt.mode(0, 0);
        c.deliver(drag.b, 29);
        c.allUp();
        c.mt.mode(0, 1);
        c.mt.mode(2, 1);
        pair(c, idle, idle);
        assert(c.mt.reports.size() == start);
        now += 16;
        c.deliver(lifted.b, 29);
        c.allUp();
        c.allUp();
        assert(c.mt.reports.size() == start+2 && !c.mt.reports[start].bytes[1]);
        point(c.mt.reports[start], 0, 3, 1479, 1);
        point(c.mt.reports.back(), 0, 7, 1479, 1);
        assert(!c.mt.stream.delivered.count() && !c.mt.stream.resync && !c.stopping);
    }
    std::puts("idle transitions: 256 disable/enable cycles, 256 clean starts/lifts, no extra reports");
}

// After the contact set changes, holding the new fingers still must
// not turn the old smoothing tail or a centroid jump into HID motion.
void fallbackReanchor() {
    for (int speed : {-128, -8, 8, 128}) {
        Cover c;
        c.trackpad = nullptr;
        Scan early(0), last(80), one(160);
        early.put(4, 15, 600-speed, 400-speed);
        early.put(0, 1, 700-speed, 400-speed);
        last.put(4, 15, 600, 400);
        last.put(0, 1, 700, 400);
        one.put(4, 15, 600, 400);
        now += 16;
        pair(c, early, last);
        auto moves = c.sink.moves;
        for (unsigned j = 0; j < 10; ++j) {
            now += 8;
            c.deliver(one.b, sizeof one.b);
        }
        assert(c.sink.moves == moves && !c.sink.clicks);
        Scan next(240);
        next.put(4, 15, speed > 0 ? 598 : 602, 400);
        now += 8;
        c.deliver(next.b, sizeof next.b);
        assert(c.sink.dx * speed < 0);
    }
    for (unsigned transition : {0u, 1u, 2u}) {
        Cover c;
        c.trackpad = nullptr;
        Scan before(320), after(400);
        before.put(4, 15, 300, 250);
        before.put(0, 1, 400, 250);
        after = before;
        if (!transition) {
            after = Scan(400);
            after.put(4, 15, 300, 250);
            after.put(1, 7, 1400, 750);
        } else {
            (transition == 1 ? before : after).put(1, 8, 1400, 750);
        }
        now += 16;
        pair(c, before, after);
        now += 8;
        c.deliver(after.b, sizeof after.b);
        assert(!c.sink.moves && !c.sink.clicks && c.mt.reports.empty());
    }
    std::puts("fallback: stationary handovers, immediate reversal and contact set changes passed");
}

void fallbackUp() {
    for (unsigned lost : {1u, 3u}) {
        Cover c;
        c.trackpad = nullptr;
        Scan down(0, true);
        down.put(0, 1, 600, 400);
        c.deliver(down.b, 29);
        assert(c.sink.buttons && c.sink.attempts == 1);
        c.sink.rejectUps = lost;
        c.stopping = 1;
        c.allUp();
        assert(c.sink.attempts == 3 && c.sink.clicks == 1 && !c.sink.moves);
        assert(bool(c.sink.buttons) == (lost > 1));
    }
    for (bool click : {false, true}) {
        for (unsigned lost : {0u, 1u, 2u}) {
            Cover c;
            c.trackpad = nullptr;
            c.sink.rejectUps = lost;
            Scan down(0, click), up(160);
            down.put(0, 1, 600, 400);
            now += 16;
            c.deliver(down.b, 29);
            now += 16;
            c.deliver(up.b, 29);
            assert(c.sink.clicks == 1 && !c.sink.moves);
            assert(c.sink.attempts == (lost ? 3u : 2u));
            assert(bool(c.sink.buttons) == (lost == 2));
            for (unsigned i = 0; i < 16; ++i) {
                now += 16;
                c.deliver(up.b, 29);
            }
            assert(c.sink.clicks == 1 && c.sink.attempts == (lost ? 3u : 2u));
            c.allUp();
            assert(!c.sink.buttons && c.sink.clicks == 1);
        }
    }
    std::puts("fallback: bounded neutral retry after a rejected physical click or tap release");
}

// One fine wheel step fits inside the 22-count tap slop. Keep the first
// finger in place after scrolling, then lift and try a real tap.
unsigned fallbackTransitions() {
    unsigned wheels = 0, drag = 0, excess = 0;
    const Scan up(0);
    auto feed = [](Cover &c, const Scan &s, unsigned delay = 8) {
        now += delay;
        c.deliver(s.b, sizeof s.b);
    };
    for (bool horizontal : {false, true}) for (int d : {-16, 16}) for (bool stagger : {false, true}) {
        Cover c;
        c.trackpad = nullptr;
        Scan start(0), moved(80), survivor(160);
        for (unsigned j = 0; j < 2; ++j) {
            const int x = 400 + 500*int(j);
            start.put(j, j, x, 400);
            moved.put(j, j, x + (horizontal ? d : 0), 400 + (horizontal ? 0 : d));
        }
        survivor.put(4, 0, 400 + (horizontal ? d : 0), 400 + (horizontal ? 0 : d));
        now += 16;
        pair(c, start, moved);
        assert(c.sink.sx == (horizontal ? d/16 : 0) && c.sink.sy == (horizontal ? 0 : -d/16));
        if (stagger) feed(c, survivor);
        feed(c, up, 16);
        wheels += c.sink.clicks;
        const auto idle = c.sink.attempts;
        for (unsigned j = 0; j < 64; ++j) feed(c, up);
        assert(c.sink.attempts == idle && c.sink.moves == 1 && !c.sink.buttons);
        feed(c, stagger ? survivor : start);
        feed(c, up, 16);
        assert(c.sink.attempts == idle + 2 && c.sink.lastDown == (stagger ? 1u : 2u));
        assert(!c.sink.buttons && c.mt.reports.empty());
    }
    // Swipe, press, lift the finger with the button held. Its release
    // coincides with contact returning, so the next lift isn't a new tap.
    for (bool packed : {false, true}) {
        Cover c;
        c.trackpad = nullptr;
        Scan swipe(0), held(80, true), button(160, true), back(240);
        swipe.put(0, 1, 100, 200);
        held.put(0, 1, 300, 200);
        back.put(1, 1, 320, 200);
        feed(c, swipe);
        feed(c, held);
        assert(c.sink.dx > 0 && c.sink.buttons == 1 && c.sink.clicks == 1);
        if (packed) { now += 16; pair(c, button, back); }
        else { feed(c, button); feed(c, back); }
        assert(!c.sink.buttons && c.sink.clicks == 1);
        feed(c, up, 16);
        drag += c.sink.clicks - 1;
    }
    // A late third contact, or overflow of the three-slot pointer
    // codec, must not finish a pending tap or arm one on the way out.
    for (unsigned n = 3; n <= 5; ++n) {
        Cover c;
        c.trackpad = nullptr;
        Scan one(0), many(960);
        one.put(0, 0, 400, 300);
        for (unsigned j = 0; j < n; ++j) many.put(j, j, 400+100*j, 300);
        feed(c, one);
        feed(c, one, 48);
        feed(c, many, 48);
        feed(c, one);
        feed(c, up, 16);
        excess += c.sink.clicks;
        assert(!c.sink.buttons && !c.sink.moves);
    }
    std::printf("fallback extra clicks: scroll=%u drag=%u excess=%u\n", wheels, drag, excess);
    return wheels + drag + excess;
}

// Drop the final lift across the pointer codec's gap boundary. A surviving
// contact (including the fifth USB record) must not arm a tap after a stall.
unsigned fallbackGapTransitions() {
    unsigned missed = 0, extra = 0, cases = 0;
    const Scan up(0);
    for (unsigned n = 2; n <= 5; ++n) for (bool retain : {false, true})
    for (unsigned gap : {WN8030_POINTER_GAP_MS, WN8030_POINTER_GAP_MS + 1})
    for (unsigned fingers : {1u, 2u}) {
        Cover c;
        c.trackpad = nullptr;
        Scan first(0), last(80), tap(80 + gap*10);
        for (unsigned j = 0; j < n; ++j) {
            first.put(j, j, 300 + 100*j, 300);
            last.put(j, j, 300 + 100*j, n == 2 ? 316 : 300);
        }
        tap.put(4, retain ? n-1 : 15, retain ? 300 + 100*(n-1) : 1200, retain ? 300 : 600);
        if (fingers == 2) tap.put(1, 14, 1100, 600);
        now = (uint64_t(1) << 32) - 32;
        pair(c, first, last);
        assert(c.sink.moves == unsigned(n == 2) && !c.sink.clicks);
        now += gap;
        c.deliver(tap.b, 29);
        now += 12;
        c.deliver(up.b, 29);
        const bool fresh = gap > WN8030_POINTER_GAP_MS && !retain;
        if (fresh) missed += c.sink.clicks != 1 || c.sink.lastDown != fingers;
        else extra += c.sink.clicks;
        assert(!c.sink.buttons && c.sink.moves == unsigned(n == 2));
        ++cases;
    }
    // A sparse tap can legitimately have only its initial contact and UP.
    for (unsigned duration : {11u, 12u, 60u, 61u, 220u, 221u}) {
        Cover c;
        c.trackpad = nullptr;
        Scan one(0);
        one.put(0, 15, 900, 600);
        c.deliver(one.b, 29);
        now += duration;
        c.deliver(up.b, 29);
        assert(c.sink.clicks == unsigned(duration >= 12 && duration <= 220) && !c.sink.buttons);
    }
    std::printf("fallback gap cases=%u missed=%u extra=%u\n", cases, missed, extra);
    return missed + extra;
}

void fallback() {
    Cover c;
    c.trackpad = nullptr;
    for (unsigned i = 0; i < 50; ++i) {
        now = 1000 + 16*i;
        Scan a(i*160), b(i*160+80);
        for (unsigned j = 0; j < 2; ++j) {
            a.put(j, j, 300+j*500, 2*i);
            b.put(j, j, 300+j*500, 2*i+1);
        }
        pair(c, a, b);
    }
    c.deliver(Scan(0).b, 29);
    assert(c.mt.reports.empty() && !c.sink.clicks && !c.sink.dx && c.sink.sy == -11);
    Scan held(0, true), more(80, true);
    held.put(0, 1, 0, 800);
    more.put(0, 3, 1480, 0);
    more.put(1, 1, 0, 800);
    now += 16;
    pair(c, held, more);
    assert(c.sink.clicks == 1 && c.sink.buttons == 1);
    now += 16;
    c.deliver(Scan(160).b, 29);
    assert(c.sink.clicks == 1 && !c.sink.buttons);
    std::printf("sheng fallback reports=%u wheel=%d clicks=%u\n", c.pointer.reports, c.sink.sy, c.sink.clicks);
}
}
int main() {
    unsigned faults = motion();
    faults += drag();
    faults += recovery();
    faults += boundaries();
    faults += reversals();
    faults += drift();
    replacement();
    lifecycle();
    fallbackUp();
    fallbackReanchor();
    faults += fallbackTransitions();
    faults += fallbackGapTransitions();
    fallback();
    return faults != 0;
}
