// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -Iboard/gaokun3/native tests/tpad_motion_host.cpp
#include "GaokunTrackpad.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace gkpad;

struct Raw {
    uint8_t data[29]{};

    void put(unsigned i, unsigned id, unsigned x, unsigned y, unsigned flags = 3) {
        assert(i < 5 && id < 16);
        uint8_t *p = data + 5 * i;
        p[0] = uint8_t(id * 4 + flags);
        p[1] = uint8_t(x);
        p[2] = uint8_t(x >> 8);
        p[3] = uint8_t(y);
        p[4] = uint8_t(y >> 8);
    }
};

// Decode the actual signed 13-bit MT fields, including the high two Y bits.
int signed13(unsigned bits) { return int((bits & 8191) ^ 4096) - 4096; }
struct Point { unsigned slot, phase, x, y; };

Point point(const Input &event, unsigned i) {
    assert(event.length >= 21 + i * 9 && event.length <= 57);
    const uint8_t *p = event.bytes + 12 + i * 9;
    const unsigned slot = p[8] & 127;
    const unsigned phase = p[3] >> 5;
    const int x = 740 + signed13(p[0] | p[1] << 8);
    const int y = 400 - signed13(p[1] >> 5 | p[2] << 3 | p[3] << 11);
    assert(slot >= 1 && slot <= 5 && ((p[3] >> 2) & 7) == slot % 5 + 1);
    assert(x >= 0 && x <= 1480 && y >= 0 && y <= 800);
    return {slot, phase, unsigned(x), unsigned(y)};
}

unsigned stamp(const Input &event) {
    return event.bytes[9] >> 3 | event.bytes[10] << 5 | event.bytes[11] << 13;
}

// One finger drags while another repeatedly changes ID. Include a long
// report gap at a replacement, a lost position sample and clock wrap.
unsigned drag() {
    Stream s;
    unsigned stale = 0, compressed = 0, changes = 0, previous = 0;
    uint64_t ms = (1u << 21) - 200;
    for (unsigned x = 0; x <= 1480; ++x) {
        const bool replace = x && x % 8 == 0;
        const bool drop = x == 17;
        ms += x == 800 ? 300 : 12;
        Raw r;
        r.data[28] = 1;
        r.put(x % 2, 15, x, 400);
        r.put(1 - x % 2, (x / 8) % 2, 800, 700);
        unsigned sent = 0;
        s.update(r.data, ms, [&](const Input &event) {
            const Point a = point(event, 0), b = point(event, 1);
            assert(a.slot == 1 && a.phase == (x ? 4u : 3u) && a.y == 400);
            assert(b.slot == 2 && b.phase == (!x || sent ? 3u : replace ? 7u : 4u));
            assert(event.bytes[1] && (event.bytes[9] & 1) && event.length == 30);
            assert(stamp(event) == ((ms + sent) & 0x1fffff));
            if (replace && !sent) {
                ++changes;
                stale += a.x != x;
            }
            if (sent) compressed += previous != a.x;
            previous = a.x;
            ++sent;
            return !drop;
        });
        assert(sent == (replace ? 2u : 1u) && !s.resync);
        assert(previous == x && s.delivered.contacts[0].x == x - unsigned(drop));
    }
    std::printf("drag changes=%u stale=%u moves compressed to 1ms=%u\n", changes, stale, compressed);
    return stale + compressed;
}

// A hole below the sole survivor must not let a new press overtake its
// lift. Lose both attempts at that lift, then deliver the next snapshot.
unsigned interruptedLift() {
    Stream s;
    Raw pair, high, fresh;
    pair.put(0, 4, 100, 50);
    pair.put(1, 3, 1480, 800);
    high.put(0, 3, 1480, 800);
    fresh.put(4, 5, 0, 0);
    fresh.data[28] = 1;
    auto ok = [](const Input &) { return true; };
    s.update(pair.data, 5, ok);
    s.update(high.data, 6, ok);
    assert(s.delivered.contacts[1].down && !s.delivered.contacts[0].down);
    unsigned attempts = 0, early = 0;
    s.update(fresh.data, 7, [&](const Input &p) {
        ++attempts;
        early += p.bytes[1] || p.length != 21 || point(p, 0).phase != 7;
        return false;
    });
    assert(s.resync && s.delivered.count() == 1 && !s.delivered.click);
    unsigned sent = 0;
    s.update(fresh.data, 9, [&](const Input &p) {
        const Point a = point(p, 0);
        if (!sent++) assert(a.slot == 2 && a.phase == 7 && a.x == 1480 && a.y == 800 && !p.bytes[1]);
        else assert(a.slot == 1 && a.phase == 3 && !a.x && !a.y && p.bytes[1]);
        return true;
    });
    assert(sent == 2 && !s.resync && s.delivered.click);
    std::printf("sparse replacement early presses=%u neutral attempts=%u\n", early, attempts - early);
    return early + (attempts != 2);
}

void crossing() {
    Stream s;
    for (unsigned t = 0; t <= 800; ++t) {
        Raw r;
        r.put(t % 2, 7, 340 + t, t);
        r.put(1 - t % 2, 0, 1140 - t, 800 - t);
        r.put(2, 7, 0, 0); // duplicate
        r.put(3, 1, 740, 400, 2); // palm
        r.put(4, 4, t % 2 ? 1481 : 0, t % 2 ? 0 : 801);
        unsigned sent = 0;
        s.update(r.data, 2 + t / 2 * 8, [&](const Input &event) {
            ++sent;
            const Point a = point(event, 0), b = point(event, 1);
            assert(event.length == 30 && a.slot == 1 && b.slot == 2);
            assert(a.phase == (t ? 4u : 3u) && b.phase == a.phase);
            assert(a.x == 340 + t && a.y == t && b.x == 1140 - t && b.y == 800 - t);
            assert(a.x + b.x == 1480 && a.y + b.y == 800);
            return true;
        });
        assert(sent == 1);
    }
}

// Five contacts reverse at the edges. Four IDs survive every turnover.
// Measure the first packet carrying the new position, plus wire traffic.
unsigned mixedRates() {
    Stream s;
    unsigned reports = 0, bytes = 0, late = 0, peakError = 0, ticks = 0;
    for (unsigned t = 0; t < 1200; ++t) {
        ticks += t % 2 ? 1 : 2; // units of 1/120 s
        const unsigned ms = ticks * 1000 / 120;
        const bool replace = t && t % 10 == 0;
        const unsigned step = t % 20 <= 10 ? t % 20 : 20 - t % 20;
        const unsigned x = step * 148, y = step * 80;
        Raw r;
        r.data[28] = 1;
        for (unsigned i = 0; i < 5; ++i) {
            const unsigned id = i < 4 ? i : 14 + (t / 10) % 2;
            r.put((i + t) % 5, id, i & 1 ? 1480 - x : x, i & 2 ? 800 - y : y);
        }
        unsigned sent = 0;
        s.update(r.data, ms, [&](const Input &p) {
            assert(p.length == 57 && p.bytes[1] && stamp(p) == ms + sent);
            for (unsigned i = 0; i < 5; ++i) {
                const Point a = point(p, i);
                assert(a.slot == i + 1);
                assert(a.phase == (!t ? 3u : i == 4 && replace ? (sent ? 3u : 7u) : 4u));
                if (a.phase == 7) continue;
                const unsigned px = i & 1 ? 1480 - a.x : a.x;
                const unsigned py = i & 2 ? 800 - a.y : a.y;
                if (px != x || py != y) {
                    assert(i < 4 && replace && !sent);
                    ++late;
                    const unsigned error = px > x ? px - x : x - px;
                    if (error > peakError) peakError = error;
                }
            }
            ++sent;
            ++reports;
            bytes += p.length;
            return true;
        });
        assert(sent == 1 + unsigned(replace));
    }
    std::printf("60/120 Hz 15s reports=%u bytes=%u contacts late by 1ms=%u peak X error=%u\n",
                reports, bytes, late, peakError);
    return late;
}

// Lose just the *second* half of a replacement. The survivor must lift
// at the position already seen on the first half, even on disconnect.
unsigned lostPress() {
    Raw pair, change, up;
    pair.put(0, 9, 1480, 800);
    pair.put(1, 0, 600, 200);
    change.put(0, 6, 1, 799);
    change.put(1, 9, 0, 0);
    pair.data[28] = change.data[28] = 1;
    Stream s;
    s.update(pair.data, 100, [](const Input &) { return true; });
    unsigned sent = 0;
    s.update(change.data, 117, [&](const Input &p) {
        assert(p.bytes[1] && point(p, 0).phase == 4);
        assert(point(p, 1).phase == (sent ? 3u : 7u));
        return ++sent == 1;
    });
    assert(sent == 2 && s.resync && s.delivered.count() == 1 && s.delivered.click);
    unsigned attempts = 0, stale = 0;
    s.update(up.data, 125, [&](const Input &p) {
        const Point a = point(p, 0);
        assert(p.length == 21 && !p.bytes[1] && a.slot == 1 && a.phase == 7);
        stale += a.x != 0 || a.y != 0;
        return ++attempts == 2;
    });
    assert(attempts == 2 && !s.resync && !s.delivered.count() && !s.delivered.click);
    s.update(up.data, 126, [](const Input &) { assert(false); return false; });
    Stream cold;
    cold.update(change.data, 1, [](const Input &p) {
        const Point a = point(p, 0), b = point(p, 1);
        assert(stamp(p) == 1 && a.phase == 3 && a.x == 1 && a.y == 799);
        assert(b.phase == 3 && !b.x && !b.y);
        return true;
    });
    assert(cold.delivered.count() == 2 && cold.delivered.click);
    std::printf("lost replacement stale lift attempts=%u/2\n", stale);
    return stale;
}

// A partial lift and a new button press share one rejected report. Only
// retry the lift. The next scan decides whether the button is still down.
unsigned rejectedClickDuringLift() {
    unsigned cases = 0, stale = 0, restarts = 0, movedOnRetry = 0;
    for (unsigned n = 2; n <= slots; ++n) {
        for (unsigned keep = 1; keep < (1u << n) - 1; ++keep) {
            for (unsigned held = 0; held <= 1; ++held) {
                Stream s;
                Raw first, partial, slow;
                partial.data[28] = 1;
                slow.data[28] = uint8_t(held);
                unsigned survivors = 0;
                for (unsigned i = 0; i < n; ++i) {
                    first.put(i, i, 100 + i, 401 + i);
                    if (!(keep & (1u << i))) continue;
                    ++survivors;
                    partial.put(n - 1 - i, i, 101 + i, 400 + i);
                    slow.put(i, i, 102 + i, 399 + i);
                }
                s.update(first.data, 100, [](const Input &) { return true; });
                unsigned attempts = 0;
                s.update(partial.data, 108, [&](const Input &p) {
                    const bool retry = attempts++ != 0;
                    assert(attempts <= 2 && p.length == 12 + 9 * n);
                    assert(stamp(p) == 108 + unsigned(retry));
                    assert(p.bytes[1] == !retry && (p.bytes[9] & 1) == !retry);
                    for (unsigned i = 0; i < n; ++i) {
                        const bool down = keep & (1u << i);
                        const Point a = point(p, i);
                        assert(a.slot == i + 1 && a.phase == (down ? 4u : 7u));
                        assert(a.x == 100 + i + (down && !retry));
                        if (retry && down) movedOnRetry += a.y != 401 + i;
                        else assert(a.y == 401 + i - unsigned(down));
                    }
                    return retry;
                });
                ++cases;
                assert(!s.delivered.click && attempts && s.resync == (attempts == 1));
                stale += s.delivered.count() != survivors;
                unsigned sent = 0;
                s.update(slow.data, 116, [&](const Input &p) {
                    ++sent;
                    if (attempts == 2) {
                        assert(p.length == 12 + 9 * survivors && stamp(p) == 116);
                        assert(p.bytes[1] == held && (p.bytes[9] & 1) == held);
                    }
                    for (unsigned i = 0; i < (p.length - 12) / 9; ++i) {
                        const Point a = point(p, i);
                        restarts += a.phase == 3;
                        if (attempts == 2) {
                            assert(a.phase == 4 && (keep & (1u << (a.slot - 1))));
                            assert(a.x == 101 + a.slot && a.y == 398 + a.slot);
                        }
                    }
                    return true;
                });
                assert(sent == (attempts == 2 ? 1u : 2u));
                assert(!s.resync && s.delivered.count() == survivors && s.delivered.click == held);
            }
        }
    }
    std::printf("rejected click + partial lift cases=%u stale frames=%u restarted contacts=%u\n",
                cases, stale, restarts);
    std::printf("partial lift Y moves on retry=%u\n", movedOnRetry);
    return stale + restarts + movedOnRetry;
}
}

int main() {
    static_assert(slots == 5 && maxX == 1480 && maxY == 800);
    static_assert(sizeof(Stream) == 48 && sizeof(Input) == 64);
    const unsigned motion = drag();
    const unsigned lifts = interruptedLift();
    crossing();
    const unsigned late = mixedRates();
    const unsigned stale = lostPress();
    const unsigned interrupted = rejectedClickDuringLift();
    std::puts("crossing 801 samples, fixed centroid, bounds x=0..1480 y=0..800");
    return motion || lifts || late || stale || interrupted;
}
