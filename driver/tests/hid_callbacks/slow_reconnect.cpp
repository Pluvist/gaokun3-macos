// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run with slow_reconnect.py. Only the test HID sink injects rejections.
#define TEST_LIFETIME
#include "slow_host.h"

namespace {
struct Device {
    IOService bus, iface;
    Pipe pipe;
    GaokunCoverIf cover;
    void start() {
        iface.number = 2;
        iface.pipeRef = &pipe;
        iface.provider = &bus;
        assert(cover.start(&iface) && cover.trackpad && pipe.armed() == 3);
    }
    ~Device() {
        if (cover.opened) cover.stop(&iface);
        pipe.abort();
        assert(!cover.opened && !iface.openedMock && !pipe.armed() && !cover.draining && cover.refs == 1);
        cover.free();
        assert(pipe.refs == 1 && iface.refs == 1);
    }
};

void touch(uint8_t *raw, unsigned record, unsigned id, unsigned x, unsigned y) {
    uint8_t *p = raw + 5 * record;
    p[0] = uint8_t(id * 4 + 3);
    gkpad::write16(p + 1, x);
    gkpad::write16(p + 3, y);
    ++raw[27];
}

enum Stage { normal, partial, dragging, unplug, quiet, click, holding, up };
Stage stage;
bool losePartial, loseUp;
unsigned terminal, fresh, cases, restarts, stale, clicks, late, samples, step;

void checkPoint(const uint8_t *p, unsigned phase, int x, int y) {
    assert((p[3] >> 5) == phase && (p[8] & 127) == 1);
    assert((gkpad::read16(p) & 8191) == ((x - 740) & 8191));
    assert(((p[1] >> 5 | p[2] << 3 | p[3] << 11) & 8191) == ((400 - y) & 8191));
}
}

bool rejectPad(IOService *, Buffer *buf) {
    const uint8_t *p = buf->bytes;
    assert(p[0] == 2 && p[1] == (p[9] & 1));
    if (stage == partial && losePartial) {
        assert(p[1] && buf->length == 30 && (p[24] >> 5) == 7);
        losePartial = false;
        return true;
    }
    if (stage == dragging) {
        if (p[7] == 2) {
            // The old stream lifts both previously delivered IDs on resync.
            assert(buf->length == 30 && !p[1] && (p[15] >> 5) == 7 && (p[24] >> 5) == 7);
        } else {
            assert(p[1] && buf->length == 21);
            const unsigned phase = p[15] >> 5;
            assert(phase == 4 || phase == 3);
            checkPoint(p + 12, phase, 740 + step, 400 - step);
            ++samples;
        }
    }
    if (stage == unplug) {
        assert(!p[1] && buf->length == 21 && p[7] == 2);
        checkPoint(p + 12, 7, 744, 396);
        ++terminal;
        return loseUp && terminal == 1;
    }
    assert(stage != quiet);
    if (stage == click || stage == holding || stage == up) {
        assert(buf->length == 21 && p[1] == (stage != up));
        checkPoint(p + 12, stage == click ? 3 : stage == holding ? 4 : 7, 0, 800);
        ++fresh;
    }
    return false;
}

static void replay(unsigned slot, bool notification, bool reject, bool dropUp) {
    Device old, next;
    stage = normal;
    old.start();
    auto *pad = old.cover.trackpad;
    const unsigned initial = mtClicks;
    uint8_t two[29]{}, drag[29]{}, empty[29]{};
    touch(two, 0, 15, 740, 400);
    touch(two, 1, 7, 1200, 100);
    ticks = (uint64_t(1 << 21) - 128) * 24000;
    old.pipe.complete(slot, two, sizeof two);
    touch(drag, 4, 15, 741, 399);
    drag[28] = 1;
    ticks += 8 * 24000;
    stage = partial;
    losePartial = reject;
    old.pipe.complete(slot ^ 1, drag, sizeof drag);
    assert(!losePartial);
    stale += pad->stream.delivered.count() != 1;
    stage = dragging;
    // 125 Hz packed scans. Just one count per axis every 512 ms.
    for (unsigned j = 0; j < 128; ++j) {
        uint8_t pair[58]{};
        const unsigned d = 1 + j / 32;
        step = d;
        const unsigned prior = samples;
        for (unsigned k = 0; k < 2; ++k) {
            uint8_t *r = pair + 29 * k;
            touch(r, 4 * k, 15, 740 + d, 400 - d);
            gkpad::write16(r + 25, 65500 + j * 160 + k * 80);
            r[28] = 1;
        }
        ticks += 16 * 24000;
        old.pipe.complete(slot ^ (j & 1), pair, sizeof pair);
        const auto &a = pad->stream.delivered.contacts[0];
        assert(a.down && a.id == 15 && a.x == 740 + d && a.y == 400 - d);
        assert(pad->stream.delivered.click && pad->stream.lastMs == ticks / 24000);
        assert(samples == prior + 2);
    }
    assert(mtClicks == initial + 1 && pad->downs >= 2 && pad->ups + 1 == pad->downs);
    restarts += pad->downs - 2;
    terminal = fresh = 0;
    stage = unplug;
    loseUp = dropUp;
    old.pipe.deferredAbort = true;
    old.iface.inactive = true;
    if (notification) old.cover.willTerminate(&old.iface, 0);
    else old.pipe.complete(slot, drag, sizeof drag);
    assert(terminal == 1 + unsigned(dropUp) && pad->ups == pad->downs);
    assert(!pad->stream.resync && !pad->stream.delivered.count() && !pad->stream.delivered.click);
    stage = quiet;
    old.cover.stop(&old.iface);
    const unsigned reports = pad->reports;
    next.start();
    auto *newPad = next.cover.trackpad;
    // Complete an old queued drag only after a new IF2 owner has bound.
    assert(old.pipe.armed() & (1u << (slot ^ 1)));
    old.pipe.complete(slot ^ 1, drag, sizeof drag);
    old.pipe.abort();
    ++late;
    assert(pad->reports == reports && gIf2Owner == &next.cover);
    for (unsigned i = 0; i < 16; ++i) next.pipe.complete(i & 1, empty, sizeof empty);
    assert(!newPad->reports && !newPad->stream.lastMs && mtClicks == initial + 1);
    uint8_t tap[29]{};
    touch(tap, 2, 15, 0, 800);
    tap[28] = 1;
    for (auto phase : {click, holding, up}) {
        stage = phase;
        ticks += 8 * 24000;
        next.pipe.complete(slot, phase == up ? empty : tap, 29);
    }
    stage = quiet;
    next.pipe.complete(slot ^ 1, empty, sizeof empty);
    assert(fresh == 3 && newPad->downs == 1 && newPad->ups == 1 && mtClicks == initial + 2);
    assert(!newPad->stream.delivered.count() && !newPad->stream.delivered.click && !newPad->stream.resync);
    ++clicks;
    ++cases;
}

int main() {
    bindingLock = IOLockAlloc();
    for (unsigned n = 0; n < 16; ++n) {
        replay(n & 1, n & 2, n & 4, n & 8);
        assert(!objects && locks == 1 && !held && !inputHeld && !bound && !gIf2Owner && !staleReports);
    }
    IOLockFree(bindingLock);
    assert(!locks);
    std::printf("cases=%u scans=%u stale_partial=%u restarts=%u late_suppressed=%u clean_clicks=%u\n",
                cases, samples, stale, restarts, late, clicks);
    return stale || restarts;
}
