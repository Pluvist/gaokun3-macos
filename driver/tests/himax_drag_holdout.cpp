// SPDX-License-Identifier: GPL-2.0-only
// Reuse the original single-stroke host, with a separate continuous router.
#include <stdio.h>
#include "himax_edge_adjust.cpp"

struct Receiver {
    gaokun::Digitizer digitizer{};
    unsigned downs = 0, ups = 0, rejected = 0;
    int last = -1;
    bool active = false;

    bool packet(const uint8_t *b, unsigned len, int tick, const GkContact *tip, bool accept)
    {
        assert(len == 61 && b[0] == 1 && b[1] == (tip ? 7 : 4) && b[2] == 1);
        for (unsigned i = 7; i < len; ++i) assert(!b[i]);
        const int x = b[3] + 256*b[4], y = b[5] + 256*b[6];
        assert(x == (tip ? tip->x : last)*32767/2559 && y == 799*32767/1599);
        if (!accept) {
            assert(!tip && active);
            ++rejected;
            return false;
        }
        last = (x*2559+16383)/32767;
        // Only accepted edges change receiver state. Preserve edge ordering
        // even if a queued UP and a fresh DOWN arrive at the same tick.
        if (!tip || !active) {
            assert(active != bool(tip));
            printf(" %d %d %d", int(bool(tip)), tick, 1279-last);
            if (tip) ++downs;
            else ++ups;
            active = bool(tip);
        }
        return true;
    }
};

extern "C" void retouch_step(bool first, bool final, int mode, int tick, const GkContact *tip, bool lift)
{
    static Receiver r;
    if (first) r = {};
    auto &d = r.digitizer;
    // The real worker tries a pending lift before processing the next
    // contact. In mode 3 both polls still fail, but submit can then drain.
    bool drained = d.delivery.flush([&](const uint8_t *b) {
        return r.packet(b, pianotouch::kScreenReportBytes, tick, nullptr, mode != 3);
    });
    assert(drained == !d.delivery.retry);
    if (tip || lift) {
        bool pending = d.delivery.retry;
        const bool fail = lift && !d.router.ups && mode >= 2;
        pianotouch::NativeContact input{};
        if (tip) {
            assert(tip->id == 1 && !tip->palm && tip->y == 799);
            input = {1, false, tip->x, tip->y, tip->x, tip->y};
        }
        d.update(tip ? &input : nullptr, unsigned(tip != nullptr), false,
                 [&](const uint8_t *b, unsigned len) {
            if (pending) {
                pending = false;
                return r.packet(b, len, tick, nullptr, true);
            }
            return r.packet(b, len, tick, tip, !fail);
        });
        assert(!pending && d.delivery.retry == fail && r.active == (tip || fail));
        if (tip) assert(r.last == tip->x);
    }
    if (final) {
        unsigned contacts = mode ? 2 : 1;
        assert(!r.active && !d.delivery.retry && !d.recovering && pianotouch::nativeIdle(d.router));
        assert(!d.router.cancels && d.router.downs == contacts && d.router.ups == contacts);
        assert(r.downs == contacts && r.ups == contacts);
        for (const auto &slot : d.delivery.slots) assert(!slot.contact);
        printf(" %u\n", r.rejected);
    }
}
