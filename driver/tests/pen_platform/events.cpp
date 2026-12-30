// SPDX-License-Identifier: BSD-2-Clause-Patent
// Standalone host test. All bytes are synthetic.
#include "GaokunPenIf1.h"
#include <stdio.h>

using Batch = gkpen::PenIf1Batch;
using Kind = Batch::Kind;
using Event = Batch::Event;

static_assert(Batch::capacity == 7 && sizeof(Batch) <= 16);
static_assert(noexcept(Batch::parse(nullptr, 0)));

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "IF1 check failed at line %d\n", __LINE__); return 1; \
} } while (0)

template<size_t N>
static bool matches(Batch b, const Event (&expected)[N], size_t count = N) {
    if (count > N || b.count != count) return false;
    for (size_t i = 0; i < count; ++i)
        if (b.events[i].kind != expected[i].kind ||
            b.events[i].value != expected[i].value) return false;
    return true;
}

int main() {
    // Two keyboard envelopes between pen events. The first contains an
    // entire false tap. The second is empty. At lengths 44 and 63 the
    // first scalar byte is present but its declared extension is missing.
    constexpr uint8_t mixed[] = {
        2,0,7,0,1,0x08,0x11,1, 22,
        2,0,5,0,2,0x71,0x11,10, 1, 2,0,7,0,1,0x2f,0x11,1,1,
        2,0,5,0,2,0x09,0x11,0,
        2,0,7,0,1,0x71,0x11,2, 1,0,
        2,0,7,0,1,0x09,0x11,1, 0,
        2,0,7,0,1,0x2f,0x11,2, 1,0
    };
    static_assert(sizeof mixed == 64);
    constexpr Event sequence[] = {
        {Kind::LevelPercent,22}, {Kind::Connected,1},
        {Kind::Charging,0}, {Kind::DoubleTap,1}
    };
    unsigned firstOnlyMisses = 0, staleTailMisses = 0;
    for (size_t n = 0; n <= sizeof mixed; ++n) {
        const size_t count = n < 9 ? 0 : n < 45 ? 1 : n < 54 ? 2 : n < 64 ? 3 : 4;
        CHECK(matches(Batch::parse(mixed, n), sequence, count));
        // Negative controls model a caller delivering only the first
        // frame, or passing the full buffer including stale tail bytes.
        if (!matches(Batch::parse(mixed, n < 9 ? n : 9), sequence, count))
            ++firstOnlyMisses;
        if (!matches(Batch::parse(mixed, sizeof mixed), sequence, count))
            ++staleTailMisses;
    }
    CHECK(firstOnlyMisses == 20 && staleTailMisses == 64);

    // Exhaust the declared length and actual length independently. This
    // includes the largest valid payload, all truncations and empty frames.
    uint8_t scalar[64] = {2,0,7,0,1,0x08,0x11,0,22};
    for (unsigned len = 0; len <= 255; ++len) {
        scalar[7] = static_cast<uint8_t>(len);
        for (size_t n = 0; n <= sizeof scalar; ++n) {
            const size_t count = len && n >= 8 + len ? 1 : 0;
            CHECK(matches(Batch::parse(scalar, n), sequence, count));
        }
    }

    // A keyboard envelope carrying a pen-looking payload, multiple pen
    // events, extension bytes, an unrelated event, and zero padding.
    constexpr uint8_t shared[64] = {
        2,0,5,0,2,0x08,0x11,9, 2,0,7,0,1,0x2f,0x11,1,1,
        2,0,7,0,1,0x08,0x11,3, 100,0,0,
        2,0,7,0,1,0x09,0x11,1, 1,
        2,0,7,0,1,0x72,0x11,1, 0,
        2,0,7,0,1,0x71,0x11,1, 0,
    };
    constexpr Event power[] = {
        {Kind::LevelPercent,100}, {Kind::Charging,1}, {Kind::Connected,0}
    };
    CHECK(matches(Batch::parse(shared, sizeof shared), power));

    // All seven slots used. Preserve both transitions, both tap edges
    // and both level updates so a consumer can apply them in order.
    constexpr uint8_t burst[] = {
        2,0,7,0,1,0x08,0x11,1, 37,
        2,0,7,0,1,0x71,0x11,1, 0,
        2,0,7,0,1,0x71,0x11,1, 1,
        2,0,7,0,1,0x2f,0x11,1, 1,
        2,0,7,0,1,0x09,0x11,1, 0,
        2,0,7,0,1,0x2f,0x11,1, 1,
        2,0,7,0,1,0x08,0x11,1, 0
    };
    constexpr Event ordered[] = {
        {Kind::LevelPercent,37}, {Kind::Connected,0}, {Kind::Connected,1},
        {Kind::DoubleTap,1}, {Kind::Charging,0}, {Kind::DoubleTap,1},
        {Kind::LevelPercent,0}
    };
    CHECK(matches(Batch::parse(burst, sizeof burst), ordered));
    for (size_t cut = 0; cut <= sizeof burst; ++cut) {
        const Batch a = Batch::parse(burst, cut);
        const Batch b = Batch::parse(burst + cut, sizeof burst - cut);
        CHECK(matches(a, ordered, cut / 9));
        // Fragments starting inside this fixture never begin with 02.
        CHECK(b.count == (cut % 9 ? 0 : 7 - cut / 9));
        for (size_t i = 0; i < b.count; ++i) {
            const Event e = ordered[a.count + i];
            CHECK(b.events[i].kind == e.kind && b.events[i].value == e.value);
        }
    }

    // Empty, invalid, conflicting and unrelated values consume their
    // frames. A later valid pen message must still arrive exactly once.
    constexpr uint8_t invalid[] = {
        2,0,7,0,1,0x08,0x11,0,
        2,0,7,0,1,0x08,0x11,1, 101,
        2,0,7,0,1,0x09,0x11,1, 2,
        2,0,7,0,1,0x71,0x11,1, 2,
        2,0,7,0,1,0x2f,0x11,1, 0,
        2,0,7,0,1,0x7f,0x11,1, 1,
        2,0,7,0,1,0x2f,0x11,1, 1
    };
    constexpr Event tap[] = {{Kind::DoubleTap,1}};
    CHECK(matches(Batch::parse(invalid, sizeof invalid), tap));

    constexpr uint8_t channels[] = {
        2,0,7,0,2,0x2f,0x11,1, 1,
        2,0,5,0,1,0x71,0x11,1, 1,
        2,0,5,0,2,0x09,0x11,1, 1,
        2,0,7,0,1,0x2f,0x11,1, 1
    };
    CHECK(matches(Batch::parse(channels, sizeof channels), tap));
    CHECK(!Batch::parse(nullptr, 9).count);
    CHECK(!Batch::parse(shared, 0).count);
    CHECK(!Batch::parse(shared, 65).count);
    CHECK(!Batch::parse(shared, SIZE_MAX).count);

    // A corrupt header or overlong payload ends this completion. Keep
    // the prefix and never search through the damaged tail for a tap.
    uint8_t broken[] = {
        2,0,7,0,1,0x2f,0x11,1, 1,
        2,0,7,0,1,0x08,0x11,1, 16,
        2,0,7,0,1,0x2f,0x11,1, 1
    };
    constexpr size_t framing[] = {0,1,3,6,7};
    for (size_t index : framing) {
        uint8_t &byte = broken[9 + index];
        const uint8_t saved = byte;
        byte = 0xff;
        CHECK(matches(Batch::parse(broken, sizeof broken), tap));
        byte = saved;
    }
    puts("IF1 synthetic fixtures passed");
    return 0;
}
