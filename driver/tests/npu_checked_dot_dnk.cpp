// SPDX-License-Identifier: BSD-2-Clause-Patent
// Cross-check with the real DNKERN host-only translation unit. No device I/O.
#include "../tools/npu/CheckedDot.h"
#include "../tools/npu/DnkDot4.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

#if !defined(DNK_HOST_TEST) || defined(__hexagon__)
#error "Build this test with DNK_HOST_TEST on the host only"
#endif

namespace {
using namespace checked_dot;

#define CHECK(expr) do { if (!(expr)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); std::abort(); \
} } while (false)

static_assert(kTile == dnk::kBytes && kLanes == dnk::kLanes);
constexpr auto scalar = dnk::describe(false);
constexpr auto vector128 = dnk::describe(true);
constexpr dnk::Caps fixture{449, true, 68, 0, 0, false};
constexpr Bytes bytes(const dnk::Descriptor &d) { return {d.bytes, sizeof(d.bytes)}; }
constexpr Evidence evidence(dnk::Caps c, Bytes descriptor) {
    return {c.socId, true, c.applicationCdsp, c.arch, c.hvxArch, c.hvxBytes,
            c.signedVrmpy, descriptor};
}
constexpr auto local = evidence(fixture, bytes(scalar));

void compatibility() {
    auto verify = [](dnk::Caps c, Bytes desc, dnk::Variant want) {
        CHECK(dnk::select(c, desc.data, desc.size) == want);
        Dispatcher d(0);
        const auto e = evidence(c, desc);
        CHECK(d.attach(&e, 1, 0) ==
              (want == dnk::Variant::Reject ? Status::Unsupported : Status::Ready));
        if (want == dnk::Variant::Reject)
            CHECK(d.poll(0) == Status::Unavailable);
    };
    const dnk::Caps full{449, true, 68, 68, 128, true};
    for (bool hvx : {false, true}) {
        const auto original = dnk::describe(hvx);
        verify(full, bytes(original), hvx ? dnk::Variant::Hvx128 : dnk::Variant::Scalar);
        for (size_t i = 0; i < sizeof(original) * 8; ++i) {
            auto changed = original;
            changed.bytes[i / 8] ^= uint8_t(1u << (i % 8));
            verify(full, bytes(changed), dnk::Variant::Reject);
        }
        auto c = full;
        c.socId = 450;
        verify(c, bytes(original), dnk::Variant::Reject);
        c = full;
        c.applicationCdsp = false;
        verify(c, bytes(original), dnk::Variant::Reject);
        c = full;
        c.arch = 73;
        verify(c, bytes(original), dnk::Variant::Reject);
        verify(full, {original.bytes, SIZE_MAX}, dnk::Variant::Reject);
    }
    verify(fixture, bytes(vector128), dnk::Variant::Reject);
    verify(fixture, bytes(scalar), dnk::Variant::Scalar);
    Dispatcher d(0);
    auto nonlocal = local;
    nonlocal.local = false;
    CHECK(d.attach(&nonlocal, 1, 0) == Status::Unsupported);
    CHECK(d.attach(nullptr, 1, 0) == Status::Unavailable);
}

// Keep the caller's padded byte views distinct from DNKERN's aligned tiles.
constexpr size_t count = 8;
template<size_t step> struct Snapshot {
    uint8_t data[1 + (count - 1) * step + kTile]{};
    uint8_t *row(size_t r) { return data + 1 + r * step; }
    Rows view() const { return {{data + 1, sizeof(data) - 1}, step}; }
};

uint32_t randomWord(uint32_t &seed) {
    seed = seed * 1664525u + 1013904223u;
    return seed;
}

// Four separately widened products. No use of CheckedDot's sign conversion,
// DNKERN's reduction loop, or the returned words to derive expectations.
int64_t reference(const int8_t *x, const int8_t *y) {
    return (int64_t(x[0]) * y[0] + int64_t(x[2]) * y[2]) +
           (int64_t(x[1]) * y[1] + int64_t(x[3]) * y[3]);
}

struct Batch {
    Snapshot<131> a;
    Snapshot<179> b;
    Snapshot<143> out;

    void prepare(uint32_t &seed, size_t first) {
        for (size_t r = 0; r < count; ++r) {
            const size_t index = first + r;
            for (size_t i = 0; i < kTile; ++i) {
                a.row(r)[i] = uint8_t(index < 65536 ? index / 256 : randomWord(seed) >> 24);
                b.row(r)[i] = uint8_t(index < 65536 ? index % 256 : randomWord(seed) >> 24);
            }
        }
    }

    Ticket start(Dispatcher &d, uint64_t now, uint64_t end) const {
        const auto s = d.begin(count, a.view(), b.view(), now, end);
        CHECK(s.status == Status::Pending);
        return s.ticket;
    }

    // Host-only scalar leaf, always guarded by the actual DNKERN checks.
    void runHostLeaf() {
        CHECK(dnk::select(fixture, scalar.bytes, sizeof(scalar)) == dnk::Variant::Scalar);
        for (size_t r = 0; r < count; ++r) {
            alignas(128) int8_t x[128], y[128];
            alignas(128) int32_t result[32];
            std::memcpy(x, a.row(r), sizeof(x));
            std::memcpy(y, b.row(r), sizeof(y));
            CHECK(dnk::validTile(x, sizeof(x), y, sizeof(y), result, sizeof(result)));
            int64_t expected[kLanes];
            for (size_t i = 0; i < kLanes; ++i) {
                expected[i] = reference(x + 4 * i, y + 4 * i);
                result[i] = INT32_MIN; // Impossible dot value detects unwritten lanes.
            }
            dnk_cpu_test_dot4(x, y, result);
            CHECK(std::memcmp(x, a.row(r), sizeof(x)) == 0);
            CHECK(std::memcmp(y, b.row(r), sizeof(y)) == 0);
            for (size_t i = 0; i < kLanes; ++i) {
                CHECK(expected[i] == result[i]);
                for (unsigned j = 0; j < 4; ++j)
                    out.row(r)[4 * i + j] = uint8_t(uint32_t(result[i]) >> (8 * j));
            }
        }
    }

    Returned reply(Ticket t) const {
        return {t, Outcome::Completed, bytes(scalar), count, out.view()};
    }
};

void crossCheck() {
    Dispatcher d(0);
    CHECK(d.attach(&local, 1, 0) == Status::Ready);
    Batch batch;
    uint32_t seed = 0x5ab423u;
    constexpr size_t tiles = 65536 + 4096;
    static_assert(tiles % count == 0);
    for (size_t i = 0; i < tiles; i += count) {
        batch.prepare(seed, i);
        const Ticket t = batch.start(d, i, i + 3);
        batch.runHostLeaf();
        CHECK(d.dispatch(batch.reply(t), i + 2) == Status::Verified);
    }
    std::printf("PASS DNKERN host leaf vs int64 and dispatcher: %zu tiles, %zu lanes\n",
                tiles, tiles * kLanes);
}

void reordered(const Batch &a, const Batch &b) {
    Dispatcher d(40);
    CHECK(d.attach(&local, 41, 0) == Status::Ready);
    const auto old = a.reply(a.start(d, 0, 10));
    CHECK(d.poll(9) == Status::Pending);
    CHECK(d.poll(10) == Status::TimedOut);
    const auto current = b.reply(b.start(d, 11, 100));
    CHECK(d.dispatch(old, 12) == Status::Stale);
    auto wrong = current;
    wrong.ticket.epoch = UINT64_MAX;
    wrong.outcome = Outcome::Crashed;
    CHECK(d.dispatch(wrong, 13) == Status::Stale);
    wrong = current;
    wrong.ticket.sequence = UINT64_MAX;
    CHECK(d.dispatch(wrong, 14) == Status::Stale);
    CHECK(d.dispatch(current, 99) == Status::Verified);
    CHECK(d.dispatch(current, 100) == Status::Stale);
    CHECK(d.dispatch(old, 101) == Status::Stale);
    auto crash = a.reply(a.start(d, 102, 200));
    crash.outcome = Outcome::Crashed;
    CHECK(d.dispatch(crash, 103) == Status::Crashed);
    CHECK(d.attach(&local, 41, 104) == Status::Stale);
    CHECK(d.attach(&local, 42, 104) == Status::Ready);
    const auto fresh = a.reply(a.start(d, 104, 108));
    CHECK(fresh.ticket.sequence == old.ticket.sequence);
    CHECK(d.dispatch(old, 105) == Status::Stale); // Identical output and sequence.
    CHECK(d.dispatch(fresh, 107) == Status::Verified);
    const auto late = a.reply(a.start(d, UINT64_MAX - 2, UINT64_MAX));
    CHECK(d.dispatch(late, UINT64_MAX) == Status::TimedOut);
    CHECK(d.dispatch(late, UINT64_MAX) == Status::Stale);
}

void negativeControls(Batch &a, const Batch &b) {
    Dispatcher d(0);
    CHECK(d.attach(&local, 1, 1) == Status::Ready);
    CHECK(d.begin(SIZE_MAX, a.a.view(), a.b.view(), 1, 2).status == Status::InvalidInput);
    const Rows oversized[] = {
        {{a.a.row(0), SIZE_MAX}, 131},
        {{a.a.row(0), kTile}, SIZE_MAX / 2 + 1},
        {{a.a.row(0), SIZE_MAX}, PTRDIFF_MAX},
        {{a.a.row(0), SIZE_MAX}, SIZE_MAX}
    };
    for (auto bad : oversized) {
        CHECK(d.begin(count, bad, a.b.view(), 1, 2).status == Status::InvalidInput);
        CHECK(d.begin(count, a.a.view(), bad, 1, 2).status == Status::InvalidInput);
        auto reply = a.reply(a.start(d, 1, 2));
        reply.output = bad;
        CHECK(d.dispatch(reply, 1) == Status::InvalidReply);
    }
    auto wrong = a.reply(a.start(d, 1, 2));
    wrong.rows = SIZE_MAX;
    CHECK(d.dispatch(wrong, 1) == Status::InvalidReply);
    wrong = a.reply(a.start(d, 1, 2));
    wrong.descriptor = bytes(vector128);
    CHECK(d.dispatch(wrong, 1) == Status::InvalidReply);
    CHECK(d.dispatch(b.reply(a.start(d, 1, 2)), 1) == Status::Mismatch);
    for (size_t r = 0; r < count; ++r) {
        for (size_t lane = 0; lane < kLanes; ++lane) {
            const auto reply = a.reply(a.start(d, 1, 2));
            uint8_t &low = a.out.row(r)[4 * lane];
            low ^= 1; // +/-1 in exactly one signed word.
            CHECK(d.dispatch(reply, 1) == Status::Mismatch);
            low ^= 1;
            CHECK(d.dispatch(reply, 1) == Status::Stale);
        }
    }
    CHECK(d.dispatch(a.reply(a.start(d, 1, 2)), 1) == Status::Verified);
}
} // namespace

int main() {
    compatibility();
    crossCheck();
    Batch a, b;
    uint32_t seed = 123;
    a.prepare(seed, 65536);
    b.prepare(seed, 65536);
    a.runHostLeaf();
    b.runHostLeaf();
    reordered(a, b);
    negativeControls(a, b);
    std::puts("PASS host only: 256 descriptor flips, device checks, timing, replay, overflow, 256 lane errors");
}
