// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../tools/npu/CheckedDot.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace checked_dot;

#define CHECK(expr) do { if (!(expr)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); std::abort(); \
} } while (false)

namespace {
// Test fixtures only. No discovery, transport, or hardware execution.
constexpr uint8_t scalar[] = {'D','N','K','4',1,16,68,0,0,32,4,2,1,4,128,0};
constexpr uint8_t vector128[] = {'D','N','K','4',1,16,68,128,1,32,4,2,1,4,128,0};
constexpr Evidence base{449, true, true, 68, 0, 0, 0, {scalar, sizeof(scalar)}};
constexpr Evidence hvx{449, true, true, 68, 68, 128, true, {vector128, sizeof(vector128)}};

struct Buffer {
    size_t stride;
    std::vector<uint8_t> bytes;

    Buffer(size_t count, size_t step) : stride(step), bytes(1 + (count - 1) * step + 128, 0xa5) {}
    uint8_t *row(size_t r) { return bytes.data() + 1 + r * stride; }
    Rows view() { return {{row(0), bytes.size() - 1}, stride}; }
};

struct Work {
    size_t rows;
    Buffer a, b, out;

    explicit Work(size_t count = 3) : rows(count), a(rows, 131), b(rows, 179), out(rows, 143) {
        for (size_t r = 0; r < rows; ++r)
            for (unsigned i = 0; i < 128; ++i) {
                a.row(r)[i] = uint8_t(i * 31 + 43 * r);
                b.row(r)[i] = uint8_t(i * 29 + 7 * r);
            }
        compute();
    }

    // Independent synthetic producer: widen signed bytes to int64 and accumulate
    // an entire row before serializing to little endian, independent of host ABI.
    void compute() {
        for (size_t r = 0; r < rows; ++r) {
            int64_t sums[32]{};
            for (unsigned i = 0; i < 128; ++i) {
                int8_t x, y;
                std::memcpy(&x, a.row(r) + i, 1);
                std::memcpy(&y, b.row(r) + i, 1);
                sums[i / 4] += int64_t(x) * y;
            }
            for (unsigned i = 0; i < 128; ++i)
                out.row(r)[i] = uint8_t(uint32_t(sums[i / 4]) >> (8 * (i % 4)));
        }
    }

    Ticket start(Dispatcher &d, uint64_t now = 1, uint64_t end = 10) {
        const Submission s = d.begin(rows, a.view(), b.view(), now, end);
        CHECK(s.status == Status::Pending && s.ticket.sequence && s.ticket.epoch);
        return s.ticket;
    }

    Returned reply(Ticket t, Bytes descriptor = base.descriptor) {
        return {t, Outcome::Completed, descriptor, rows, out.view()};
    }
};

void capabilities() {
    Dispatcher d(0);
    Work w;
    CHECK(d.poll(0) == Status::Unavailable);
    CHECK(d.attach(nullptr, 1, 0) == Status::Unavailable);
    CHECK(d.begin(3, w.a.view(), w.b.view(), 1, 10).status == Status::Unavailable);
    CHECK(d.dispatch(w.reply({1, 1}), 1) == Status::Unavailable);
    CHECK(d.attach(&base, 0, 0) == Status::Stale);
    auto reject = [&](Evidence e) { CHECK(d.attach(&e, 1, 0) == Status::Unsupported); };
    Evidence e = base;
    e.local = false; reject(e);
    e = base; e.applicationCdsp = false; reject(e);
    e = base; e.socId = 0; reject(e);
    e = base; e.socId = 450; reject(e);
    e = base; e.arch = 73; reject(e);
    e = hvx; e.hvxArch = 0; reject(e);
    e = hvx; e.hvxBytes = 64; reject(e);
    e = hvx; e.signedVrmpy = false; reject(e);
    e = base; e.descriptor = hvx.descriptor; reject(e);
    e = base; e.descriptor = {nullptr, 16}; reject(e);
    e = base; e.descriptor.size = 15; reject(e);
    e = base; e.descriptor.size = 17; reject(e);

    for (Evidence fixture : {base, hvx}) {
        for (unsigned i = 0; i < 16; ++i) {
            uint8_t bad[16];
            std::memcpy(bad, fixture.descriptor.data, 16);
            bad[i] ^= 1;
            e = fixture;
            e.descriptor = {bad, 16};
            reject(e);
            Dispatcher other(0);
            CHECK(other.attach(&fixture, 1, 1) == Status::Ready);
            CHECK(other.dispatch(w.reply(w.start(other), e.descriptor), 1) == Status::InvalidReply);
        }
    }
    CHECK(d.attach(&hvx, 1, 1) == Status::Ready);
    CHECK(d.attach(&base, 2, 1) == Status::Busy);
    CHECK(d.dispatch(w.reply(w.start(d)), 1) == Status::InvalidReply);
    CHECK(d.dispatch(w.reply(w.start(d), hvx.descriptor), 1) == Status::Verified);
}

void shapes() {
    Dispatcher d(0);
    CHECK(d.attach(&base, 1, 0) == Status::Ready);
    Work w;
    auto malformed = [&](Rows bad) {
        const Rows ok = w.a.view();
        const auto s = d.begin(3, bad, ok, 1, 2);
        CHECK(s.status == Status::InvalidInput && s.ticket.sequence == 0 && s.ticket.epoch == 0);
        CHECK(d.begin(3, ok, bad, 1, 2).status == Status::InvalidInput);
        auto r = w.reply(w.start(d));
        r.output = bad;
        CHECK(d.dispatch(r, 1) == Status::InvalidReply);
        CHECK(d.dispatch(w.reply(r.ticket), 1) == Status::Stale);
    };
    Rows v = w.a.view();
    --v.span.size; malformed(v);
    v.span.size += 2; malformed(v);
    v = w.a.view(); v.span.data = nullptr; malformed(v);
    v = w.a.view(); v.stride = 0; malformed(v);
    v.stride = 127; v.span.size = 382; malformed(v);
    v.stride = SIZE_MAX / 2 + 1; v.span.size = 128; malformed(v);
    v.stride = SIZE_MAX; v.span.size = SIZE_MAX; malformed(v);
    for (size_t n : {size_t(0), kMaxRows + 1, SIZE_MAX}) {
        CHECK(d.begin(n, w.a.view(), w.b.view(), 1, 3).status == Status::InvalidInput);
        auto r = w.reply(w.start(d));
        r.rows = n;
        CHECK(d.dispatch(r, 1) == Status::InvalidReply);
    }
    auto r = w.reply(w.start(d));
    r.descriptor = {nullptr, 16};
    CHECK(d.dispatch(r, 1) == Status::InvalidReply);
    r = w.reply(w.start(d));
    r.descriptor.size = 15;
    CHECK(d.dispatch(r, 1) == Status::InvalidReply);
    r = w.reply(w.start(d));
    r.outcome = static_cast<Outcome>(255);
    CHECK(d.dispatch(r, 1) == Status::InvalidReply);
    r = w.reply(w.start(d));
    r.outcome = Outcome::Failed;
    CHECK(d.dispatch(r, 1) == Status::Failed);
    CHECK(d.dispatch(w.reply(r.ticket), 1) == Status::Stale);
}

void numeric() {
    Dispatcher d(0);
    CHECK(d.attach(&base, 1, 1) == Status::Ready);
    Work dense(2);
    dense.a = Buffer(2, 128);
    dense.out = Buffer(2, 128);
    for (unsigned i = 0; i < 256; ++i)
        dense.a.row(0)[i] = uint8_t(i);
    dense.b = dense.a;
    dense.compute();
    const auto same = d.begin(2, dense.a.view(), dense.a.view(), 1, 2);
    CHECK(same.status == Status::Pending);
    CHECK(d.dispatch(dense.reply(same.ticket), 1) == Status::Verified);
    Work tile(1);
    Rows invalid = tile.a.view();
    invalid.stride = SIZE_MAX;
    CHECK(d.begin(1, invalid, tile.b.view(), 1, 2).status == Status::InvalidInput);
    for (int x = -128; x <= 127; ++x)
        for (int y = -128; y <= 127; ++y) {
            std::memset(tile.a.row(0), uint8_t(x), 128);
            std::memset(tile.b.row(0), uint8_t(y), 128);
            tile.compute();
            if (x == -128 && y == -128)
                CHECK(std::memcmp(tile.out.row(0), "\x00\x00\x01\x00", 4) == 0);
            if (x == -128 && y == 127)
                CHECK(std::memcmp(tile.out.row(0), "\x00\x02\xff\xff", 4) == 0);
            CHECK(d.dispatch(tile.reply(tile.start(d)), 1) == Status::Verified);
        }
    Work w(kMaxRows);
    const Ticket frozen = w.start(d);
    w.a.row(0)[0] ^= 1;
    w.b.row(1)[1] ^= 1;
    w.out.row(0)[128] ^= 1; // Padding is ignored.
    CHECK(d.dispatch(w.reply(frozen), 1) == Status::Verified);
    w.compute();
    for (size_t r = 0; r < w.rows; ++r)
        for (unsigned i = 0; i < 128; ++i) {
            const Ticket t = w.start(d);
            w.out.row(r)[i] ^= 0x80;
            CHECK(d.dispatch(w.reply(t), 1) == Status::Mismatch);
            w.out.row(r)[i] ^= 0x80;
            CHECK(d.dispatch(w.reply(t), 1) == Status::Stale);
        }
    CHECK(d.dispatch(w.reply(w.start(d)), 1) == Status::Verified);
}

// Alternate short and long, unaligned, padded rows on one dispatcher. Reuse
// ticket sequence numbers only in a fresh epoch after a simulated restart.
void mixedSequence() {
    Ticket first{};
    for (uint64_t epoch = 1; epoch <= 2; ++epoch) {
        Dispatcher d(epoch - 1);
        const auto &caps = epoch == 1 ? base : hvx;
        CHECK(d.attach(&caps, epoch, 0) == Status::Ready);
        for (size_t k = 0; k < kMaxRows; ++k) {
            const size_t rows = k % 2 ? kMaxRows - k / 2 : 1 + k / 2;
            Work w(rows);
            for (size_t r = 0; r < rows; ++r)
                for (size_t i = 0; i < kTile; ++i) {
                    w.a.row(r)[i] ^= uint8_t(127 * k + epoch + r);
                    w.b.row(r)[i] ^= uint8_t(129 * k + epoch + i);
                }
            // The last A byte will change after submission. Its multiplier
            // must be nonzero for that change to affect the last dot.
            w.b.row(rows - 1)[kTile - 1] |= 1;
            w.compute();
            const auto t = w.start(d);
            CHECK(t.epoch == epoch && t.sequence == 2 * k + 1);
            if (!first.epoch) first = t;
            else CHECK(d.dispatch(w.reply(first, caps.descriptor), 1) == Status::Stale);
            w.out.row(rows - 1)[kTile - 1] ^= 1;
            CHECK(d.dispatch(w.reply(t, caps.descriptor), 1) == Status::Mismatch);
            w.out.row(rows - 1)[kTile - 1] ^= 1;
            const auto frozen = w.start(d);
            w.a.row(rows - 1)[kTile - 1] ^= 128;
            CHECK(d.dispatch(w.reply(frozen, caps.descriptor), 1) == Status::Verified);
        }
        d.disconnect();
        CHECK(d.poll(1) == Status::Unavailable);
    }
}

// Shift B one byte into A. The views overlap but their products differ from
// A squared. Keep the same storage while changing both values and row count.
void overlappingExtremes() {
    Dispatcher d(0);
    CHECK(d.attach(&base, 1, 0) == Status::Ready);
    constexpr size_t step = kTile + 1;
    uint8_t data[kMaxRows * step], sums[kMaxRows * kTile];
    const auto run = [&](size_t rows, bool alternate) {
        const size_t size = (rows - 1) * step + kTile;
        for (size_t i = 0; i <= size; ++i)
            data[i] = alternate && i % 2 ? 0x7f : 0x80;
        // Four (-128)*(-128) or four (-128)*127 terms, little endian.
        constexpr uint8_t high[] = {0, 0, 1, 0}, low[] = {0, 2, 255, 255};
        for (size_t i = 0; i < rows * kTile; i += 4)
            std::memcpy(sums + i, alternate ? low : high, 4);
        const auto s = d.begin(rows, {{data, size}, step}, {{data + 1, size}, step}, 1, 2);
        CHECK(s.status == Status::Pending);
        std::memset(data, 0, sizeof(data));
        const Returned answer{s.ticket, Outcome::Completed, base.descriptor,
                              rows, {{sums, rows * kTile}, kTile}};
        CHECK(d.dispatch(answer, 1) == Status::Verified);
    };
    run(kMaxRows, false);
    run(kMaxRows, true);
    run(1, false);
    run(kMaxRows, true);
}

void lifecycle() {
    Dispatcher d(6);
    Work w;
    CHECK(d.attach(&base, 7, 1) == Status::Ready);
    CHECK(d.begin(3, w.a.view(), w.b.view(), 1, 1).status == Status::TimedOut);
    Ticket first = w.start(d);
    CHECK(d.poll(1) == Status::Pending);
    CHECK(d.begin(3, w.a.view(), w.b.view(), 1, 10).status == Status::Busy);
    CHECK(d.cancel({7, 0}, 1) == Status::Stale);
    CHECK(d.dispatch(w.reply({7, first.sequence + 1}), 1) == Status::Stale);
    CHECK(d.dispatch(w.reply(first), 2) == Status::Verified);
    CHECK(d.dispatch(w.reply(first), 2) == Status::Stale);
    Ticket next = w.start(d, 3);
    auto late = w.reply(first);
    late.outcome = Outcome::Crashed;
    CHECK(d.dispatch(late, 3) == Status::Stale);
    CHECK(d.cancel(next, 3) == Status::Cancelled);
    CHECK(d.dispatch(w.reply(next), 3) == Status::Stale);
    next = w.start(d, 4, 5);
    CHECK(d.dispatch(w.reply(next), 5) == Status::TimedOut);
    CHECK(d.dispatch(w.reply(next), 6) == Status::Stale);
    next = w.start(d, 7, 8);
    CHECK(d.poll(9) == Status::TimedOut);
    CHECK(d.dispatch(w.reply(next), 9) == Status::Stale);
    auto crash = w.reply(w.start(d, 9));
    crash.outcome = Outcome::Crashed;
    CHECK(d.dispatch(crash, 9) == Status::Crashed);
    CHECK(d.poll(10) == Status::Unavailable);
    CHECK(d.attach(&base, 7, 10) == Status::Stale);
    CHECK(d.attach(&base, 8, 10) == Status::Ready);
    const Ticket old = w.start(d, 11, 20);
    CHECK(old.sequence == first.sequence);
    CHECK(d.dispatch(w.reply(first), 12) == Status::Stale);
    CHECK(d.dispatch(w.reply(old), 12) == Status::Verified);
    next = w.start(d, 13, 20);
    CHECK(d.dispatch(w.reply(next), 12) == Status::ClockError);
    CHECK(d.poll(14) == Status::Unavailable);

    Dispatcher restarted(8);
    CHECK(restarted.attach(&base, 8, 1) == Status::Stale);
    CHECK(restarted.attach(&base, 7, 1) == Status::Stale);
    CHECK(restarted.attach(&base, 9, 1) == Status::Ready);
    auto current = w.reply(w.start(restarted));
    CHECK(restarted.dispatch(w.reply(old), 1) == Status::Stale);
    current.outcome = Outcome::Unavailable;
    CHECK(restarted.dispatch(current, 1) == Status::Unavailable);
    CHECK(restarted.attach(&base, 10, 1) == Status::Ready);
    current = w.reply(w.start(restarted));
    restarted.disconnect();
    CHECK(restarted.dispatch(current, 1) == Status::Unavailable);
    Dispatcher exhausted(UINT64_MAX);
    CHECK(exhausted.attach(&base, 1, 1) == Status::Stale);
}
} // namespace

int main() {
    capabilities();
    shapes();
    numeric();
    mixedSequence();
    overlappingExtremes();
    lifecycle();
    std::puts("PASS host only: capabilities, shapes, 65536 signed pairs, 4096 byte corruptions, lifecycle");
}
