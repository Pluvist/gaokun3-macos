// SPDX-License-Identifier: GPL-2.0-only
// Synthetic transfers through the real C tracker and C++ wire and range code.
#include "GaokunPenMaster.h"
#include "GaokunGeniFrame.h"
#include "GaokunPenPipeline.h"
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

gkpen::spi20::Read replayFifo(gkpen::spi20::Peer &, uint64_t,
                              const uint8_t (&)[gkpen::spi20::wireBytes],
                              uint8_t (&)[gkpen::spi20::wireBytes], uint64_t &, bool);

extern "C" {
void *begin();
void threshold(int16_t);
int reference(const uint16_t *, size_t);
bool unchanged(int, const GkContact *);
bool touched(unsigned, unsigned);
}

namespace {
using namespace gkpen;
using Result = PenRange::Result;
using namespace gaokun::geni_frame;
constexpr unsigned suffix = 2 + 60 * 40;
static_assert(checkedBytes == 2 * (suffix + 128));
static_assert(PenWire::frameBytes == 339);
static uint16_t wire[wireBytes / 2];
static uint8_t slave[PenWire::frameBytes];
static GkContact points[10];
static GkHxMaster snapshot{};
static void *solver;
static unsigned scans, comparisons, contacts;

void put(unsigned off, uint16_t v) {
    slave[off] = uint8_t(v);
    slave[off + 1] = uint8_t(v >> 8);
}

PenWire pen(uint16_t row, uint16_t col, uint16_t center = 200) {
    memset(slave, 0, sizeof slave);
    put(3, 0xa55a);
    put(7, row);
    put(9, col);
    put(91, center);
    // TX2 always points to the same unrelated site.
    put(173, 13);
    put(175, 42);
    put(5, uint16_t(0u - row - col - center - 13 - 42));
    return PenWire::parse(slave, sizeof slave);
}

void blank() {
    memset(wire, 0, sizeof wire);
    wire[0] = 0xa55a;
    for (unsigned i = 2; i < suffix; ++i) wire[i] = 0x8000;
    wire[suffix + 54] = wire[suffix + 55] = 0xffff;
}

void seal() {
    unsigned sum = 0;
    for (unsigned i = 2; i < checkedBytes / 2; ++i) sum += wire[i];
    wire[1] = uint16_t(0u - sum);
}

void unknown(MasterEvidence m) {
    assert(!m.seq && !m.us && !m.noise && !m.touched);
}

int scan(uint64_t us, uint32_t seq, size_t size = sizeof wire) {
    const int expected = reference(wire, size);
    const int rc = gk_hx_decode_master(solver, wire, size, points, us, seq, &snapshot);
    assert(rc == expected && unchanged(rc, points));
    ++scans;
    if (rc > 0) contacts += unsigned(rc);
    if (rc < 0 || !seq) {
        unknown(masterEvidence(snapshot, pen(9, 17)));
        return rc;
    }
    assert(snapshot.us == us && snapshot.seq == seq && snapshot.noise == wire[suffix + 24]);
    for (unsigned r = 0; r < 40; ++r)
        for (unsigned c = 0; c < 60; ++c) {
            const auto m = masterEvidence(snapshot, pen(r, c));
            if (!r && !c) unknown(m);
            else {
                assert(m.seq == seq && m.us == us && m.noise == wire[suffix + 24]);
                assert(m.touched == touched(r, c));
                ++comparisons;
            }
        }
    return rc;
}

void geometry() {
    solver = begin();
    blank();
    wire[suffix + 9] = 0xffff;
    wire[suffix + 14] = wire[suffix + 16] = 0xffff;
    wire[suffix + 24] = 2999;
    seal();
    assert(scan(1000, 1) == 0);
    // A raw excursion with no firmware finger is suppressed by preprocessing.
    wire[2 + 9 * 60 + 17] += 2000;
    seal();
    assert(scan(2000, 2) == 0 && !masterEvidence(snapshot, pen(9, 17)).touched);
    blank();
    wire[suffix + 54] = 42;
    wire[suffix + 55] = 13;
    for (unsigned r = 13; r < 15; ++r)
        for (unsigned c = 42; c < 44; ++c) wire[2 + r * 60 + c] += 1200;
    seal();
    assert(scan(3000, 3) == 0);  // first touch hidden by debounce
    assert(masterEvidence(snapshot, pen(13, 42)).touched);
    assert(!masterEvidence(snapshot, pen(13, 41)).touched);
    wire[suffix + 9] = 1;
    seal();
    assert(scan(4000, 4) > 0);
    const auto saved = snapshot;
    solver = begin();
    blank();
    seal();
    assert(scan(5000, 5) == 0);
    assert(masterEvidence(saved, pen(13, 42)).touched);
    assert(!masterEvidence(snapshot, pen(13, 42)).touched);
    // A changed live threshold, exactly equal then just above the signal.
    threshold(1200);
    wire[suffix + 54] = 42;
    wire[2 + 13 * 60 + 42] += 1200;
    wire[2 + 39 * 60 + 59] += 1200;
    seal();
    assert(scan(6000, 6) >= 0 && masterEvidence(snapshot, pen(13, 42)).touched);
    threshold(1201);
    ++wire[suffix + 9];
    seal();
    assert(scan(7000, 7) >= 0 && !masterEvidence(snapshot, pen(13, 42)).touched);
    assert(masterEvidence(snapshot, pen(39, 59)).touched); // edge boost
    unknown(masterEvidence(snapshot, pen(40, 0)));
    unknown(masterEvidence(snapshot, pen(1, 60)));
    unknown(masterEvidence(snapshot, pen(0x100, 1)));
    unknown(masterEvidence(snapshot, pen(2, 0xff)));
    unknown(masterEvidence(snapshot, pen(0xff, 0xff)));
    unknown(masterEvidence(snapshot, {}));
    pen(39, 59);
    slave[90] ^= 1;
    unknown(masterEvidence(snapshot, PenWire::parse(slave, sizeof slave)));
}

void integrity() {
    solver = begin();
    blank();
    wire[suffix + 24] = 0xfedc;
    seal();
    assert(scan(100, 1) == 0);
    uint64_t hash, same;
    assert(!gk_hx_frame_hash(wire, sizeof wire, &hash));
    wire[checkedBytes / 2] = 0xbeef;
    assert(!gk_hx_frame_hash(wire, sizeof wire, &same) && same == hash);
    assert(scan(101, 0) == 0); // duplicate lacking a new sequence
    auto *bytes = reinterpret_cast<uint8_t *>(wire);
    memmove(bytes + 3, bytes, checkedBytes);
    memset(bytes, 0, 3);
    assert(scan(102, 2) == -1 && alignRecord(bytes, sizeof wire));
    assert(scan(103, 2) == 0 && snapshot.noise == 0xfedc);
    assert(scan(104, 3, 5063) == -1 && scan(104, 3, SIZE_MAX) == -1);
    assert(scan(104, 3, checkedBytes) == -1);
    assert(scan(105, 3) == 0);
    for (unsigned i = 0; i < checkedBytes; ++i)
        for (unsigned bit = 1; bit < 256; bit <<= 1) {
            bytes[i] ^= uint8_t(bit);
            snapshot.seq = 3;
            assert(gk_hx_decode_master(solver, wire, sizeof wire, points, 106, 4, &snapshot)
                   == (i < 2 ? -1 : -2));
            assert(!snapshot.seq);
            bytes[i] ^= uint8_t(bit);
        }
    assert(scan(107, 4) == 0);
    wire[suffix + 6] = 1;
    seal();
    assert(!gk_hx_frame_hash(wire, sizeof wire, nullptr) && scan(108, 5) == -3);
    memset(wire + 1, 0, sizeof wire - 2);
    assert(scan(109, 5) == -2);
    assert(gk_hx_decode_master(solver, nullptr, sizeof wire, points, 110, 6, &snapshot) == -1);
}

void admission() {
    solver = begin();
    PenRange range;
    auto check = [&](uint64_t t, Result expected, unsigned peak = 200) {
        const auto w = pen(13, 42, peak);
        assert(range.observe(t, w, masterEvidence(snapshot, w)) == expected);
    };
    blank();
    wire[suffix + 24] = 3000;
    seal();
    assert(scan(1000, UINT32_MAX - 1) == 0);
    check(1001, Result::Noise);
    wire[suffix + 24] = 2999;
    seal();
    assert(scan(2000, UINT32_MAX) == 0);
    check(2001, Result::Wait);
    check(2100, Result::Wait);
    check(2200, Result::Wait);
    ++wire[suffix + 9];
    seal();
    assert(scan(3000, 1) == 0);
    check(3001, Result::Wait);
    ++wire[suffix + 9];
    seal();
    assert(scan(4000, 2) == 0);
    check(4001, Result::Candidate);
    check(4002, Result::NoSignal, 199);
    wire[suffix + 55] = 13;
    wire[2 + 13 * 60 + 42] += 1200;
    seal();
    assert(scan(5000, 3) == 0);
    check(5001, Result::Touch);
    check(55000, Result::Unverified);
    range.reset();
    check(4999, Result::Unverified);
}

void sweep() {
    solver = begin();
    blank();
    seal();
    assert(scan(10000, 1) == 0);
    // Continuous diagonals with lifts, row changes, edges and palm-sized blobs.
    for (unsigned i = 0; i < 160; ++i) {
        blank();
        wire[suffix + 9] = uint16_t(i);
        wire[suffix + 24] = uint16_t(i * 577);
        if (i % 40 < 36) {
            const unsigned side = i % 40 >= 32 ? 8 : 2;
            const unsigned r = ((i % 40) + i / 40) % (41 - side);
            const unsigned c = (i + 15) % (61 - side);
            wire[suffix + 54] = uint16_t(c);
            wire[suffix + 55] = uint16_t(r);
            for (unsigned y = 0; y < side; ++y)
                for (unsigned x = 0; x < side; ++x)
                    wire[2 + (r + y) * 60 + c + x] += uint16_t(1400 - 50 * (x + y));
        }
        seal();
        assert(scan(20000 + i * 8333, i + 2) >= 0);
    }
}

// Independent oracle. With the pinned default firmware-finger gate closed,
// even a large raw excursion must give a clear processed cell. No oracle.c
// calls here apart from resetting the solver. Reuse one snapshot throughout.
void adversarial() {
    solver = begin();
    GkHxMaster m{};
    uint32_t seed = 0x83121aU;
    auto next = [&] {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        return seed;
    };
    unsigned rawFalse = 0, noiseRejected = 0, tornRejected = 0, resetRejected = 0;
    for (unsigned i = 0; i < 512; ++i) {
        blank();
        const unsigned r = i % 8 ? next() % 40 : 39;
        const unsigned c = i % 8 ? 1 + next() % 59 : 59;
        const unsigned site = 2 + r * 60 + c;
        wire[site] += uint16_t(1000 + next() % 4000);
        wire[suffix + 9] = uint16_t(next());
        wire[suffix + 14] = uint16_t(next());
        wire[suffix + 16] = uint16_t(next());
        wire[suffix + 24] = uint16_t(2999 + (i & 1));
        // High bytes are irrelevant to the master's firmware finger test.
        wire[suffix + 54] = uint16_t(next() | 255u);
        wire[suffix + 55] = uint16_t(next() | 255u);
        seal();
        const auto w = pen(r, c);
        const uint64_t us = (1ULL << 40) + i * 60000ULL;
        const uint32_t seq = 0x80000000u + i;
        assert(gk_hx_decode_master(solver, wire, sizeof wire, points, us, seq, &m) == 0);
        const auto ev = masterEvidence(m, w);
        assert(ev.us == us && ev.seq == seq && ev.noise == 2999 + (i & 1));
        assert(!ev.touched);
        PenRange actual, wrong;
        const Result wanted = (i & 1) ? Result::Noise : Result::Wait;
        assert(actual.observe(us + 49999, w, ev) == wanted);
        assert(actual.observe(us + 50000, w, ev) == Result::Unverified);
        if (i & 1) ++noiseRejected;
        else {
            auto raw = ev;
            raw.touched = int(wire[site]) - 0x8000 >= 280; // deliberately wrong
            assert(wrong.observe(us + 49999, w, raw) == Result::Touch);
            ++rawFalse;
        }

        // A sealed reset passes the transport checksum. A torn word fails it.
        if (i % 4 == 0) {
            wire[suffix + 6] = uint16_t(1u | next());
            seal();
            assert(!gk_hx_frame_hash(wire, sizeof wire, nullptr));
            assert(gk_hx_decode_master(solver, wire, sizeof wire, points, us + 1, seq + 1, &m) == -3);
            ++resetRejected;
        } else {
            const unsigned word = 1 + next() % (checkedBytes / 2 - 1);
            wire[word] ^= uint16_t(1u << (next() % 16));
            assert(gk_hx_frame_hash(wire, sizeof wire, nullptr) == -2);
            assert(gk_hx_decode_master(solver, wire, sizeof wire, points, us + 1, seq + 1, &m) == -2);
            ++tornRejected;
        }
        unknown(masterEvidence(m, w));
    }
    printf("PASS seed 0x83121a: raw false touch %u, adapter false touch 0, noise %u, "
           "torn %u, reset %u, 512 freshness boundaries\n",
           rawFalse, noiseRejected, tornRejected, resetRejected);
}

// Synthetic owner supplies independently verified panel, proximity and contact.
// No IF0 slot or sensor peak establishes any of them.
void chain(bool keepLease) {
    spi20::Peer peer{7, 0x83121a00, 12000000, 20, 0, 0, true, true};
    constexpr PenSetup cfg{PenPitch::Csot, Hpp3Mode::Raw12, 20000, 15000, true};
    constexpr uint8_t descriptor[]{6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
    // Cell centres at row 15 and columns 26..28. CSOT pitch 126/128 for
    // the first ten columns, then 129/128. Reverse both axes to landscape.
    constexpr uint8_t reports[][8] = {
        {1,2, 0x0c,0x8f, 0xcc,0x9c, 0,0},       // verified hover
        {1,2, 0x0c,0x8f, 0xcc,0x9c, 0,0},       // positive IF0, unverified contact
        {1,3, 0x0c,0x8f, 0xcc,0x9c, 0xff,0x0f},
        {1,3, 0xbf,0x8a, 0xcc,0x9c, 0xff,0x0f},
        {1,2, 0xbf,0x8a, 0xcc,0x9c, 0,0},       // IF0 timeout, XY still fresh
        {1,3, 0x73,0x86, 0xcc,0x9c, 32,0},      // 64*64/127, no old smoothing
        {1,0, 0x73,0x86, 0xcc,0x9c, 0,0},       // torn master, sink rejects lift
        {1,0, 0x73,0x86, 0xcc,0x9c, 0,0},       // retry at last delivered XY
        {1,3, 0x0c,0x8f, 0xcc,0x9c, 0xff,0x0f}, // acquisition lost inside successful send
        {1,0, 0x0c,0x8f, 0xcc,0x9c, 0,0},
        {1,2, 0xbf,0x8a, 0xcc,0x9c, 0,0},       // new epoch, same clock, no inherited force
        {1,3, 0xbf,0x8a, 0xcc,0x9c, 0xff,0x0f},
        {1,0, 0xbf,0x8a, 0xcc,0x9c, 0,0},       // loss at unpin discards column 28
    };
    unsigned attempts = 0;
    auto sink = [&](const uint8_t *bytes, unsigned n) {
        assert(n == 8 && attempts < sizeof reports / sizeof reports[0]);
        assert(!memcmp(bytes, reports[attempts], n));
        ++attempts;
        if (attempts == 9 && !keepLease) peer.acquired = false; // no pipeline reentry
        return attempts != 7;
    };
    PenPipeline<decltype(sink)> pipe(sink);
    const auto &id = peer.generation;
    assert(pipe.begin(peer, 0, cfg, descriptor, sizeof descriptor));
    auto force = [&](uint64_t us, uint16_t raw) {
        const uint8_t packet[16]{0x55,7,13,255,255,9,0,17,0,uint8_t(raw),uint8_t(raw>>8),3,2,1};
        assert(pipe.pressure({id, us, us}, peer, packet, sizeof packet));
    };
    solver = begin();
    GkHxMaster master{};
    unsigned seq = 0;
    uint8_t saved[spi20::wireBytes]{};
    spi20::Read stale{};
    PenObservation old{};
    uint64_t dispatch = 0;
    enum Contact { Hover, Unverified, Down };
    enum Sensor { Clear, Finger, Torn, Retain, Revoke };
    auto frame = [&](uint64_t us, unsigned col, Contact contact, Sensor sensor = Clear) {
        blank();
        wire[suffix + 9] = uint16_t(++seq);
        if (sensor == Finger) {
            wire[suffix + 54] = uint16_t(col);
            wire[suffix + 55] = 15;
            wire[2 + 15 * 60 + col] += 1200;
        }
        seal();
        if (sensor == Torn) wire[2] ^= 1;
        const int rc = gk_hx_decode_master(solver, wire, sizeof wire, points, us - 1, seq, &master);
        assert(rc == (sensor == Torn ? -2 : 0));
        pen(15, col, 4000);
        uint8_t scratch[spi20::wireBytes]{};
        auto &rx = sensor == Retain ? saved : scratch;
        uint64_t now = 0;
        const auto read = replayFifo(peer, us, slave, rx, now, sensor == Revoke);
        if (sensor == Revoke) return pipe.frame(id, peer, read, {}, now);
        const auto proof = masterEvidence(master, PenWire::parse(read.wire, sizeof rx));
        if (sensor == Torn) unknown(proof);
        else assert(proof.seq == seq && proof.us == us - 1 && proof.touched == (sensor == Finger));
        const PenObservation sample{id, us, proof, true, true, contact != Unverified, contact != Hover};
        if (sensor == Retain) { stale = read; old = sample; dispatch = now; }
        return pipe.frame(id, peer, read, sample, now);
    };
    assert(frame(1000, 26, Hover) && frame(2000, 26, Hover) && !attempts);
    // Even before the tracker reports a finger, its processed cell vetoes entry.
    assert(frame(3000, 26, Hover, Finger) && !attempts);
    assert(frame(4000, 26, Hover) && frame(5000, 26, Hover) && !attempts);
    assert(frame(6000, 26, Hover) && attempts == 1 && !pipe.writer());
    force(6500, 4095);
    assert(attempts == 1 && !pipe.writer());
    assert(frame(7000, 26, Unverified) && attempts == 2 && !pipe.writer());
    assert(frame(8000, 26, Down) && frame(9000, 27, Down) && attempts == 4);
    assert(pipe.writer() && pipe.writer()->tipUs == 6500);
    assert(pipe.service(id, peer, 21500) && attempts == 4 && pipe.writer());
    assert(pipe.service(id, peer, 21501) && attempts == 5 && !pipe.writer());
    force(21600, 64);
    assert(frame(22000, 28, Down) && attempts == 6 && pipe.writer());
    assert(!frame(23000, 27, Down, Torn) && attempts == 7);
    assert(!pipe.active() && !pipe.writer() && pipe.releasePending());
    assert(!memcmp(pipe.lastReport().bytes, reports[5], 8));
    assert(!pipe.service(id, peer, 24000) && attempts == 8 && !pipe.releasePending());
    assert(!pipe.service(id, peer, 25000) && attempts == 8);
    auto reopen = [&] {
        ++peer.generation;
        peer.acquired = true;
        master = {};
        solver = begin();
        seq = 0;
        assert(pipe.begin(peer, 0, cfg, descriptor, sizeof descriptor));
        assert(frame(1000, 26, Hover) && frame(2000, 26, Hover));
    };
    reopen();
    force(2700, 4095);
    assert(frame(3000, 26, Down, Retain) && attempts == 9);
    // The sink accepted DOWN. Revalidate immediately before any palm decision.
    assert(!pipe.service(id, peer, dispatch) && attempts == 10);
    assert(!pipe.active() && !pipe.writer() && !pipe.releasePending());
    reopen();
    // The stale read is still checksum-valid and fits the new capture window.
    // Reject both the old callback and a late delivery under the new owner.
    assert(stale.generation != id && stale.wire == saved && old.master.seq == 3);
    assert(!pipe.frame(stale.generation, peer, stale, old, dispatch));
    assert(!pipe.frame(id, peer, stale, old, dispatch));
    assert(pipe.active() && !pipe.writer() && attempts == 10);
    assert(frame(stale.irqUs, 27, Down) && attempts == 11 && !pipe.writer());
    force(3700, 4095);
    assert(frame(4000, 27, Down) && attempts == 12 && pipe.writer());
    assert(!frame(5000, 28, Down, Revoke) && attempts == 13);
    assert(!pipe.active() && !pipe.writer() && !pipe.releasePending());
    puts("PASS GENI FIFO + HX master + IF0: touch veto, hover, stroke, dropout, torn master, "
         "lift retry, acquisition loss at send and unpin, stale epoch");
}
} // namespace

int main(int argc, char **argv) {
    geometry();
    integrity();
    admission();
    sweep();
    adversarial();
    chain(argc == 2 && !strcmp(argv[1], "--keep-lease"));
    printf("PASS baseline/candidate equal %u scans, %u contacts, %u cell checks, "
           "%u bit flips rejected, snapshot %zu bytes, PenRange admission OK\n",
           scans, contacts, comparisons, unsigned(checkedBytes * 8), sizeof snapshot);
}
