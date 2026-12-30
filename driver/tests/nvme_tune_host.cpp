// SPDX-License-Identifier: BSD-2-Clause-Patent
// Use the GaokunImages.h fixture from tests/check_rework.py, as for gaokun_nvme_probe_host.
// Time advances only on explicit delays. CQEs become visible only on cache-line sync.
#include <cassert>
#include <cstdio>
#include <cstring>
#define GK3_SHARED_APFS 1
#include "../board/gaokun3/native/GaokunNvme.h"

namespace GaokunNvme {
bool sharedMutable(uint64_t base, uint64_t lba, uint64_t count) {
    return lba == base + 16 && count <= 16;
}
}

namespace {
constexpr unsigned timeoutUs = 32 * 2 + (3000 - 32) * 1000;

struct Bus {
    uint32_t pages[13 * 1024]{};
    struct Event { unsigned due, sqid, status; bool pending; } events[16]{};
    unsigned us = 0, spins = 0, shortSleeps = 0, msSleeps = 0, wakeLag = 0;
    unsigned submissions = 0, acks = 0, tail = 0, head = 0, dataSyncs = 0;
    unsigned cqSyncs = 0;

    void schedule(unsigned index, unsigned due, uint16_t cid, unsigned error = 0, unsigned sqid = 1) {
        unsigned slot = index % 16;
        unsigned phase = ((index / 16) % 2) ^ 1U;
        pages[4096 + slot * 4 + 3] = ((phase ^ 1U) << 16) | cid;
        events[slot] = {due, sqid, (error << 17) | (phase << 16) | cid, true};
    }
    void spin() { ++spins; us += 2; }
    void pause() { ++msSleeps; us += 1000; assert(msSleeps <= 3000); }
    static unsigned sleepUs(Bus &bus, unsigned delay) {
        assert(delay && delay <= 1000);
        const unsigned elapsed = delay + bus.wakeLag;
        bus.wakeLag = 0;
        ++bus.shortSleeps;
        bus.us += elapsed;
        return elapsed;
    }
    void write(unsigned reg, unsigned value) {
        if (reg == 0x1008 || reg == 0x1000) {
            assert(acks == submissions);
            ++submissions;
            tail = value;
        } else {
            assert(reg == 0x100c && submissions == acks + 1);
            ++acks;
            head = value;
        }
    }
    void sync(uint32_t *p, unsigned bytes) {
        if (p == pages + 2048 || p == pages + 5120) {
            assert(acks == submissions);
            ++dataSyncs;
        }
        if (p < pages + 4096 || p >= pages + 4096 + 64) return;
        ++cqSyncs;
        const unsigned first = unsigned(p - pages - 4096) / 4;
        assert(bytes == 64 && p == pages + 4096 + (first & ~3U) * 4);
        for (unsigned i = first; i < first + 4; ++i) {
            auto &e = events[i];
            if (!e.pending || us < e.due) continue;
            pages[4096 + i * 4 + 2] = e.sqid << 16;
            pages[4096 + i * 4 + 3] = e.status;
            e.pending = false;
        }
    }
};

struct Fixture {
    Bus b;
    GaokunNvme::Report r{};
    GaokunNvme::Queue<Bus> q{b, r, b.pages, Bus::sleepUs};
    Fixture() {
        r.writeEnable = r.fast = r.rwRequested = r.protective = r.headerOk = r.arrayOk = true;
        r.rwMatches = r.writeSlot = r.nsid = 1;
        r.sector = 512;
        r.writeStart = 2048;
        r.writeBlocks = GaokunNvme::kSharedImageSectors;
        r.blocks = r.writeStart + r.writeBlocks + 64;
        for (unsigned i = 0; i < 13; ++i) r.dma[i] = 0x90000000ULL + i * 8192;
    }
};

void timing() {
    struct Case { unsigned due, observed, spins, shortSleeps, msSleeps; };
    const Case cases[] = {
        {0, 0, 0, 0, 0}, {64, 64, 32, 0, 0}, {65, 189, 32, 1, 0},
        {189, 189, 32, 1, 0}, {190, 1064, 32, 2, 0}, {1065, 2064, 32, 2, 1},
        {timeoutUs, timeoutUs, 32, 2, 2967}
    };
    for (auto c : cases) {
        Fixture f;
        f.b.schedule(0, c.due, 1);
        assert(!f.q.read(0, 8));
        assert(f.b.us == c.observed && f.b.spins == c.spins);
        assert(f.b.shortSleeps == c.shortSleeps && f.b.msSleeps == c.msSleeps);
        assert(f.b.dataSyncs == 2 && f.b.acks == 1 && f.r.ioSeq == 1 && f.r.reads == 1);
    }
    Fixture probe;
    probe.q.sleepUs = nullptr;
    probe.b.schedule(0, 65, 1);
    assert(!probe.q.read(0) && probe.b.us == 1064 && probe.b.msSleeps == 1);
    Fixture admin;
    assert(!strcmp(admin.q.submit(false, 3, 9, 0, 7, 0), "queue-timeout"));
    assert(!admin.b.spins && !admin.b.shortSleeps && admin.b.msSleeps == 3000);
}

void writeThenFlush() {
    Fixture f;
    uint8_t data[8192] = {0x5a};
    const auto lba = f.r.writeStart + 16;
    f.r.writeEnable = false;
    assert(!strcmp(f.q.flush(), "read-only") && !strcmp(f.q.write(lba, 16, data), "read-only"));
    f.r.writeEnable = true;
    assert(!strcmp(f.q.write(lba - 1, 16, data), "read-only"));
    assert(!strcmp(f.q.write(f.r.writeStart + f.r.writeBlocks, 1, data), "read-only"));
    assert(!f.b.submissions && !f.b.dataSyncs);
    f.b.schedule(0, 65, 1);
    assert(!f.q.write(lba, 16, data) && f.b.us == 189 && f.b.dataSyncs == 1);
    const auto *sq = f.b.pages + 3072;
    assert(sq[0] == 0x10001 && sq[6] == f.r.dma[5] && sq[8] == f.r.dma[6]);
    assert(!memcmp(f.b.pages + 5120, data, sizeof(data)));
    f.b.schedule(1, f.b.us + timeoutUs, 2);
    assert(!f.q.flush() && f.b.us == 189 + timeoutUs);
    assert(f.b.spins == 64 && f.b.shortSleeps == 3 && f.b.msSleeps == 2967);
    assert(sq[16] == 0x20000 && sq[17] == f.r.nsid);
    for (unsigned i = 18; i < 32; ++i) assert(!sq[i]);
    assert(f.b.submissions == 2 && f.b.acks == 2 && f.b.head == 2);
    assert(f.r.writes == 1 && f.r.flushes == 1 && f.r.ioSeq == 2);
}

void overload() {
    // A late first wake consumes some or all of the original 1 ms pause.
    Fixture f;
    for (unsigned i = 0; i < 512; ++i) {
        const unsigned start = f.b.us, sleeps = f.b.shortSleeps;
        f.b.wakeLag = i % 2 ? 675 : 1100;
        f.b.schedule(i, start + 900, uint16_t(i + 1));
        assert(!f.q.flush());
        assert(f.b.us - start == (i % 2 ? 1064U : 1289U));
        assert(f.b.shortSleeps - sleeps == (i % 2 ? 2U : 1U));
        assert(f.b.head == (i + 1) % 16 && f.b.head == f.b.tail);
    }
    assert(f.r.flushes == 512 && f.b.acks == 512 && f.r.ioSeq == 512);
    assert(f.b.spins == 512 * 32 && !f.b.msSleeps);
    // One microsecond left versus no remainder. Never arm a zero-length timer.
    for (unsigned lag = 874; lag <= 875; ++lag) {
        Fixture edge;
        edge.b.wakeLag = lag;
        edge.b.schedule(0, 1064, 1);
        assert(!edge.q.flush() && edge.b.us == 1064 && !edge.b.msSleeps);
        assert(edge.b.shortSleeps == (lag == 874 ? 2U : 1U));
    }
    Fixture late;
    late.b.wakeLag = 675;
    late.b.schedule(0, timeoutUs + 1, 1);
    assert(!strcmp(late.q.flush(), "flush-timeout"));
    assert(late.b.us == timeoutUs && !late.b.acks && !late.r.flushes);
}

void errors() {
    uint8_t data[512]{};
    for (unsigned op = 0; op < 3; ++op) {
        Fixture f;
        f.b.schedule(0, timeoutUs + 1, 1);
        const char *err = op == 0 ? f.q.flush() : op == 1 ? f.q.write(f.r.writeStart + 16, 1, data) : f.q.read(0);
        assert(!strcmp(err, op == 0 ? "flush-timeout" : op == 1 ? "write-timeout" : "read-timeout"));
        assert(f.b.us == timeoutUs && f.b.spins == 32 && f.b.submissions == 1 && !f.b.acks);
        assert(!f.r.ioSeq && !f.r.flushes && !f.r.writes && !f.r.reads);
    }
    Fixture failed;
    failed.b.schedule(0, timeoutUs, 1, 1);
    assert(!strcmp(failed.q.flush(), "flush-error") && failed.b.acks == 1);
    assert(!failed.r.flushes && !failed.r.ioSeq);
    Fixture mismatch;
    mismatch.b.schedule(0, 65, 1, 0, 2);
    assert(!strcmp(mismatch.q.read(0), "bad-cqe") && !mismatch.b.acks && mismatch.b.dataSyncs == 1);
    Fixture wrongCid;
    wrongCid.b.schedule(0, timeoutUs, 2);
    assert(!strcmp(wrongCid.q.flush(), "bad-cqe") && !wrongCid.b.acks && !wrongCid.r.flushes);
}

void readBurst() {
    // A slow first completion followed by already-ready 32 KiB batches.
    // Cross the CID wrap and two phase changes on the same queue.
    struct Case { unsigned lag, due, observed, shortSleeps, msSleeps; };
    const Case cases[] = {
        {0, 65, 189, 1, 0}, {874, 1064, 1064, 2, 0},
        {875, 1064, 1064, 1, 0}, {875, 1065, 2064, 1, 1}
    };
    for (auto c : cases) {
        Fixture f;
        f.r.ioSeq = 65534;
        f.b.wakeLag = c.lag;
        for (unsigned i = 0; i < 8; ++i) {
            const unsigned first = 65534 + 4 * i;
            for (unsigned j = 0; j < 4; ++j)
                f.b.schedule(first + j, i ? f.b.us : c.due, uint16_t(first + j + 1));
            assert(!f.q.batchRead(64 * i, 64));
            assert(f.b.us == c.observed && f.b.spins == 32);
            assert(f.b.shortSleeps == c.shortSleeps && f.b.msSleeps == c.msSleeps);
            assert(f.r.ioSeq == first + 4 && f.r.reads == 4 * (i + 1));
            assert(f.b.head == (f.r.ioSeq & 15U) && f.b.tail == f.b.head);
            assert(f.b.acks == i + 1 && f.b.submissions == f.b.acks && f.b.dataSyncs == 2 * f.b.acks);
            // At most one initial CQ poll per entry and one retry per wait.
            assert(f.b.cqSyncs <= f.r.reads + f.b.spins + f.b.shortSleeps + f.b.msSleeps);
        }
    }
}

void lateWakeReads() {
    // Sweep every early wake with time left in the first millisecond.
    // The last entry crosses the 32-bit sequence wrap onto a new CQ line.
    for (unsigned lag = 0; lag < 875; ++lag) {
        for (unsigned late = 0; late <= 1; ++late) {
            Fixture f;
            const unsigned wake = 64 + 125 + lag;
            f.b.wakeLag = lag;
            f.r.ioSeq = UINT32_MAX - 2;
            for (unsigned j = 0; j < 4; ++j) {
                const uint32_t index = f.r.ioSeq + j;
                f.b.schedule(index, j == 3 ? wake + late : 0, uint16_t(index + 1));
            }
            assert(!f.q.batchRead(0, 64));
            assert(f.b.us == (late ? 1064U : wake));
            assert(f.r.ioSeq == 1 && f.r.reads == 4 && f.b.head == 1 && f.b.tail == 1);
            // The simulated CQ supplies its own CIDs. Also check the posted commands.
            const auto *sq = f.b.pages + 3072;
            assert(sq[15 * 16] == 2U && sq[0] == 0x10002U);

            // An immediately ready small read must not inherit a timer.
            f.b.schedule(1, f.b.us, 2);
            assert(!f.q.read(64, 8) && f.r.ioSeq == 2 && f.r.reads == 5);
            assert(sq[16] == 0x20002U && f.b.head == 2 && f.b.tail == 2);
            assert(f.b.spins == 32 && f.b.shortSleeps == 1 + late && !f.b.msSleeps);
            assert(f.b.cqSyncs <= f.r.reads + f.b.spins + f.b.shortSleeps);
            assert(f.b.acks == 2 && f.b.submissions == 2 && f.b.dataSyncs == 4);
        }
    }
}

void batchDeadline() {
    // An incomplete batch must not publish the three ready entries or their data.
    for (unsigned late = 0; late <= 1; ++late) {
        Fixture f;
        for (unsigned j = 0; j < 4; ++j)
            f.b.schedule(j, j == 3 ? timeoutUs + late : 0, uint16_t(j + 1));
        const char *err = f.q.batchRead(0, 64);
        assert(f.b.us == timeoutUs && f.b.spins == 32 && f.b.shortSleeps == 2 && f.b.msSleeps == 2967);
        assert(f.b.submissions == 1 && f.b.tail == 4);
        if (late) {
            assert(err && !strcmp(err, "read-timeout"));
            assert(!f.r.ioSeq && !f.r.reads && !f.b.acks && f.b.dataSyncs == 1);
        } else {
            assert(!err && f.r.ioSeq == 4 && f.r.reads == 4);
            assert(f.b.acks == 1 && f.b.head == 4 && f.b.dataSyncs == 2);
        }
    }
}

void batches() {
    // Wrap both the SQ/CQ slots and the 16-bit CID. Completions can be out of order.
    Fixture f;
    f.r.ioSeq = 65534;
    f.b.schedule(65534, 100, 1);
    f.b.schedule(65535, 100, 0);
    f.b.schedule(65536, 100, 65535);
    f.b.schedule(65537, 100, 2);
    assert(!f.q.batchRead(0, 64) && f.r.reads == 4 && f.r.ioSeq == 65538);
    assert(f.b.us == 189 && f.b.acks == 1 && f.b.head == 2 && f.b.tail == 2 && f.b.dataSyncs == 2);
    for (unsigned fault = 0; fault < 3; ++fault) {
        Fixture bad;
        bad.b.schedule(0, 0, 1);
        if (fault == 0) bad.b.schedule(1, 65, 1);
        if (fault == 1) bad.b.schedule(1, 65, 2, 1);
        const char *err = bad.q.batchRead(0, 32);
        assert(!strcmp(err, fault == 0 ? "bad-cqe" : fault == 1 ? "read-error" : "read-timeout"));
        assert(!bad.r.ioSeq && !bad.r.reads && !bad.b.acks && bad.b.dataSyncs == 1);
        assert(bad.b.us == (fault == 2 ? timeoutUs : 189));
    }
}
} // namespace

int main() {
    timing();
    writeThenFlush();
    overload();
    errors();
    readBurst();
    lateWakeReads();
    batchDeadline();
    batches();
    std::puts("nvme_tune_host: PASS");
}
