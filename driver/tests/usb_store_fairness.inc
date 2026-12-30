// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included by usb_store_pressure_host.cpp. Replenish independent read streams
// from completions. A timer pause is a scheduling opportunity, not HID latency.
namespace fairness {
using UInt64 = uint64_t;
using IODirection = int;
struct IOStorageAttributes {};
constexpr int kIODirectionIn = 1, kIODirectionOut = 2;
constexpr int kIOReturnBadArgument = 3, kIOReturnNoMemory = 4, kIOReturnNotReady = 5;
unsigned allocated;
void *IOMalloc(size_t n) { ++allocated; return std::malloc(n); }
void IOFree(void *p, size_t) { assert(allocated && !locked); --allocated; std::free(p); }
constexpr unsigned streams = 8, blocks = 256, bytes = blocks * 512;
struct IOMemoryDescriptor {
    unsigned refs, copied;
    void retain() { assert(!refs && !locked); ++refs; copied = 0; }
    void release() { assert(refs == 1 && !locked); --refs; }
    unsigned getLength() const { return bytes; }
    IODirection getDirection() const { return kIODirectionIn; }
    unsigned writeBytes(uint64_t off, const void *p, unsigned n) {
        assert(!locked && refs && off == copied && n == 32768 && n <= bytes - copied);
        auto *src = static_cast<const uint8_t *>(p);
        assert(src[0] == 0x5a && src[n - 1] == 0x5a);
        copied += n;
        return n;
    }
    unsigned readBytes(uint64_t, void *, unsigned) { assert(false); return 0; }
};
struct Device {
#include "worker.inc"
#include "entry.inc"
    const GaokunNvme::Report &reportSnapshot() const { return report; }
};
struct Load {
    Device dev{};
    IOMemoryDescriptor buffers[streams]{};
    unsigned completed = 0, rounds;
    bool fail;
    void submit(unsigned i) {
        IOStorageCompletion done{this, &buffers[i], [](void *target, void *p, int st, uint64_t n) {
            auto &load = *static_cast<Load *>(target);
            const unsigned stream = load.completed++ % streams;
            auto &buf = load.buffers[stream];
            assert(!locked && p == &buf && !buf.refs && buf.copied == n);
            assert(st == (load.fail ? kIOReturnIOError : kIOReturnSuccess));
            assert(n == (load.fail ? 0U : bytes));
            if (load.completed <= (load.rounds - 1) * streams) load.submit(stream);
            if (load.completed == load.rounds * streams) load.dev.online = false;
        }};
        assert(dev.doAsyncReadWrite(&buffers[i], kVgptDataLba + i * blocks, blocks, nullptr, &done)
               == kIOReturnSuccess);
    }
};

bool exercise(Fault fault, unsigned cost, bool reject = false, unsigned lag = 0) {
    reset(fault);
    sim.cost = cost;
    pace::enabled = true;
    pace::reject = reject;
    pace::lag = lag;
    pace::resumed = pace::maxBusy = pace::pauses = 0;
    Load load{};
    load.fail = fault != Fault::None;
    load.rounds = load.fail ? 1 : 32;
    load.dev.sector = report.sector;
    load.dev.capacity = report.blocks;
    load.dev.online = true;
    for (unsigned i = 0; i < streams; ++i) load.submit(i);
    uint32_t requests = 0;
    uint64_t read = 0, written = 0;
    const char *err = load.dev.serve(q, requests, read, written);
    pace::sample();
    assert(!allocated && !locked && !load.dev.head && !load.dev.tail && !load.dev.online);
    assert(requests == streams * load.rounds && requests == load.completed && !written);
    assert(bool(err) == load.fail && m.xhci.failed == load.fail);
    if (load.fail) {
        assert(!read && sim.cbws == 1 && sim.data == 1 && !sim.csws);
        assert(clockUs >= cost + 5000000ULL && clockUs < cost + 5000000ULL + 1000 + lag);
    } else {
        assert(read == uint64_t(requests) * bytes && report.ioSeq == requests * 4);
        assert(sim.cbws == report.ioSeq && sim.data == sim.cbws && sim.csws == sim.cbws);
    }
    const bool bounded = pace::pauses && pace::maxBusy <= 2500 + 100;
    printf("async %s: reads=%u bytes=%llu pauses=%u max poll gap=%llu us elapsed=%llu us\n",
           fault == Fault::Missing ? "refill" : fault == Fault::Empty ? "empty" :
           reject ? "timer-rejected" : "success", requests, (unsigned long long)read,
           pace::pauses, (unsigned long long)pace::maxBusy, (unsigned long long)clockUs);
    pace::enabled = pace::reject = false;
    pace::lag = 0;
    return bounded;
}
// Use the real READ(10) five-second data deadline. The completion is posted
// by the last ERDP write and is readable on the next poll.
bool deadline(bool reject, unsigned wakeUs) {
    reset(Fault::DataBurst);
    pace::enabled = true;
    pace::reject = reject;
    pace::resumed = pace::maxBusy = pace::pauses = 0;
    if (reject) {
        // 25 events per slice including the initial CBW, 1388 prior 1 ms
        // fallbacks. Only 704 us remain when the data completion is ready.
        sim.cost = 104;
        sim.dataNoise = 25 * 1389 - 1;
        pace::lag = 0;
    } else {
        // The first pause starts after the CBW and 24 unrelated events.
        sim.cost = 100;
        sim.dataNoise = 24;
        pace::lag = wakeUs - sim.dataNoise * sim.cost - 50;
    }
    const bool success = !q.batchRead(kVgptDataLba, 64);
    const bool expected = reject || wakeUs < 5000000U;
    const unsigned consumed = 1 + sim.dataNoise + (expected ? 2 : 0);
    const bool pass = success == expected && m.xhci.failed != expected &&
                      sim.cbws == 1 && sim.data == 1 && sim.csws == unsigned(expected) &&
                      sim.consumed == consumed && report.ioSeq == unsigned(expected) &&
                      pages[5120] == (expected ? 0x5a5a5a5aU : 0U) &&
                      pace::pauses == (reject ? 1389U : 1U);
    printf("data deadline: rejected=%d wake=%u us pauses=%u success=%d failed=%d CSWs=%u pass=%d\n",
           reject, wakeUs, pace::pauses, success, m.xhci.failed, sim.csws, pass);
    pace::enabled = pace::reject = false;
    pace::lag = 0;
    return pass;
}
bool run() {
    bool ok = exercise(Fault::None, 80);
    ok &= exercise(Fault::None, 80, true);
    ok &= exercise(Fault::Empty, 1, false, 73);
    ok &= exercise(Fault::Missing, 1);
    ok &= deadline(true, 0);
    for (unsigned wake : {4999999U, 5000000U, 5000001U}) ok &= deadline(false, wake);
    return ok;
}
} // namespace fairness
