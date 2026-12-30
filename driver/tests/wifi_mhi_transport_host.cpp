// SPDX-License-Identifier: BSD-2-Clause-Patent
// Exercise the retained IPCR controller with a single simulated DMA producer.
// clang++ -std=c++17 -Iboard/gaokun3/native tests/wifi_mhi_transport_host.cpp -o mhi
#include "GaokunWifiLink.h"
#include "GaokunWifiBridgeGate.h"
#include <cstdio>
#include <cstdlib>

namespace {
using namespace gaokun::wifi::transport;
namespace L = gaokun::wifi::link;
constexpr uint64_t base = 0x80000000ULL;
constexpr unsigned erdb = 0x1000, chdb = 0x2000; // synthetic BAR
alignas(64) uint8_t dma[kControlBytes];
unsigned failures;

void check(bool ok, const char *expr, int line, bool fatal) {
    if (ok) return;
    std::fprintf(stderr, "line %d failed: %s\n", line, expr);
    if (fatal) std::exit(2);
    ++failures;
}
#define CHECK(expr) check((expr), #expr, __LINE__, true)
#define EXPECT(expr) check((expr), #expr, __LINE__, false)

uint8_t *ec(unsigned r) { return dma + kEventCtxtOff + r * kEventCtxtBytes; }
uint8_t *cc(unsigned ch) { return dma + kChannelCtxtOff + ch * kChannelCtxtBytes; }
uint64_t eventPtr(unsigned r, unsigned n) {
    return base + kEventOff[r] + 16 * (n % kEventCount[r]);
}
uint64_t xferPtr(unsigned ch, unsigned n) {
    return base + (ch == kChanIpcrIn ? kIpcrRxRingOff : kIpcrTxRingOff) + 16 * (n % kIpcrElements);
}

struct Bar {
    // Expose the device RP and event TREs to the controller only through clean().
    uint8_t device[kEvents][kEventCount[1] * 16]{};
    uint64_t deviceRp[kEvents]{};
    unsigned produced[kEvents]{}, visible[kEvents]{}, released[kEvents]{};
    unsigned eventSync = 0, rxSync = 0, posted = 0, rxDb = 0, txDb = 0, bells = 0;
    unsigned releasedAtTx = 0;
    uint64_t eventWp[kEvents]{}, rxWp = 0;
    const void *rxData = nullptr;
    size_t rxLen = 0;
    void (*onRepost)() = nullptr;
    uint32_t read(uint32_t off) {
        if (off == kMhiErdbOff) return erdb;
        if (off == kMhiChdbOff) return chdb;
        CHECK(off == kMhiCfg);
        return 0;
    }
    void write(uint32_t, uint32_t) {}
    void write64(uint32_t, uint64_t) {}
    void clean(void *p, size_t bytes) {
        const size_t off = static_cast<uint8_t *>(p) - dma;
        CHECK(off < sizeof(dma) && bytes && bytes <= sizeof(dma) - off);
        for (unsigned r = 0; r < kEvents; ++r) {
            const size_t wp = kEventCtxtOff + r * kEventCtxtBytes + 36;
            if (off <= wp - 8 && off + bytes >= wp) {
                if (off == 0) deviceRp[r] = ld64(ec(r) + 28); // prepare initializes RP
                else st64(ec(r) + 28, deviceRp[r]);
            }
            if (off <= wp && off + bytes >= wp + 8) eventWp[r] = ld64(dma + wp);
            const size_t pos = off - kEventOff[r];
            const size_t size = kEventCount[r] * 16;
            if (pos >= size) continue;
            CHECK(pos == visible[r] % kEventCount[r] * 16);
            CHECK(bytes % 16 == 0 && bytes <= size - pos);
            visible[r] += unsigned(bytes / 16);
            CHECK(visible[r] <= produced[r]);
            memcpy(p, device[r] + pos, bytes);
            ++eventSync;
        }
        if (p == cc(kChanIpcrIn)) rxWp = ld64(cc(kChanIpcrIn) + 36);
        if (off >= kIpcrRxDataOff) { rxData = p; rxLen = bytes; }
        if (off < kIpcrRxRingOff || off >= kIpcrRxRingOff + kIpcrRingBytes) return;
        CHECK(ld64(cc(kChanIpcrIn) + 36) == rxWp); // publish WP only after the TREs
        CHECK(bytes % 16 == 0 && off + bytes <= kIpcrRxRingOff + kIpcrRingBytes);
        const bool initial = posted == 0;
        if (initial) CHECK(bytes == kIpcrRingBytes);
        else ++rxSync;
        const unsigned count = initial ? kIpcrUsable : unsigned(bytes / 16);
        for (unsigned i = 0; i < count; ++i, ++posted) {
            const auto *tre = dma + off + i * 16;
            CHECK(off + i * 16 == kIpcrRxRingOff + 16 * (posted % kIpcrElements));
            CHECK(ld64(tre) == base + kIpcrRxDataOff + (posted % kIpcrUsable) * kIpcrBufferBytes);
            CHECK(ld32(tre + 8) == kIpcrBufferBytes);
            CHECK(ld32(tre + 12) == (kTreXfer | kTreIeot | kTreBei));
        }
    }
    void doorbell(uint32_t off, uint64_t value) {
        ++bells;
        if (off == kMhiCrdb) {
            CHECK(value == ld64(dma + kCommandCtxtOff + 36));
        } else if (off == chdb + 8 * kChanIpcrIn) {
            CHECK(value == rxWp && value == xferPtr(kChanIpcrIn, posted));
            ++rxDb;
            if (onRepost) onRepost();
        } else if (off == chdb + 8 * kChanIpcrOut) {
            ++txDb;
            releasedAtTx = released[1];
            CHECK(value == ld64(cc(kChanIpcrOut) + 36) && value == xferPtr(kChanIpcrOut, txDb));
        } else {
            CHECK(off == erdb || off == erdb + 8);
            const unsigned r = (off - erdb) / 8;
            CHECK(value == eventWp[r]);
            CHECK(value == eventPtr(r, visible[r] + kEventCount[r] - 1));
            released[r] = visible[r];
        }
    }
    void push(unsigned r, unsigned type, unsigned code, uint64_t ptr = 0,
              unsigned ch = 0, unsigned len = 0) {
        CHECK(produced[r] - released[r] < kEventCount[r] - 1);
        auto *tre = device[r] + (produced[r] % kEventCount[r]) * 16;
        st64(tre, ptr);
        st32(tre + 8, (code << 24) | len);
        st32(tre + 12, (ch << 24) | (type << 16));
        deviceRp[r] = eventPtr(r, ++produced[r]);
    }
    void eot(unsigned ch, unsigned n, unsigned len = 4) {
        push(1, kEventTx, kEvEot, xferPtr(ch, n), ch, len);
    }
} bar;

Controller<Bar> ctl;
struct Sink final : RxSink {
    unsigned calls = 0, bytes = 0;
    bool inject = false, stop = false;
    void onRx(const uint8_t *p, uint32_t len) override {
        CHECK(ctl.busy() && len && len <= kIpcrBufferBytes);
        CHECK(bar.rxData == p && bar.rxLen == len);
        bar.rxData = nullptr;
        CHECK(p == dma + kIpcrRxDataOff + calls % kIpcrUsable * kIpcrBufferBytes);
        ++calls;
        bytes += len;
        if (inject) {
            inject = false;
            bar.eot(kChanIpcrIn, calls);
            CHECK(ctl.service(bar, this) == 0 && !ctl.sendFrame(p, len) && !ctl.postRx());
        }
        if (stop) ctl.quarantine(kLinkLost);
    }
} sink;

void init(bool start = true) {
    memset(dma, 0, sizeof(dma));
    bar = Bar{};
    sink = Sink{};
    ctl.init(&bar, dma, base);
    CHECK(ctl.prepare(bar) && bar.bells == 2);
    if (!start) return;
    for (unsigned i = 0; i < 2; ++i) {
        CHECK(ctl.sendStart(i ? kChanIpcrIn : kChanIpcrOut));
        CHECK(ctl.cmdPending() && !ctl.sendStart(kChanIpcrIn));
        // CHID on the completion is a hint. Use the submitted command TRE.
        bar.push(0, kEventCmdComplete, kEvSuccess, base + kCommandRingOff + i * 16, 0xff);
        CHECK(ctl.service(bar, &sink) == 1 && !ctl.cmdPending() && !ctl.halted());
    }
    CHECK(ctl.startedOut() && ctl.startedIn() && ctl.stats().cmdOk == 2);
    CHECK(ctl.postRx() && ctl.postRx() && bar.rxDb == 1 && bar.posted == kIpcrUsable);
    bar.eventSync = 0;
}

void checkHalt(Fault expected) {
    CHECK(ctl.halted() && ctl.fault() == expected && !ctl.busy() && ctl.stats().halts == 1);
    const auto before = bar.bells;
    CHECK(!ctl.postRx() && !ctl.sendStart(kChanIpcrOut) && !ctl.sendFrame(dma, 4));
    CHECK(ctl.service(bar, &sink) == 0 && bar.bells == before && ctl.stats().halts == 1);
}

void geometry() {
    init(false);
    // Synthetic state/EE events exercise both ring capacities independently of IPCR credits.
    for (unsigned pass = 0; pass < 2; ++pass) {
        for (unsigned r = 0; r < kEvents; ++r)
            for (unsigned i = 1; i < kEventCount[r]; ++i)
                bar.push(r, r ? kEventEe : kEventStateChange, 2);
        const unsigned prev = bar.eventSync;
        CHECK(ctl.service(bar, nullptr) == 286 && !ctl.halted());
        for (unsigned r = 0; r < kEvents; ++r) {
            CHECK(ctl.erRp(r) == kEventCount[r] - pass - 1 && ctl.erWp(r) == ctl.erRp(r) - 1);
            CHECK(ctl.stats().eventAcks[r] == pass + 1 && bar.released[r] == bar.produced[r]);
        }
        const unsigned bells = bar.bells;
        CHECK(ctl.service(bar, nullptr) == 0 && bar.bells == bells);
        std::printf("geometry pass=%u events=286 eventSync=%u\n", pass, bar.eventSync - prev);
        EXPECT(bar.eventSync - prev == (pass ? 4U : 2U));
    }
    CHECK(ctl.stats().stateEvents == 62 && ctl.stats().eeEvents == 510);
}

void pressure(bool prefix) {
    init();
    constexpr unsigned rounds = 128;
    for (unsigned n = 0; n < rounds; ++n) {
        const unsigned first = n * kIpcrUsable;
        for (unsigned i = 0; i < kIpcrUsable; ++i) CHECK(ctl.sendFrame(dma, 4));
        CHECK(!ctl.sendFrame(dma, 4) && bar.txDb == first + kIpcrUsable && !ctl.halted());
        for (unsigned i = prefix ? kIpcrUsable - 1 : 0; i < kIpcrUsable; ++i) {
            bar.eot(kChanIpcrOut, first + i);
            bar.eot(kChanIpcrIn, first + i);
        }
        CHECK(ctl.service(bar, &sink) == (prefix ? 2 : 2 * kIpcrUsable));
        CHECK(!ctl.halted() && !ctl.busy() && !ctl.txInFlight());
        CHECK(sink.calls == first + kIpcrUsable && ctl.stats().txCompleted == sink.calls);
        CHECK(ctl.stats().eventAcks[1] == n + 1 && bar.released[1] == bar.produced[1]);
    }
    CHECK(ctl.stats().rxCompleted == sink.calls && ctl.stats().rxBytes == sink.bytes);
    CHECK(sink.bytes == rounds * (prefix ? (kIpcrUsable - 1) * kIpcrBufferBytes + 4 : 4 * kIpcrUsable));
    CHECK(bar.rxDb == 1 + (prefix ? rounds : sink.calls) && bar.posted == kIpcrUsable + sink.calls);
    std::printf("%s tx=rx=%u events=%u acks=%u eventSync=%u repostSync=%u\n",
                prefix ? "prefix" : "single", sink.calls, bar.produced[1],
                ctl.stats().eventAcks[1], bar.eventSync, bar.rxSync);
    EXPECT(bar.eventSync <= 2 * rounds);
    EXPECT(bar.rxSync <= 2 * (bar.rxDb - 1));
}

void allFullSplits() {
    init();
    unsigned batches = 0;
    for (unsigned split = 1; split < kIpcrUsable; ++split) {
        // Advancing 63 slots on a 64-slot ring visits every possible start.
        for (unsigned i = 0; i < kIpcrElements; ++i) {
            const unsigned first = batches * kIpcrUsable;
            bar.eot(kChanIpcrIn, first + split - 1);
            bar.eot(kChanIpcrIn, first + kIpcrUsable - 1);
            CHECK(ctl.service(bar, &sink) == 2 && !ctl.halted());
            ++batches;
            CHECK(sink.calls == batches * kIpcrUsable && bar.rxDb == 1 + 2 * batches);
            CHECK(ctl.stats().eventAcks[1] == batches && bar.released[1] == 2 * batches);
        }
    }
    CHECK(sink.bytes == batches * ((kIpcrUsable - 2) * kIpcrBufferBytes + 8));
    std::printf("full splits batches=%u rx=%u bytes=%u\n", batches, sink.calls, sink.bytes);
}

void boundaries() {
    init();
    sink.inject = true;
    bar.eot(kChanIpcrIn, 0);
    CHECK(ctl.service(bar, &sink) == 1 && sink.calls == 1 && bar.released[1] == 1);
    CHECK(ctl.service(bar, &sink) == 1 && sink.calls == 2 && bar.released[1] == 2);
    CHECK(ctl.service(bar, &sink) == 0 && !ctl.halted());

    init(false);
    CHECK(ctl.sendStart(kChanIpcrOut));
    bar.push(0, kEventCmdComplete, kEvSuccess, base + kCommandRingOff + 16);
    CHECK(ctl.service(bar, &sink) == 1 && !ctl.startedOut() && !ctl.stats().eventAcks[0]);
    checkHalt(kCommandUnexpected);

    const uint64_t b = eventPtr(1, 0);
    const uint64_t bad[] = {b - 16, b + 1, b + kEventCount[1] * 16, b + (1ULL << 32)};
    for (auto ptr : bad) {
        init();
        bar.deviceRp[1] = ptr;
        CHECK(ctl.service(bar, &sink) == 0 && !bar.eventSync && !ctl.stats().eventAcks[1]);
        checkHalt(kBadEventPointer);
    }
    init();
    CHECK(ctl.sendFrame(dma, 4) && ctl.sendFrame(dma, 4));
    bar.eot(kChanIpcrOut, 0);
    bar.eot(kChanIpcrOut, 0); // stale while another descriptor is outstanding
    bar.eot(kChanIpcrOut, 1);
    CHECK(ctl.service(bar, &sink) == 2 && ctl.txInFlight() == 1 && !ctl.stats().eventAcks[1]);
    checkHalt(kTxBadEvent);

    init();
    sink.stop = true;
    bar.eot(kChanIpcrIn, 2);
    CHECK(ctl.service(bar, &sink) == 1 && sink.calls == 1 && bar.rxDb == 1 && !bar.released[1]);
    checkHalt(kLinkLost);

    init();
    bar.eot(kChanIpcrIn, kIpcrUsable - 1, kIpcrBufferBytes + 1);
    CHECK(ctl.service(bar, &sink) == 1 && bar.rxDb == 1 && !bar.released[1]);
    checkHalt(kRxBadEvent);
    std::printf("oversize callbacks=%u bytes=%u\n", sink.calls, sink.bytes);
    EXPECT(!sink.calls && !ctl.stats().rxCompleted && !ctl.stats().rxBytes);

    init();
    bar.eot(kChanIpcrIn, 0);
    bar.eot(kChanIpcrIn, kIpcrUsable); // the hole was not posted when this snapshot was taken
    CHECK(ctl.service(bar, &sink) == 2);
    std::printf("unposted callbacks=%u rxDb=%u released=%u\n", sink.calls, bar.rxDb, bar.released[1]);
    EXPECT(ctl.halted() && ctl.fault() == kRxBadEvent && ctl.stats().rxBad == 1);
    EXPECT(sink.calls == 1 && bar.rxDb == 2 && !bar.released[1]);

    init();
    bar.eot(kChanIpcrIn, 0, 0); // no callback, still consumes one credit
    bar.eot(kChanIpcrIn, kIpcrUsable);
    CHECK(ctl.service(bar, nullptr) == 2);
    EXPECT(ctl.fault() == kRxBadEvent && !ctl.stats().rxCompleted && bar.rxDb == 2);

    init();
    bar.eot(kChanIpcrIn, 30); // 31 completed descriptors, only 32 remain in this snapshot
    bar.eot(kChanIpcrIn, 63); // 33 more would include a slot just reposted
    CHECK(ctl.service(bar, &sink) == 2);
    std::printf("split 31+33 callbacks=%u rxBad=%u\n", sink.calls, ctl.stats().rxBad);
    EXPECT(ctl.fault() == kRxBadEvent && sink.calls == 31 && bar.rxDb == 2 && !bar.released[1]);
}

void startSession(L::Session<Bar> &session, L::Burst &burst) {
    memset(dma, 0, sizeof(dma));
    bar = Bar{};
    session.burst = &burst;
    session.ctl.init(&bar, dma, base);
    CHECK(session.ctl.prepare(bar) && session.begin());
    for (unsigned i = 0; i < 2; ++i) {
        bar.push(0, kEventCmdComplete, kEvSuccess, base + kCommandRingOff + i * 16);
        CHECK(session.poll(bar));
    }
    CHECK(session.phase == (session.startQmi ? L::Phase::Qmi : L::Phase::Rx));
}

void sessionBoundary() {
    static L::Session<Bar> session;
    static L::Burst burst;
    startSession(session, burst);
    for (unsigned i = 0; i < kIpcrUsable; ++i) bar.eot(kChanIpcrIn, i);
    CHECK(session.poll(bar) && !burst.count && session.ctl.stats().rxCompleted == kIpcrUsable);
    // After wrap the unposted slot is 62. The first completion reposts it,
    // but that cannot make slot 62 a valid second completion in this snapshot.
    bar.eot(kChanIpcrIn, kIpcrUsable);
    bar.eot(kChanIpcrIn, 2 * kIpcrUsable);
    CHECK(!session.poll(bar) && session.phase == L::Phase::Quarantined);
    std::printf("session burst=%u rxOverflow=%u rxBad=%u\n", burst.count,
                unsigned(session.error == L::Error::RxOverflow), session.ctl.stats().rxBad);
    EXPECT(session.error == L::Error::Transport && session.ctl.fault() == kRxBadEvent);
    EXPECT(burst.count == 1 && session.ctl.stats().eventAcks[1] == 1);
}

// Model a producer that immediately fills the just-reposted buffers, before
// the host releases ER1. Only the next poll may observe those completions.
void writePayload(unsigned n) {
    const uint64_t addr = ld64(dma + kIpcrRxRingOff + (n % kIpcrElements) * 16);
    CHECK(addr == base + kIpcrRxDataOff + (n % kIpcrUsable) * kIpcrBufferBytes);
    auto *buf = dma + (addr - base);
    st32(buf, n + 1);
    st32(buf + kIpcrBufferBytes - 4, ~(n + 1));
}

template<bool qmi>
void immediateReuse() {
    static L::Session<Bar> session;
    static L::Burst burst;
    session.startQmi = qmi;
    startSession(session, burst);
    // Move ER1 to its last slot with actual TX submissions and completions.
    constexpr unsigned start = kEventCount[1] - 1;
    for (unsigned i = 0; i < start; ++i) {
        // The first QMI submission is the real HELLO sent during startup.
        if (!qmi || i) CHECK(session.ctl.sendFrame(dma, 4));
        bar.eot(kChanIpcrOut, i);
        CHECK(session.poll(bar));
    }
    CHECK(bar.released[1] == start && !session.ctl.txInFlight());
    for (unsigned i = 0; i < kIpcrUsable; ++i) writePayload(i);
    constexpr unsigned split = 31;
    bar.eot(kChanIpcrIn, split - 1, kIpcrBufferBytes);
    bar.eot(kChanIpcrIn, kIpcrUsable - 1, kIpcrBufferBytes);
    bar.onRepost = [] {
        CHECK(session.ctl.busy() && bar.rxDb >= 2 && bar.rxDb <= 5);
        const unsigned generation = (bar.rxDb - 2) / 2;
        const unsigned first = bar.rxDb % 2 ? split : 0;
        const unsigned end = first ? kIpcrUsable : split;
        CHECK(bar.released[1] == start + 2 * generation && burst.count == end);
        for (unsigned i = 0; i < end; ++i) {
            const unsigned tag = generation * kIpcrUsable + i + 1;
            CHECK(burst.len[i] == kIpcrBufferBytes);
            CHECK(ld32(burst.data[i]) == (qmi ? tag : 0u));
            CHECK(ld32(burst.data[i] + kIpcrBufferBytes - 4) == (qmi ? ~tag : 0u));
        }
        if (!generation) {
            for (unsigned i = first; i < end; ++i) writePayload(kIpcrUsable + i);
            bar.eot(kChanIpcrIn, kIpcrUsable + end - 1, kIpcrBufferBytes);
        }
    };
    for (unsigned pass = 1; pass <= 2; ++pass) {
        if (qmi) {
            // These full-size buffers contain generation tags, not QRTR packets.
            // Inspect the snapshot before the protocol decoder would consume it.
            session.ctl.service(bar, &session);
            CHECK(!session.ctl.halted() && burst.count == kIpcrUsable);
            for (unsigned i = 0; i < burst.count; ++i) {
                const unsigned tag = (pass - 1) * kIpcrUsable + i + 1;
                CHECK(ld32(burst.data[i]) == tag);
                CHECK(ld32(burst.data[i] + kIpcrBufferBytes - 4) == ~tag);
            }
            burst.count = 0;
        } else {
            CHECK(session.poll(bar) && !burst.count);
        }
        CHECK(session.error == L::Error::None);
        CHECK(bar.produced[1] == start + 4 && bar.released[1] == start + 2 * pass);
        CHECK(session.ctl.stats().rxCompleted == pass * kIpcrUsable);
        CHECK(session.ctl.stats().eventAcks[1] == start + pass && bar.rxDb == 1 + 2 * pass);
    }
    const auto bells = bar.bells;
    CHECK(session.poll(bar) && bar.bells == bells && !session.ctl.halted());
    std::printf("immediate reuse rx=%u bytes=%u newAcks=%u\n", session.ctl.stats().rxCompleted,
                session.ctl.stats().rxBytes, session.ctl.stats().eventAcks[1] - start);
    CHECK(session.ctl.stats().rxBytes == 2 * kIpcrUsable * kIpcrBufferBytes);
}

void bootTail() {
    // Retained boot uses preload, READY publication and service with no sink.
    for (unsigned fault = 0; fault < 3; ++fault) {
        memset(dma, 0, sizeof(dma));
        bar = Bar{};
        ctl.init(&bar, dma, base);
        CHECK(ctl.prepare(bar, true) && !bar.bells);
        CHECK(ctl.prepare(bar) && bar.bells == 2);
        for (unsigned i = 0; i < 31; ++i) bar.push(0, kEventStateChange, 2);
        CHECK(ctl.service(bar, nullptr) == 31 && ctl.erRp(0) == 31);
        bar.push(0, kEventStateChange, fault == 1 ? 0xff : 2);
        bar.push(0, kEventEe, fault == 2 ? 3 : 2);
        CHECK(ctl.service(bar, nullptr) == (fault == 1 ? 1U : 2U));
        CHECK(ctl.stats().stateEvents == 32 && ctl.stats().eeEvents == (fault == 1 ? 0U : 1U));
        CHECK(bar.released[0] == (fault ? 31U : 33U) && ctl.stats().eventAcks[0] == (fault ? 1U : 2U));
        if (fault) checkHalt(kMhiNotRunning);
        else CHECK(!ctl.halted() && ctl.erRp(0) == 1 && ctl.erWp(0) == 0);
    }
    std::puts("boot tail: M0/AMSS, SYS_ERR and RDDM passed");
}

enum class End { Normal, ControlStop, StopBeforeTx, StopAfterTx, DuplicateTx };

void tailCompletion(unsigned tail, End end) {
    namespace Q = gaokun::wifi::qmi;
    const bool ce = tail == 3;
    CHECK(!gaokun::wifi_bridge::refuse(true, true, 1, false, 0, 1, tail, 0, ce ? 1 : 0, ce ? 4 : 0));
    L::Session<Bar> session{};
    static L::Burst burst;
    session.startQmi = true;
    session.startCe = ce;
    startSession(session, burst);
    auto &c = session.ctl;
    CHECK(session.qmi.stage() == Q::W4Stage::WaitServer && c.txInFlight() == 1 && bar.txDb == 1);
    // The first TX was emitted by Session::poll itself. Complete it and
    // additional real submissions to align ER1 at 255 and the TX ring at 63.
    const auto *hello = dma + kIpcrTxDataOff;
    const unsigned bytes = ld32(dma + kIpcrTxRingOff + 8);
    Q::QrtrHdrV1 hdr{};
    CHECK(Q::decodeQrtrFrame(hello, bytes, hdr, nullptr, nullptr) && hdr.type == Q::QrtrHello);
    uint8_t packet[Q::kQrtrHdrBytes + Q::kQrtrCtrlBytes];
    CHECK(bytes == sizeof(packet));
    memcpy(packet, hello, bytes);
    for (unsigned i = 0; i < 255; ++i) {
        if (i) CHECK(c.sendFrame(packet, bytes));
        bar.eot(kChanIpcrOut, i, bytes);
        CHECK(session.poll(bar));
    }
    for (unsigned i = 0; i < 29; ++i) bar.push(0, kEventStateChange, 2);
    CHECK(session.poll(bar) && c.erRp(0) == 31 && c.erRp(1) == 255);
    CHECK(c.sendFrame(packet, bytes) && c.sendFrame(packet, bytes) && c.txInFlight() == 2);
    const auto ctrlAcks = c.stats().eventAcks[0], dataAcks = c.stats().eventAcks[1];
    const bool controlStop = end == End::ControlStop;
    bar.push(0, kEventStateChange, controlStop ? 0xff : 2);
    bar.push(0, kEventEe, 2);
    Q::QrtrCtrlPkt incoming{};
    incoming.cmd = Q::QrtrHello;
    CHECK(Q::encodeQrtrCtrl(7, Q::kQrtrHostNode, incoming, dma + kIpcrRxDataOff, kIpcrBufferBytes) == bytes);
    bar.eot(kChanIpcrIn, 0, bytes); // ER1[255]
    // Synthetic ER1 state events exercise the dispatcher's stop boundary.
    if (end == End::StopBeforeTx) bar.push(1, kEventStateChange, 0xff);
    bar.eot(kChanIpcrOut, 256, bytes); // one completion for TX[63] and TX[0]
    if (end == End::StopAfterTx) bar.push(1, kEventEe, 3);
    if (end == End::DuplicateTx) bar.eot(kChanIpcrOut, 256, bytes);
    const bool normal = end == End::Normal;
    const bool txDone = !controlStop && end != End::StopBeforeTx;
    CHECK(session.poll(bar) == normal && !c.busy());
    CHECK(c.stats().eventAcks[0] == ctrlAcks + !controlStop);
    CHECK(c.stats().eventAcks[1] == dataAcks + normal && bar.released[1] == (normal ? 257U : 255U));
    CHECK(c.stats().txCompleted == (txDone ? 257U : 255U) && c.stats().rxCompleted == !controlStop);
    CHECK(bar.rxDb == (controlStop ? 1U : 2U) && c.stats().txSubmitted == bar.txDb);
    if (normal) {
        // A valid HELLO gets exactly one reply after ER1 has been released.
        CHECK(!c.halted() && !burst.count && bar.txDb == 258 && bar.releasedAtTx == 257);
        CHECK(c.txInFlight() == 1 && c.erRp(1) == 1 && c.erWp(1) == 0);
        CHECK(Q::decodeQrtrFrame(dma + kIpcrTxDataOff + kIpcrBufferBytes, bytes, hdr, nullptr, nullptr));
        CHECK(hdr.type == Q::QrtrHello && hdr.dstNode == 7 && hdr.srcNode == Q::kQrtrHostNode);
        bar.eot(kChanIpcrOut, 257, bytes);
        CHECK(session.poll(bar) && !c.txInFlight() && c.stats().txCompleted == 258);
    } else {
        CHECK(session.phase == L::Phase::Quarantined && session.error == L::Error::Transport);
        CHECK(c.halted() && c.stats().halts == 1 && c.fault() == (end == End::DuplicateTx ? kTxBadEvent : kMhiNotRunning));
        CHECK(bar.txDb == 257 && burst.count == !controlStop && c.txInFlight() == (txDone ? 0U : 2U));
        const unsigned bells = bar.bells;
        CHECK(!session.poll(bar) && !c.sendFrame(packet, bytes) && bar.bells == bells);
    }
    std::printf("tail=%u end=%u txDone=%u outstanding=%u rx=%u ackDelta=%u/%u fault=%u\n",
                tail, unsigned(end), c.stats().txCompleted, c.txInFlight(), c.stats().rxCompleted,
                c.stats().eventAcks[0] - ctrlAcks, c.stats().eventAcks[1] - dataAcks, unsigned(c.fault()));
}

void tailMatrix() {
    CHECK(gaokun::wifi_bridge::refuse(false, true, 1, false, 0, 1, 1));
    CHECK(gaokun::wifi_bridge::refuse(true, false, 0, false, 0, 1, 2));
    CHECK(gaokun::wifi_bridge::refuse(true, true, 1, false, 0, 1, 3, 0, 1, 3));
    const End endings[] = {End::Normal, End::ControlStop, End::StopBeforeTx, End::StopAfterTx, End::DuplicateTx};
    for (unsigned tail = 1; tail <= 3; ++tail)
        for (auto end : endings) tailCompletion(tail, end);
}
} // namespace

int main() {
    bootTail();
    tailMatrix();
    geometry();
    pressure(false);
    pressure(true);
    allFullSplits();
    boundaries();
    sessionBoundary();
    immediateReuse<false>();
    immediateReuse<true>();
    std::printf("wifi_mhi_transport failures=%u\n", failures);
    return failures ? 1 : 0;
}
