// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synthetic FIFO and lease owner for the SPI20 reader.
#include "Himax/GaokunPenGeniReader.h"
#include "GaokunPenWire.h"
#undef NDEBUG
#include <assert.h>
#include <initializer_list>
#include <stdio.h>

namespace {
using namespace GaokunGeniSpi;
using namespace gkpen::spi20;
using gkpen::PenWire;
static_assert(wireBytes == 339 && PenWire::frameBytes == wireBytes);

// Only the offsets used by transferFifo and its existing cleanup are legal.
// Advance the wire on IRQ polls, independently of TX space queries. All
// times, depths, faults and data here are invented host fixtures.
struct Fake {
    Peer live{7, 0x83121a00, 12000000, 20, 0, 0, true, true};
    Edge edge{7, 1000, 1800};
    uint64_t now = 1010, launch = 0;
    Info info{};
    uint64_t fifoGeneration = 7;
    bool pending = true, pinned = false, running = false, finished = false;
    unsigned pins = 0, unpins = 0, drops = 0, contended = 0, pinCost = 0;
    unsigned busy = 0, staleRx = 0, staleTx = 0, postActive = 0;
    unsigned accesses = 0, writes = 0, commands = 0, cancels = 0, aborts = 0, waits = 0;
    unsigned sent = 0, shifted = 0, received = 0, queued = 0, polls = 0;
    unsigned burst = 3, irq = 0, doneBits = 0, failPoll = 0;
    unsigned cut = 0, extra = 0, valid = 3, earlyUs = 0;
    bool last = true, defer = false, stall = false, cancelAck = true, abortAck = true;
    unsigned changeAt = 0;
    enum Change { None, Lost, Rebound, Stopped, Reclocked, TooLate, Backwards } change = None, onRelease = None;
    uint8_t bytes[wireBytes]{0x2a, 0x92, 0x83, 0x5a, 0xa5};
    uint8_t before = 0x72, rx[wireBytes]{}, after = 0x93;

    Fake() {
        info.protocol = kProtoSpi;
        info.txFifoDepth = 8;
        info.rxFifoDepth = 16;
        info.fifoWidthBits = 32;
        // Include all-ones FIFO data, an unaligned checksum and a nonzero
        // 3-byte tail. Its last two bytes are TX2[8,8].
        unsigned sum = 0;
        for (unsigned i = 7; i < wireBytes; ++i)
            bytes[i] = i >= 12 && i < 16 ? 0xff : uint8_t(i * 23 + 11);
        for (unsigned i = 7; i < wireBytes; i += 2)
            sum += bytes[i] | (bytes[i + 1] << 8);
        bytes[5] = uint8_t(0u - sum);
        bytes[6] = uint8_t((0u - sum) >> 8);
        memcpy(rx, bytes, wireBytes); // stale but checksum-valid
    }
    Edge takeEdge() {
        if (!pending) return {};
        pending = false;
        return edge;
    }
    Peer peer() const { return live; }
    uint64_t nowUs() const { return now; }
    FifoSnapshot fifoInfo() const {
        assert(pinned);
        return {fifoGeneration, fifoGeneration ? &info : nullptr};
    }
    bool tryPin(uint64_t gen) {
        assert(!pending && !pinned && gen == edge.generation);
        now += pinCost;
        if (++pins <= contended) return false;
        pinned = true;
        mutate();
        return true;
    }
    void lostEdge(Edge e, Read::Status s) {
        assert(e.generation == edge.generation && e.irqUs == edge.irqUs);
        assert(s != Read::Complete && s != Read::NoEdge && !drops);
        if (live.generation == e.generation) live.acquired = false;
        ++drops;
    }
    void unpin() {
        assert(pinned && (!running || drops));
        pinned = false;
        ++unpins;
        if (onRelease != None) {
            change = onRelease;
            changeAt = accesses;
            mutate();
        }
    }
    void mutate() {
        if (accesses != changeAt) return;
        switch (change) {
        case Lost: live.acquired = false; break;
        case Rebound: ++live.generation; break;
        case Reclocked: live.clockHz /= 2; break;
        case Stopped: live.cascadeReady = false; break;
        case TooLate: now = edge.deadlineUs + 1; break;
        case Backwards: now = edge.irqUs - 1; break;
        case None: break;
        }
    }
    void access() {
        assert(pinned && live.validatedHz(edge.generation) && !drops);
        assert(change == None || accesses < changeAt);
        assert(now >= edge.irqUs && now <= edge.deadlineUs);
        ++accesses;
    }
    uint32_t read(uint32_t reg) {
        access();
        const uint32_t value = sample(reg);
        mutate();
        return value;
    }
    uint32_t sample(uint32_t reg) {
        switch (reg) {
        case kGeniStatus:
            if (busy) { --busy; return kStatusMActive; }
            return running ? kStatusMActive : (finished ? postActive : 0);
        case kGeniTxFifoStatus:
            return staleTx + (sent - shifted + 3) / 4;
        case kGeniRxFifoStatus: {
            const unsigned wc = (queued - received + 3) / 4;
            if (finished && wc)
                return (last ? kRxFifoLast : 0u) | (valid << 28) | (wc + extra);
            return wc + staleRx;
        }
        case kGeniRxFifo0: {
            if (staleRx) { --staleRx; return 0; }
            assert(received < queued);
            uint32_t word = 0;
            for (unsigned b = 0; b < 4; ++b) {
                const unsigned v = received < queued ? bytes[received++] : 0xa7;
                word |= v << (b * 8);
            }
            return word;
        }
        case kGeniMIrqStatus:
            if (!running || cancels) return irq;
            if (++polls == failPoll) return irq = kMIrqErrors;
            if (stall) return 0;
            if (!finished) {
                shifted += sent - shifted > burst * 4 ? burst * 4 : sent - shifted;
                now = launch + (uint64_t(shifted) * 8000000 + live.clockHz - 1) / live.clockHz;
                queued = shifted < wireBytes - cut ? shifted : wireBytes - cut;
                assert(queued - received <= info.rxFifoDepth * 4);
                finished = shifted == wireBytes;
                if (finished) now -= earlyUs;
                if (!finished || defer) return 0;
            }
            running = false;
            return irq = kMIrqCmdDone | doneBits;
        default: assert(false); return 0;
        }
    }
    void write(uint32_t reg, uint32_t value) {
        access();
        ++writes;
        switch (reg) {
        case kGeniMIrqClear:
            if (!commands) assert(writes == 1 && value == UINT32_MAX);
            irq &= ~value;
            break;
        case kSpiTxTransLen: assert(writes == 2 && value == wireBytes); break;
        case kSpiRxTransLen: assert(writes == 3 && value == wireBytes); break;
        case kGeniMCmd0:
            assert(writes == 4 && !commands && !running && !irq);
            assert(value == (kCmdTxRx << kCmdOpcodeShift)); // no CS fragment
            ++commands;
            launch = now;
            running = true;
            break;
        case kGeniTxFifo0:
            assert(running && sent < wireBytes && sent - shifted < info.txFifoDepth * 4);
            for (unsigned i = 0; i < 4; ++i) {
                const unsigned expected = !sent ? 0xf5 : sent == 1 ? 0x30 : 0;
                assert(uint8_t(value >> (i * 8)) == expected);
                if (sent < wireBytes) ++sent;
            }
            assert(sent - received <= (info.rxFifoDepth - 2) * 4);
            break;
        case kGeniMCmdCtrl:
            assert(commands == 1);
            if (value == kCmdCancel) {
                assert(!cancels);
                ++cancels;
                if (!cancelAck) break;
                irq = kMIrqCancelDone;
            } else {
                assert(value == kCmdAbort && cancels == 1 && !aborts);
                ++aborts;
                if (!abortAck) break;
                irq = kMIrqAbortDone;
            }
            running = false;
            staleRx = 2; // residual during cancellation
            break;
        default: assert(false);
        }
        mutate();
    }
    void delayUs(unsigned us) {
        access();
        assert(us == 1);
        ++waits;
        now += us;
        mutate();
    }

    void check(Read::Status expected, unsigned expectedCommands, unsigned limit = 500) {
        const Read r = readGeniFrame(*this, rx, limit);
        assert(r.status == expected && !pinned && !pending && commands == expectedCommands);
        assert(before == 0x72 && after == 0x93 && unpins == unsigned(pins > contended));
        if (expected == Read::Complete) {
            assert(!drops && r.generation == live.generation && r.irqUs == edge.irqUs);
            assert(r.wire == rx && !memcmp(rx, bytes, wireBytes));
            assert(!running && !irq && !cancels && sent == wireBytes && received == wireBytes);
        } else {
            assert(!r.wire && !r.generation && !r.irqUs && drops == unsigned(expected != Read::NoEdge));
        }
        const auto count = accesses;
        assert(readGeniFrame(*this, rx, limit).status == Read::NoEdge && count == accesses);
    }
};

} // namespace

#ifdef PEN_CHAIN_FIFO
// The master's host replay owns RX through parsing and synchronous delivery.
Read replayFifo(Peer &peer, uint64_t us, const uint8_t (&input)[wireBytes],
                uint8_t (&rx)[wireBytes], uint64_t &now, bool revoke) {
    Fake f;
    f.live = peer;
    f.fifoGeneration = peer.generation;
    f.edge = {peer.generation, us, us + 800};
    f.now = us + 10;
    if (revoke) f.onRelease = Fake::Lost;
    memcpy(f.bytes, input, wireBytes);
    const Read r = readGeniFrame(f, rx, 500);
    assert(f.commands == 1 && f.unpins == 1 && !f.pinned);
    assert(f.received == wireBytes && !memcmp(rx, input, wireBytes));
    now = f.nowUs();
    peer = f.peer();
    if (revoke) {
        assert(f.drops == 1 && !peer.acquired && r.status == Read::PeerUnavailable);
        assert(!r.wire && !r.generation && !r.irqUs);
    } else {
        assert(r.status == Read::Complete && r.wire == rx && r.generation == peer.generation);
        assert(r.irqUs == us && !f.drops);
    }
    return r;
}
#else
namespace {
void success() {
    for (auto tx : {4u, 8u, 16u, 32u})
        for (auto rx : {4u, 8u, 16u, 32u})
            for (auto burst : {1u, 3u, 16u})
                for (bool defer : {false, true}) {
                    Fake f;
                    f.info.txFifoDepth = tx;
                    f.info.rxFifoDepth = rx;
                    f.burst = burst;
                    f.defer = defer;
                    memset(f.rx, 0x55, wireBytes);
                    f.edge.deadlineUs = f.now + 226;
                    f.check(Read::Complete, 1);
                    const auto frame = PenWire::parse(f.rx, wireBytes);
                    assert(frame.status == PenWire::Status::Signal);
                    int16_t last = 0;
                    assert(frame.tx2.sample(8, 8, last));
                    assert(uint16_t(last) == (f.bytes[337] | (f.bytes[338] << 8)));
                }
    Fake bad;
    bad.bytes[338] ^= 1;
    bad.check(Read::Complete, 1);
    assert(PenWire::parse(bad.rx, wireBytes).status == PenWire::Status::BadChecksum);
    puts("96 FIFO combinations + independent parser corruption check passed");
}

void baseline() {
    unsigned accepted = 0;
    for (unsigned i = 0; i < 5; ++i) {
        auto scenario = [i](Fake &f) {
            if (i == 0) f.last = false;
            if (i == 1) f.valid = 0;
            if (i == 2) f.doneBits = kMIrqCancelDone;
            if (i == 3) f.doneBits = kMIrqAbortDone;
            if (i == 4) f.postActive = kStatusMActive;
        };
        Fake direct;
        scenario(direct);
        direct.pinned = true;
        TransferStats st{};
        const char *err = transferFifo(direct, direct.info, readEvent, direct.rx, wireBytes, false, 500, st);
        if (!err && st.txBytes == wireBytes && st.rxBytes == wireBytes) ++accepted;
        Fake guarded;
        scenario(guarded);
        guarded.check(Read::IoError, 1);
    }
    printf("5 ambiguous synthetic completions: direct transferFifo accepted %u, adapter accepted 0\n", accepted);
}

void faults() {
    for (auto v : {0u, 1u, 2u, 4u, 5u, 6u, 7u}) {
        Fake f;
        f.valid = v;
        f.check(Read::IoError, 1);
    }
    Fake cut;
    cut.cut = 1;
    cut.valid = 2;
    cut.check(Read::IoError, 1);
    assert(cut.received == 338 && PenWire::parse(cut.rx, wireBytes).status == PenWire::Status::Signal);
    Fake extra;
    extra.extra = 1;
    extra.check(Read::IoError, 1);
    Fake stale;
    stale.staleRx = 2;
    stale.check(Read::IoError, 0);
    assert(!stale.writes && !stale.staleRx);
    Fake oldTx;
    oldTx.staleTx = 1;
    oldTx.check(Read::IoError, 0);
    assert(!oldTx.writes);
    Fake fault;
    fault.failPoll = 4;
    fault.check(Read::IoError, 1);
    assert(fault.received && fault.cancels && !fault.staleRx);
    for (bool ack : {false, true}) {
        Fake timeout;
        timeout.stall = true;
        timeout.cancelAck = ack;
        timeout.check(Read::IoError, 1, 5);
        assert(timeout.polls == 5 && timeout.cancels == 1 && timeout.aborts == !ack);
        assert(!timeout.staleRx && !timeout.running && timeout.waits == (ack ? 4u : 68u));
    }
    Fake stuck;
    stuck.stall = true;
    stuck.cancelAck = stuck.abortAck = false;
    stuck.check(Read::IoError, 1, 5);
    assert(stuck.running && stuck.waits == 132 && stuck.drops && !stuck.live.acquired);
    puts("short, stale, excess, IRQ failure, bounded cancel, abort and quarantine passed");
}

void gates() {
    Fake absent;
    absent.pending = false;
    absent.check(Read::NoEdge, 0);
    Fake master;
    master.live.bus = 6;
    master.check(Read::PeerUnavailable, 0);
    assert(!master.pins);
    for (unsigned i = 0; i < 12; ++i) {
        Fake f;
        switch (i) {
        case 0: f.info.fifoDisabled = true; break;
        case 1: f.info.fifoWidthBits = 16; break;
        case 2: f.info.protocol = 0; break;
        case 3: f.info.ifDisable = kFifoIfDisable; break;
        case 4: f.info.geniStatus = kStatusSActive; break;
        case 5: f.info.txFifoDepth = 3; break;
        case 6: f.info.rxFifoDepth = 3; break;
        case 7: f.info.txFifoDepth = 256; break;
        case 8: f.info.rxFifoDepth = 256; break;
        case 9: f.info.dmaModeEn = 1; break;
        case 10: f.info.gsiBefore = 1; break;
        case 11: f.info.dmaDebug = kDmaBusy; break;
        }
        f.check(Read::IoError, 0);
        assert(!f.accesses);
    }
    Fake disabled;
    disabled.check(Read::IoError, 0, 0);
    assert(!disabled.pins);
    Fake busy;
    busy.busy = 1;
    busy.check(Read::Complete, 1);
    Fake contested;
    contested.contended = 1;
    contested.check(Read::Complete, 1);
    assert(contested.pins == 2);
    Fake wedged;
    wedged.busy = 2;
    wedged.check(Read::Busy, 0);
    assert(!wedged.writes && wedged.accesses == 2);
    Fake slow;
    slow.live.clockHz = 11999999;
    slow.edge.deadlineUs = slow.now + 226;
    slow.check(Read::Expired, 0);
    assert(!slow.pins);
    Fake latePin;
    latePin.pinCost = 1;
    latePin.edge.deadlineUs = latePin.now + 226;
    latePin.check(Read::IoError, 0);
    assert(!latePin.accesses);
    Fake early;
    early.pinCost = 8; // pin time must not camouflage impossibly fast completion
    early.earlyUs = 2;
    early.check(Read::IoError, 1);
    Fake rounded;
    rounded.earlyUs = 1;
    rounded.check(Read::Complete, 1);
    Fake nearWrap;
    nearWrap.edge.deadlineUs = UINT64_MAX;
    nearWrap.now = nearWrap.edge.irqUs = UINT64_MAX - 226;
    nearWrap.check(Read::Complete, 1);
    Fake deadline;
    deadline.stall = true;
    deadline.edge.deadlineUs = deadline.now + 226;
    deadline.check(Read::IoError, 1);
    assert(deadline.now == deadline.edge.deadlineUs && !deadline.cancels);
    puts("configuration, pin, contention, edge and deadline gates passed");
}

// Revoke permission or break the clock immediately after every possible bus
// operation, including the last read, cleanup polls and cancel/abort writes.
void sweep() {
    unsigned cases = 0;
    for (unsigned path = 0; path < 4; ++path) {
        auto setup = [path](Fake &f) {
            if (path == 1) f.defer = true;
            if (path == 2) f.failPoll = 4;
            if (path == 3) { f.stall = true; f.cancelAck = false; }
        };
        const unsigned limit = path == 3 ? 5 : 500;
        Fake normal;
        setup(normal);
        normal.check(path < 2 ? Read::Complete : Read::IoError, 1, limit);
        for (auto change : {Fake::Lost, Fake::Rebound, Fake::Reclocked, Fake::Stopped,
                            Fake::TooLate, Fake::Backwards}) {
            for (unsigned at = 0; at <= normal.accesses; ++at) {
                Fake f;
                setup(f);
                f.change = change;
                f.changeAt = at;
                const bool time = change == Fake::TooLate || change == Fake::Backwards;
                // The seventh operation is CMD0 after three reads and three writes.
                f.check(time ? Read::Expired : Read::PeerUnavailable, at >= 7, limit);
                assert(f.accesses == at);
                if (change == Fake::Rebound) assert(f.live.acquired);
                ++cases;
            }
        }
    }
    printf("%u interruptions across normal, deferred DONE, cancel and abort paths passed\n", cases);
}

void stale() {
    unsigned released = 0, foreign = 0;
    for (auto change : {Fake::Lost, Fake::Rebound, Fake::Reclocked, Fake::Stopped,
                        Fake::TooLate, Fake::Backwards}) {
        Fake f;
        f.onRelease = change;
        const Read r = readGeniFrame(f, f.rx, 500);
        assert(f.commands == 1 && f.unpins == 1);
        if (r.wire) { ++released; continue; }
        const bool time = change == Fake::TooLate || change == Fake::Backwards;
        assert(r.status == (time ? Read::Expired : Read::PeerUnavailable));
        assert(f.drops == 1 && !r.generation && !r.irqUs);
        if (change == Fake::Rebound) assert(f.live.acquired);
    }
    for (unsigned generation : {0u, 6u, 8u}) {
        Fake f;
        f.fifoGeneration = generation;
        const Read r = readGeniFrame(f, f.rx, 500);
        if (r.wire) { ++foreign; continue; }
        assert(!f.accesses && f.drops == 1 && r.status == Read::IoError);
    }
    printf("frames exposed after release invalidation: %u/6, stale or absent FIFO info: %u/3\n",
           released, foreign);
    assert(!released && !foreign);
}
} // namespace

int main() {
    baseline();
    success();
    faults();
    gates();
    sweep();
    stale();
    puts("PASS PSTREAM host only");
}
#endif
