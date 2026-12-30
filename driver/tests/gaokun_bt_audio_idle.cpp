// SPDX-License-Identifier: GPL-2.0-only
// Synthetic H4 transport only. Count worker calls without replacing qbt_step.
#include <algorithm>
#include "rbt_bus.h"
#include "gk_runtime.h"
#include "GaokunBtIbs.h"
static unsigned steps;
static void countedStep(qbt *q) { ++steps; qbt_step(q); }
#define qbt_step countedStep
#include "GaokunBtPower.h"
#undef qbt_step

using namespace rbt;
constexpr unsigned bursts = 16, frames = 100, period = 3600;
static void append(Bytes &dst, const Bytes &v) { dst.insert(dst.end(), v.begin(), v.end()); }
static Bytes packet(unsigned seq, bool rx) {
    const bool iso = seq & 1;
    const unsigned len = iso ? 95 : 60;
    Bytes b{uint8_t(iso ? 5 : 3), 1, 0, uint8_t(len)};
    if (iso) b.push_back(0);
    for (unsigned i = 0; i < len; ++i)
        b.push_back(i < 3 ? uint8_t(0xfc + i) : uint8_t(seq + i + (rx ? 71 : 0)));
    return b;
}

struct Replay {
    static inline Replay *s;
    PowerRequest power;
    Bus bus;
    Uart port{bus, 23};
    Bytes host, wanted, received, wire;
    size_t taken = 0;
    bool active = false, stopping = false;
    unsigned generation = 0, drained = 0, on = 0, off = 0, ms = 0, pauses = 0;
    unsigned tries = 0, refused = 0, takeCalls = 0, pendingCalls = 0, snapshots = 0;
    unsigned idlePolls = 0, idlePauses = 0, activeChecks = 0, gapChecks = 0;
    unsigned basePolls = 0, basePauses = 0, baseSteps = 0, basePending = 0, baseSnapshots = 0;
    unsigned baseTries = 0, baseTakes = 0, baseStarts = 0, baseReads = 0;
    unsigned clockCalls = 0, retries = 0;
    TtyLink tty{
        [](bool v) {
            if (v) { assert(!s->on && !s->off); ++s->on; }
            else { assert(s->on == 1 && !s->off); ++s->off; }
        },
        []{ return s->active; }, []{ return s->generation; },
        []{ ++s->pendingCalls; return unsigned(s->host.size() - s->taken); },
        [](unsigned g, uint8_t *out, unsigned n) {
            assert(s->active && s->generation == g && n && n <= 128);
            ++s->takeCalls;
            n = std::min(n, unsigned(s->host.size() - s->taken));
            assert(n);
            std::copy_n(s->host.data() + s->taken, n, out);
            s->taken += n;
            return n;
        },
        [](unsigned g, const uint8_t *p, unsigned n) {
            assert(s->active && s->generation == g && n);
            ++s->tries;
            if ((s->ms - 1) % period < 3) { ++s->refused; return 0u; }
            n = std::min(n, 2u);
            s->received.insert(s->received.end(), p, p+n);
            return n;
        },
        [](unsigned g){ return g == s->drained && s->taken == s->host.size(); },
        [](bool *a, unsigned *d, bool *stop) {
            ++s->snapshots;
            *a = s->active; *d = s->drained; *stop = s->stopping;
            return s->generation;
        }
    };
    void tick() {
        const unsigned cycle = (ms - 1) / period, phase = (ms - 1) % period;
        assert(ms <= 1 + bursts * period);
        if (cycle == bursts) {
            stopping = true; active = false; drained = generation;
            return;
        }
        const unsigned ackAt = cycle % 3 == 0 ? 101 : cycle % 3 == 1 ? 100 : 1;
        if (!phase) {
            if (!active) { ++generation; active = true; }
            bus.rx.push_back(kIbsWakeInd);
            wire.push_back(kIbsWakeAck);
            if (cycle) {
                wire.push_back(kIbsWakeInd);
                if (ackAt > 100) { wire.push_back(kIbsWakeInd); ++retries; }
            }
        }
        if (cycle && phase == ackAt) bus.rx.push_back(kIbsWakeAck);
        if (phase < frames * 4) {
            const unsigned seq = cycle * frames + phase / 4;
            if (phase % 4 == 0) {
                const auto b = packet(seq, false);
                append(host, b); append(wire, b);
            } else if (phase % 4 == 1) {
                const auto b = packet(seq, true);
                append(bus.rx, b); append(wanted, b);
            }
        }
        if (phase == 410) {
            assert(received == wanted && bus.tx == wire && taken == host.size());
            bus.rx.push_back(kIbsSleepInd);
            wire.push_back(kIbsSleepInd);
        }
        if (phase == 500 && (cycle & 1)) { active = false; drained = generation; }
        if (phase == 2500) {
            assert(bus.tx == wire && bus.head == bus.rx.size());
            basePolls = bus.polls; basePauses = pauses; baseSteps = steps;
            basePending = pendingCalls; baseSnapshots = snapshots;
            baseTries = tries; baseTakes = takeCalls; baseStarts = bus.starts; baseReads = bus.fifoReads;
        }
        if (phase == 3500) {
            // A millisecond pause on every pass, even with no open reader.
            assert(pauses - basePauses == 1000 && bus.polls - basePolls == 1000);
            assert(steps == baseSteps && bus.starts == baseStarts && bus.fifoReads == baseReads);
            assert(tries == baseTries && takeCalls == baseTakes);
            assert(pendingCalls - basePending == (active ? 1000u : 0u));
            assert(snapshots - baseSnapshots == (active ? 0u : 1000u));
            idlePolls += bus.polls - basePolls; idlePauses += pauses - basePauses;
            activeChecks += pendingCalls - basePending; gapChecks += snapshots - baseSnapshots;
        }
    }
    void drive(void (*pause)(unsigned)) {
        s = this;
        assert(!port.initFifo());
        power.tty = &tty;
        power.streamClock = []() -> uint64_t {
            assert(++s->clockCalls < 1000000);
            return s->ms;
        };
        assert(power.claim() && power.arm() && power.begin(false));
        auto result = holdPower(power, port, LocalInfo{}, pause);
        assert(!strcmp(result, "power-ok") && power.get() == PowerRequest::Verified);
        assert(on == 1 && off == 1 && !bus.us);
    }
    void run() {
        drive([](unsigned n) {
            assert(n == 1);
            ++s->pauses; s->ms += n; s->tick();
        });
        assert(ms == pauses && refused >= bursts);
        assert(steps && steps <= 2 * pauses + 2 * bursts);
        assert(idlePauses == 1000 * bursts && idlePolls == idlePauses);
        assert(activeChecks == 500 * bursts && gapChecks == 500 * bursts);
        assert(bus.tx == wire && received == wanted && bus.head == bus.rx.size());
        assert(taken == host.size() && power.metrics.events == wanted.size());
        assert(power.metrics.sessions == generation && generation == bursts / 2);
        assert(power.metrics.ack == bursts && power.metrics.sleep == bursts);
        assert(power.metrics.wake == bursts - 1 && retries == 5);
        std::printf("resident ms=%u pauses=%u frames/dir=%u bytes/dir=%zu sessions=%u online/off=%u/%u "
                    "take=%u receive=%u refused=%u sleep=%u wake=%u retry=%u ack=%u steps=%u\n",
                    ms, pauses, bursts*frames, wanted.size(), generation, on, off, takeCalls, tries,
                    refused, power.metrics.sleep, power.metrics.wake, retries, power.metrics.ack, steps);
        std::printf("quiet ms=%u pauses=%u FIFO polls=%u open pending=%u gap snapshots=%u "
                    "qbt_step=0 FIFO pops=0 UART TX=0 data callbacks=0\n",
                    bursts*1000, idlePauses, idlePolls, activeChecks, gapChecks);
    }
};

// A drained SCO writer yields to queued ISO at the idle boundary. Exercise
// both an observed gap and a close between polls, with no HCI replies.
static bool audioHandoff(unsigned count) {
    static unsigned elapsed, control, copies;
    static bool observedGap;
    unsigned cases = 0, late = 0, maxChecks = 0;
    copies = count;
    for (unsigned delta : {1999u, 2000u, 2007u}) for (bool gap : {false, true})
    for (unsigned byte : {0u, unsigned(kIbsSleepInd), unsigned(kIbsWakeAck), unsigned(kIbsWakeInd)}) {
        if (!byte && count > 1) continue;
        elapsed = delta; observedGap = gap; control = byte;
        Replay r;
        // Check the drained writer against its own end, even if the next
        // writer has already queued bytes in the synthetic source.
        r.tty.drained = [](unsigned g) {
            return g == Replay::s->drained && Replay::s->taken == (g == 1 ? 7u : 15u);
        };
        r.drive([](unsigned n) {
            auto &r = *Replay::s;
            assert(n == 1 && r.pauses < 6);
            switch (++r.pauses) {
            case 1:
                r.ms = 1; r.active = true; r.generation = 1;
                r.host = {3, 1, 0, 3, 0xfc, 0xfd, 0xfe};
                break;
            case 2:
                assert(r.bus.tx == r.host);
                r.ms = 2;
                if (observedGap) { r.active = false; r.drained = 1; }
                break;
            case 3:
                r.ms = 1 + elapsed; // scheduler can resume past expiry
                r.drained = 1; r.active = true; r.generation = 2;
                r.basePending = r.pendingCalls;
                if (control) r.bus.rx.assign(copies, uint8_t(control));
                append(r.host, {5, 1, 0, 3, 0, 0xfe, 0xfd, 0xfc});
                break;
            case 4:
                r.basePending = r.pendingCalls - r.basePending;
                r.wire = r.bus.tx;
                if (r.bus.tx.back() == kIbsWakeInd) r.bus.rx.push_back(kIbsWakeAck);
                ++r.ms;
                break;
            case 5:
                assert(r.taken == r.host.size());
                r.active = false; r.drained = 2;
                r.ms += 2000;
                break;
            default:
                r.stopping = true;
                ++r.ms;
            }
        });
        assert(r.pauses == 6 && r.power.metrics.sessions == 2 && !r.power.metrics.events);
        assert(r.bus.head == r.bus.rx.size() && r.power.metrics.queries == 2);
        maxChecks = std::max(maxChecks, r.basePending);
        const unsigned acks = byte == kIbsWakeInd ? count : 0;
        r.host.insert(r.host.begin()+7, acks, kIbsWakeAck);
        auto expected = r.host;
        expected.push_back(kIbsSleepInd);
        if (r.wire != r.host || r.power.metrics.wake || r.power.metrics.sleep != 1 ||
            r.power.metrics.ack != acks || r.bus.tx != expected) {
            std::printf("late delta=%u gap=%u peer=%02x wake=%u sleep=%u ack=%u\n",
                        delta, unsigned(gap), byte, r.power.metrics.wake,
                        r.power.metrics.sleep, r.power.metrics.ack);
            ++late;
        }
        ++cases;
    }
    // pending() takes the TTY lock. A burst should cost at most one hint,
    // the final gap check, the active timer check and the normal TX poll.
    std::printf("SCO/ISO handoffs=%u controls=%u late=%u max_pending=%u\n",
                cases, count, late, maxChecks);
    return !late && maxChecks <= 4;
}

// Separate packet API. The resident pump above uses qbt, not this class.
struct Time { uint64_t ms = 0; uint64_t nowMs() const { return ms; } };
static bool packetLink() {
    Bus bus;
    Uart uart(bus, 23);
    assert(!uart.initFifo());
    Time t;
    using Link = Wcn6855IbsLink<Uart, Time>;
    Link link(uart, t);
    Bytes expected;
    for (unsigned i = 0; i < bursts*frames; ++i) {
        const auto tx = packet(i, false), rx = packet(i, true);
        assert(link.transmit(tx.data(), tx.size()) == Link::Tx::Waiting);
        expected.push_back(kIbsWakeInd);
        t.ms += 100;
        bus.rx.push_back(kIbsWakeAck);
        append(bus.rx, rx);
        size_t used = 0;
        const auto result = link.receivePacket(nullptr, 0, used);
        const auto sent = link.transmit(tx.data(), tx.size());
        if (result != Link::PacketRx::Progress || used || sent != Link::Tx::Sent) {
            std::printf("packet blocked cycle=%u wakes=%u ack=%u sent=%u\n", i,
                        link.ibs().wakeIndsSent, link.ibs().wakeAcksRecv, unsigned(sent == Link::Tx::Sent));
            return false;
        }
        append(expected, tx);
        uint8_t out[100];
        assert(link.receivePacket(out, sizeof(out), used) == Link::PacketRx::Progress && used == 63);
        assert(link.receivePacket(out, sizeof(out), used) ==
               (i & 1 ? Link::PacketRx::Iso : Link::PacketRx::Sco));
        assert(Bytes(out, out+used) == rx);
        t.ms += 1999;
        assert(link.transmit(nullptr, 0) == Link::Tx::Idle && link.delayMs() == 1);
        ++t.ms;
        assert(link.transmit(nullptr, 0) == Link::Tx::Idle && link.delayMs() == UINT32_MAX);
        expected.push_back(kIbsSleepInd);
        const auto polls = bus.polls, starts = bus.starts;
        t.ms += 1000;
        assert(link.delayMs() == UINT32_MAX && bus.polls == polls && bus.starts == starts);
    }
    assert(bus.tx == expected && !bus.us && link.ibs().wakeAcksRecv == bursts*frames);
    std::printf("packet cycles=%u wakes=%u ack=%u idle timer disabled after each sleep\n",
                bursts*frames, link.ibs().wakeIndsSent, link.ibs().wakeAcksRecv);
    return true;
}
int main() {
    Replay r;
    r.run();
    const bool single = audioHandoff(1);
    const bool burst = audioHandoff(32);
    return packetLink() && single && burst ? 0 : 1;
}
