// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host only. Synthetic MMIO and time, real GENI FIFO, IBS and H4 parsing.
#include "rbt_bus.h"
#include "GaokunBtIbs.h"
#include "GaokunBtLoop.h"
#include "GaokunPeriphBridge.h"

using namespace rbt;
struct Time {
    uint64_t ms = 0;
    uint64_t nowMs() const { return ms; }
};
using Link = Wcn6855IbsLink<Uart, Time>;
using P = Link::PacketRx;
using T = Link::Tx;
constexpr uint8_t command[] = {1, 3, 12, 0};
const Bytes event{4, 0xff, 3, 0xfc, 0xfd, 0xfe};

struct Rig {
    Bus bus;
    Uart uart{bus, 23};
    Time time;
    Link link{uart, time};
    Rig() { assert(!uart.initFifo()); }
    T send() { return link.transmit(command, sizeof(command)); }
    void wake(unsigned attempts) {
        for (unsigned i = 0; i < attempts; ++i) {
            assert(send() == T::Waiting && link.delayMs() == 100);
            time.ms += 99;
            assert(send() == T::Waiting && link.delayMs() == 1);
            ++time.ms;
        }
        assert(bus.tx == Bytes(attempts, kIbsWakeInd));
    }
};

static bool ackAtDeadline(unsigned attempts) {
    Rig r;
    size_t used = 0;
    const auto polls = r.bus.polls;
    assert(r.link.receivePacket(nullptr, 0, used) == P::NeedSpace && r.bus.polls == polls);
    r.wake(attempts);
    r.bus.rx = {kIbsWakeInd, kIbsWakeAck};
    r.bus.rx.insert(r.bus.rx.end(), event.begin(), event.end());
    const auto result = r.link.receivePacket(nullptr, 0, used);
    const auto tx = r.send();
    std::printf("deadline=%llu ms wakes=%u acks=%u sent=%u failed=%u\n",
                (unsigned long long)r.time.ms, r.link.ibs().wakeIndsSent,
                r.link.ibs().wakeAcksRecv, unsigned(tx == T::Sent), unsigned(tx == T::Failed));
    if (result != P::Progress || used || tx != T::Sent) return false;
    Bytes expected(attempts, kIbsWakeInd);
    expected.push_back(kIbsWakeAck);
    expected.insert(expected.end(), command, command + sizeof(command));
    assert(r.bus.tx == expected && r.link.ibs().wakeAcksRecv == 1);
    uint8_t out[16];
    assert(r.link.receivePacket(out, sizeof(out), used) == P::Event);
    assert(Bytes(out, out + used) == event);
    r.time.ms += 2000;
    assert(r.link.transmit(nullptr, 0) == T::Idle && r.link.delayMs() == UINT32_MAX);
    expected.push_back(kIbsSleepInd);
    assert(r.bus.tx == expected && !r.bus.us);
    return true;
}

// At the final deadline the ACK may be the last byte of one snapshot or
// the first byte of the next. Drain ready input before retrying the queue.
static void snapshotBoundary() {
    for (unsigned offset : {62u, 63u, 64u, 65u}) {
        Rig r;
        r.wake(10);
        r.bus.rx.assign(offset, kIbsSleepInd);
        r.bus.rx.push_back(kIbsWakeAck);
        r.bus.rx.insert(r.bus.rx.end(), event.begin(), event.end());
        r.bus.rx.push_back(kIbsWakeAck); // duplicate after the H4 payload
        size_t used = 0;
        assert(r.link.receivePacket(nullptr, 0, used) == P::Progress && !used);
        assert(r.bus.head == 64 && r.bus.fifoReads == 16);
        if (offset >= 64) {
            assert(r.link.ibs().txState == IbsState::Waking && r.uart.pendingRx());
            assert(r.link.receivePacket(nullptr, 0, used) == P::Progress && !used);
        }
        assert(r.link.ibs().wakeAcksRecv == 1 && r.link.ibs().sleepIndsRecv == offset);
        size_t sent = 0;
        assert(r.link.transmitQueued(command, sizeof(command), sizeof(command), sent) == T::Sent);
        assert(sent == sizeof(command) && r.bus.starts == 11);
        uint8_t out[16];
        auto result = r.link.receivePacket(out, sizeof(out), used);
        if (offset == 62) {
            assert(result == P::Progress && used == 1 && out[0] == event[0]);
            result = r.link.receivePacket(out, sizeof(out), used);
        }
        assert(result == P::Event && Bytes(out, out + used) == event);
        assert(r.link.ibs().wakeAcksRecv == 1 && r.bus.starts == 11 && !r.uart.pendingRx());
    }
    std::puts("64-byte snapshot: ACK offsets 62..65, queued TX and split H4 passed");
}

static void blockedAndFaulted() {
    {
        Rig r;
        size_t used = 0;
        r.wake(10);
        assert(r.link.receivePacket(nullptr, 0, used) == P::NeedSpace && !used);
        assert(r.send() == T::Failed && r.bus.starts == 10 && r.link.delayMs() == UINT32_MAX);
    }
    for (size_t cut = 0; cut < event.size(); ++cut) {
        Rig r;
        r.wake(1);
        r.bus.rx = event;
        r.bus.rx.push_back(kIbsWakeAck);
        uint8_t out[16];
        size_t used = 0;
        assert(r.link.receivePacket(out, cut, used) == P::NeedSpace && used == cut);
        auto polls = r.bus.polls;
        for (unsigned i = 0; i < 16; ++i)
            assert(r.link.receivePacket(out, cut, used) == P::NeedSpace && used == cut);
        assert(r.bus.polls == polls && !r.link.ibs().wakeAcksRecv);
        assert(r.send() == T::Waiting && r.bus.tx == Bytes(2, kIbsWakeInd));
        assert(r.link.receivePacket(out, sizeof(out), used) == P::Event);
        assert(Bytes(out, out + used) == event && r.send() == T::Sent);
    }
    for (bool rxFault : {true, false}) {
        Rig r;
        r.wake(1);
        r.bus.faultOnPop = rxFault;
        r.bus.stall = !rxFault;
        r.bus.rx = {kIbsWakeInd, kIbsWakeAck};
        size_t used = 0;
        assert(r.link.receivePacket(nullptr, 0, used) == P::Failed && !used);
        const auto starts = r.bus.starts;
        assert(r.send() == T::Failed && r.bus.starts == starts && r.link.delayMs() == UINT32_MAX);
    }
}

// Refuse the external connection before any H4 traffic. Inject IRQs on
// disconnect or a status change during the final quiet interval.
struct ShutdownBus {
    uint32_t regs[1024]{};
    uint32_t lateReg = kMIrqStatus, lateBits = 0;
    bool pending = false, disconnected = false;
    unsigned spinUs = 0, clears = 0;
    ShutdownBus() {
        regs[kFwRevRo / 4] = 0x204;
        regs[kSeHwParam0 / 4] = 0x20202864;
        regs[kSeHwParam1 / 4] = 0x20204800;
    }
    bool connect() { return false; }
    bool disconnect() {
        disconnected = true;
        if (pending) {
            regs[kMIrqStatus / 4] = kMIrqCmdDone;
            regs[kSIrqStatus / 4] = kSIrqCancelDone;
        }
        return true;
    }
    bool setRootClock(uint32_t baud, uint32_t &hz) { hz = 7372800; return baud == 115200; }
    void delayUs(unsigned us) {
        spinUs += us;
        if (disconnected && us == 1000) regs[lateReg / 4] |= lateBits;
    }
    uint32_t read(unsigned off) const { assert(off < sizeof(regs)); return regs[off / 4]; }
    void write(unsigned off, uint32_t v) {
        assert(off < sizeof(regs) && off != kSCmd0 && off != kMCmd0 && off != kTxFifo0);
        if (off == kMIrqClear || off == kSIrqClear) {
            const auto status = off == kMIrqClear ? kMIrqStatus : kSIrqStatus;
            if (disconnected) {
                assert(v == read(status));
                ++clears;
            }
            regs[status / 4] &= ~v;
        } else regs[off / 4] = v;
    }
};
static ShutdownBus *retiring;
static unsigned slept;
static void pauseAfterRestore(unsigned ms) {
    assert(retiring->disconnected && !retiring->read(kSerMClkCfg));
    slept += ms;
    retiring->regs[retiring->lateReg / 4] |= retiring->lateBits;
}
static LoopResult retire(ShutdownBus &bus, bool sleep) {
    retiring = &bus;
    slept = 0;
    FirmwareTrial trial{};
    trial.inspect = true;
    trial.pauseMs = sleep ? pauseAfterRestore : nullptr;
    VersionReport report{};
    report.trial = &trial;
    PowerRequest power;
    power.state = PowerRequest::Starting;
    const auto r = testFifo(bus, true, report, &power);
    retiring = nullptr;
    return r;
}
static bool shutdown(bool sleep, bool pending) {
    ShutdownBus bus;
    bus.pending = pending;
    bus.lateBits = sleep ? txWatermarkIrq : 0u;
    const auto r = retire(bus, sleep);
    std::printf("sleep=%u pending=%u spin_us=%u slept_ms=%u clears=%u\n",
                unsigned(sleep), unsigned(pending), bus.spinUs, slept, bus.clears);
    assert(r.idle && r.restored && !r.powerVerified && !r.ack && !strcmp(r.stage, "enable"));
    assert(r.beforeClear.mask() == (pending ? 6u : 0u) && !r.afterRestore.mask());
    return bus.clears == (pending ? 2u : 0u) && slept == unsigned(sleep) &&
           bus.spinUs == (sleep ? 0u : 1000u) && r.delayed.master == (sleep ? txWatermarkIrq : 0u);
}

// Exercise the board's real conditional SE2 vote release. Model successful
// route restoration, so the callback's decision depends on testFifo().idle.
namespace PB = GkPeriphBridge;
struct VotedBus {
    ShutdownBus uart;
    static constexpr uint32_t se2 = PB::kUart2VoteBits[0];
    static constexpr uint32_t shared = PB::kUart2VoteBits[1];
    uint32_t votes = shared;
    bool sleep = false;
    LoopResult result{};
    void delayUs(unsigned) { assert(false); }
    uint32_t read(unsigned off) const { assert(off == PB::kGccAppsVoteOff); return votes; }
    void write(unsigned off, uint32_t v) {
        assert(off == PB::kGccAppsVoteOff && (v & shared));
        votes = v;
    }
    static bool run(const PB::BtSurveyResult &, const PB::BtVoteSurvey &, void *context) {
        auto &bus = *static_cast<VotedBus *>(context);
        assert(bus.votes == (shared | se2));
        bus.result = retire(bus.uart, bus.sleep);
        return bus.result.idle;
    }
};
static unsigned lateActivity() {
    const struct { uint32_t reg, bits; bool busy; } cases[] = {
        {kStatus, 0, false}, {kMIrqStatus, txWatermarkIrq, false}, {kSeDmaDebug0, 4, false},
        {kStatus, kStatusMActive, true}, {kStatus, kStatusSActive, true},
        {kSeDmaDebug0, 1, true}, {kSeDmaDebug0, 2, true},
        {kStatus, UINT32_MAX, true}, {kSeDmaDebug0, UINT32_MAX, true},
    };
    unsigned failures = 0, total = 0;
    for (bool sleep : {false, true}) for (auto c : cases) {
        VotedBus bus;
        bus.sleep = sleep;
        bus.uart.lateReg = c.reg;
        bus.uart.lateBits = c.bits;
        PB::BridgePolicy policy{};
        policy.btMode = PB::BringupMode::ReadOnlySurvey;
        PB::BtVoteSurvey vs{};
        auto gcc = [&](uint64_t, uint32_t off) {
            return off == PB::kUart2ClockCbcr[0] && !(bus.votes & bus.se2) ? PB::kCbcrClkOff : 0u;
        };
        auto uart = [&](uint64_t, uint32_t off) {
            assert(bus.votes & bus.se2);
            return bus.uart.read(off);
        };
        PB::surveyBtUart2WithClockVote(gcc, bus, uart, policy, vs, 2, true, VotedBus::run, &bus);
        const auto &r = bus.result;
        assert(vs.sampled && vs.addedVotes == bus.se2 && r.restored && !r.afterRestore.mask());
        assert(bool(r.delayed.active || r.delayed.debug) == c.busy && !r.ack);
        const bool retained = bus.votes & bus.se2;
        assert((bus.votes & bus.shared) && vs.restored == !retained);
        if (retained != c.busy || r.idle == c.busy) {
            std::printf("late reg=%x bits=%x sleep=%u idle=%u retained=%u\n",
                        c.reg, c.bits, unsigned(sleep), unsigned(r.idle), unsigned(retained));
            ++failures;
        }
        ++total;
    }
    std::printf("late activity: %u cases, %u vote errors\n", total, failures);
    return failures;
}
int main() {
    unsigned failures = 0;
    for (bool sleep : {false, true})
        for (bool pending : {true, false}) failures += !shutdown(sleep, pending);
    failures += !ackAtDeadline(1);
    failures += !ackAtDeadline(10);
    const auto voteErrors = lateActivity();
    if (failures || voteErrors) {
        std::printf("idle/wake regressions: %u\n", failures);
        return 1;
    }
    snapshotBoundary();
    blockedAndFaulted();
    std::puts("idle restore, zero-space wake, H4 boundaries and terminal faults passed");
}
