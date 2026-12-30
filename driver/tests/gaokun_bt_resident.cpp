// SPDX-License-Identifier: GPL-2.0-only
// Host only. The production GENI, QCA and qbt paths see a scripted PIO bus.
#include "GaokunGeniUart.h"
#include "GaokunBtPower.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
using namespace gaokun::bt;
using namespace gaokun::bt::geni_uart;
using Bytes = std::vector<uint8_t>;
const Bytes fc48{1, 0x48, 0xfc, 1, 14};
constexpr uint32_t overrun = 1u << 25;
enum Fault { None, NoStart, BadStart, Stalled, RejectClock, RoundClock, MasterDiv, SlaveDiv,
             Watermark, ReleaseRfr, LateIrq, DropRx, PopIrq, PartialTx, TxError, IgnoreStop,
             RxFaultAtTxDone };

struct Bus {
    uint32_t r[1024]{};
    unsigned writes = 0, start = 0, cancel = 0, aborts = 0, us = 0, left = 0, pops = 0;
    unsigned bootClock = 7372800;
    Fault fault = None;
    Bytes tx, rx;
    Bus() {
        r[kFwRevRo/4] = 0x204;
        r[kSeHwParam0/4] = 0x20202864;
        r[kSeHwParam1/4] = 0x20204800;
    }
    void delayUs(unsigned n) { assert(n && n <= 10); us += n; }
    bool setRootClock(unsigned rate, unsigned &hz) {
        if (rate == 115200) { hz = bootClock; return true; }
        assert(rate == 3000000 && tx == fc48 && read(kManualRfr) == kRfrDisable);
        hz = fault == RoundClock ? 48000001 : 48000000;
        return fault != RejectClock;
    }
    uint32_t read(unsigned off) {
        if (off == kRxFifoStatus && !rx.empty())
            return kRxFifoLast | (unsigned(rx.size() % 4) << 28) | unsigned((rx.size() + 3)/4);
        if (off == kRxFifo0) {
            ++pops;
            assert(!rx.empty());
            unsigned word = 0;
            for (unsigned i = 0; i < 4 && !rx.empty(); ++i) {
                word |= unsigned(rx.front()) << (8 * i);
                rx.erase(rx.begin());
            }
            if (fault == PopIrq) r[kSIrqStatus/4] |= overrun;
            return word;
        }
        if (off == kTxFifoStatus && fault == PartialTx && start) return tx.empty() ? 31 : 32;
        return r[off/4];
    }
    void write(unsigned off, unsigned word) {
        ++writes;
        assert(off != kDmaModeEn && off != kSeGsiEventEn);
        if (off == kSIrqClear) r[kSIrqStatus/4] &= ~word;
        if (off == kMIrqClear) r[kMIrqStatus/4] &= ~word;
        if (off == kSCmd0 && fault != NoStart) {
            r[kStatus/4] |= kStatusSActive;
            if (fault == BadStart) r[kSIrqStatus/4] |= 2;
        }
        if (off == kSCmdCtrl) {
            if (word == kCmdCancel) ++cancel;
            if (word == kCmdAbort) ++aborts;
            if (fault != IgnoreStop) r[kStatus/4] &= ~kStatusSActive;
        }
        if (off == kMCmd0) {
            ++start;
            left = r[kTxTransLen/4];
            r[kStatus/4] |= kStatusMActive;
        }
        if (off == kMCmdCtrl) {
            assert(word == kCmdCancel);
            r[kStatus/4] &= ~kStatusMActive;
            r[kMIrqStatus/4] |= kMIrqCancelDone;
        }
        if (off == kTxFifo0) {
            for (unsigned i = 0; i < 4 && left; ++i, --left)
                tx.push_back(uint8_t(word >> (8 * i)));
            if (!left && fault != Stalled) {
                r[kStatus/4] &= ~kStatusMActive;
                r[kMIrqStatus/4] |= kMIrqCmdDone;
                if (fault == RxFaultAtTxDone) r[kSIrqStatus/4] |= overrun;
                if (fault == TxError) r[kMIrqStatus/4] |= 1u << 29;
                if (fault == DropRx) r[kStatus/4] &= ~kStatusSActive;
            }
        }
        if ((off == kSerMClkCfg && fault == MasterDiv && word == 0x11) ||
            (off == kSerSClkCfg && fault == SlaveDiv && word == 0x11) ||
            (off == kRxRfrWatermark && fault == Watermark && word == 20)) return;
        if (off == kManualRfr && word == kRfrAuto && tx == fc48) {
            if (fault == ReleaseRfr) return;
            if (fault == LateIrq) r[kSIrqStatus/4] |= overrun;
            if (fault == None) {
                assert(read(kSerMClkCfg) == 0x11 && read(kSerSClkCfg) == 0x11);
                assert(read(kRxRfrWatermark) == 20);
                rx = {4, 14, 4, 1, 0x48, 0xfc, 0};
            }
        }
        r[off/4] = word;
    }
};
using Port = GeniUart2Transport<Bus>;
void pause3(unsigned ms) { assert(ms == 3); }

void ownership() {
    for (unsigned width : {0u, 16u, 31u, 33u, 63u}) {
        Bus b;
        b.r[kSeHwParam1/4] = (width << 24) | (32u << 16);
        Port u(b);
        assert(u.initFifo(115200, false, true) && !b.writes && u.startRx() && u.stopFifo());
    }
    for (unsigned hz : {96000000u, 7372801u, 7372799u, 0u}) {
        Bus b;
        b.bootClock = hz;
        Port u(b);
        assert(u.initFifo(115200, false, true) && u.startRx() && !b.read(kSCmd0) && !u.ready());
    }
    for (auto off : {kStatus, kDmaModeEn, kSeGsiEventEn, kSeDmaDebug0, kRxFifoStatus, kTxFifoStatus}) {
        Bus b;
        Port u(b);
        assert(!u.initFifo(115200, false, true) && !u.ready() && !b.read(kSCmd0));
        const auto n = b.writes;
        b.r[off/4] = 1;
        assert(u.startRx() && u.stopFifo() && !b.cancel && b.writes == n);
        assert(u.startRx() && !u.ready());
    }
    {
        Bus b;
        Port u(b);
        assert(!u.initFifo(115200,false,true));
        b.r[kSIrqStatus/4] = overrun;
        assert(u.startRx() && u.rxErrors() && !b.read(kSIrqStatus));
        assert(u.startRx() && !b.read(kSCmd0) && u.stopFifo());
        assert(!u.initFifo(115200,false));
        const auto n = b.writes;
        b.r[kSeGsiEventEn/4] = 1;
        assert(!u.stopFifo() && n == b.writes && u.initFifo(115200,false));
        b.r[kSeGsiEventEn/4] = 0;
        assert(u.stopFifo());
    }
    for (auto failure : {NoStart, BadStart, IgnoreStop}) {
        Bus b;
        Port u(b, 23);
        b.fault = failure;
        assert(bool(u.initFifo(115200,false)) == (failure != IgnoreStop));
        if (failure == NoStart) assert(b.us == 23 && !u.ready());
        if (failure == BadStart) assert(u.rxErrors() == 2 && !u.ready());
        b.r[kStatus/4] = UINT32_MAX;
        auto n = b.writes;
        assert(!u.stopFifo() && b.writes == n && u.initFifo() && u.startRx());
        b.r[kStatus/4] = kStatusSActive;
        if (failure == IgnoreStop) {
            assert(!u.stopFifo() && b.cancel == 1 && b.aborts == 1 && b.us == 1000);
            assert(u.initFifo(115200,false) && !u.ready());
        }
        b.fault = None;
        assert(u.stopFifo() && !u.ready() && !u.initFifo(115200,false) && !u.rxErrors());
        assert(u.stopFifo() && u.stopFifo());
    }
}

void rateAndFaults() {
    {
        Bus b;
        Port u(b);
        assert(!u.initFifo(115200,false));
        b.r[kTxFifoStatus/4] = 1;
        assert(!u.changeRate(fc48.data(),fc48.size(),pause3) && !b.start);
        b.r[kTxFifoStatus/4] = 0;
        b.r[kStatus/4] = 0;
        assert(!u.writeBytes(fc48.data(),fc48.size()) && !b.start && !u.ready());
        assert(u.stopFifo() && !b.cancel);
    }
    for (auto mode : {Stalled, RejectClock, RoundClock, MasterDiv, SlaveDiv, Watermark,
                      ReleaseRfr, LateIrq, DropRx, PartialTx, TxError}) {
        Bus b;
        Port u(b, 23);
        assert(!u.initFifo(115200,false));
        b.fault = mode;
        assert(!u.changeRate(fc48.data(),fc48.size(),pause3));
        assert(!u.ready() && b.start == 1 && b.tx.size() == (mode == PartialTx ? 4 : 5));
        assert(!u.changeRate(fc48.data(),fc48.size(),pause3) && !u.setBaud(115200));
        assert(!u.writeBytes(fc48.data(),fc48.size()) && b.start == 1 && u.stopFifo());
    }
    for (unsigned bit = 0; bit < 32; ++bit) {
        const auto irq = 1u << bit;
        if (!(irq & kSIrqErrors)) continue;
        for (bool cached : {false,true}) {
            Bus b;
            Port u(b, 23);
            assert(!u.initFifo(115200,false));
            uint8_t x = 0;
            if (cached) {
                b.rx = {4, 0xff, 0};
                assert(u.readBytes(&x,1) && x == 4 && b.rx.empty() && u.pendingRx());
                assert(!u.changeRate(fc48.data(),fc48.size(),pause3) && !b.start);
            }
            b.r[kSIrqStatus/4] = irq | kSIrqCancelDone;
            assert(u.pendingRx() && u.pendingRx() && !u.readBytes(&x,1));
            assert(!u.ready() && (u.rxErrors() & irq) && b.read(kSIrqStatus) == kSIrqCancelDone);
            assert(!u.writeBytes(&x,1) && !b.start && u.stopFifo());
        }
    }
}

// Never expose synthetic bytes to a real client. Drain a wake/sleep pair
// in the gap between clients with the actual resident executor and UART.
void resident() {
    TtyLink link{
        [](bool){}, []{return false;}, []{return 0u;}, []{return 0u;},
        [](unsigned,uint8_t *,unsigned){assert(false);return 0u;},
        [](unsigned,const uint8_t *,unsigned){assert(false);return 0u;},
        [](unsigned){return true;},
        [](bool *active,unsigned *drained,bool *stopping){
            *active = false; *drained = 0; *stopping = true; return 0u;
        }
    };
    for (auto mode : {None, PopIrq, Stalled, TxError, RxFaultAtTxDone}) {
        Bus b;
        Port port(b, 23);
        assert(!port.initFifo(115200,false,true) && !port.startRx());
        unsigned event = 0;
        Wcn6855BtDriver<Port> driver(port);
        assert(driver.setOperatingBaud(pause3,event) == BtStatus::Ok && event && !port.pendingRx());
        assert(port.baud() == 3000000 && b.tx == fc48 && b.start == 1);
        b.fault = mode;
        b.rx = {0xfd,0xfe};
        PowerRequest power;
        power.tty = &link;
        power.streamClock = []{return uint64_t(0);};
        assert(power.claim() && power.arm() && power.begin(false));
        const char *rc = holdPower(power,port,LocalInfo{},[](unsigned){assert(false);});
        // A fault concurrent with CMD_DONE must fail this write, before the
        // cached sleep indication can be mistaken for the failing operation.
        if (mode == RxFaultAtTxDone) {
            assert(!strcmp(rc,"core-gap-tx") && port.rxErrors() == overrun);
            assert(b.pops == 3 && b.tx.back() == 0xfc);
        }
        assert(!strcmp(rc,mode == None ? "power-ok" : mode == PopIrq ? "core-gap" : "core-gap-tx"));
        assert(b.start == (mode == PopIrq ? 1u : 2u) && b.tx.size() == 4 + b.start);
        if (mode != PopIrq) assert(b.tx.back() == 0xfc);
        if (mode == PopIrq) assert(port.rxErrors() == overrun);
        if (mode == None) assert(!port.pendingRx() && power.metrics.ack == 1);
        else assert(!port.ready() && !port.writeBytes(fc48.data(),fc48.size()));
        assert(port.stopFifo());
    }
}
// Keep polling RX and checking the live TTY across both kinds of silence.
// Inject one byte after the last empty sample, then cross the client boundary.
struct IdleRig {
    enum Scenario { Audio, Overrun, Malformed, Cancel, BadDepth, LateWake, LateFault };
    struct CountBus : Bus {
        enum class Edge { None, Wake, Fault };
        unsigned fifo = 0, irq = 0;
        Edge inject = Edge::None;
        uint32_t read(unsigned off) {
            fifo += off == kRxFifoStatus;
            irq += off == kSIrqStatus;
            const auto value = Bus::read(off);
            // The status read has sampled an empty FIFO. The next status
            // read must still catch a line fault, and the next poll a byte.
            if (off == kRxFifoStatus && inject != Edge::None) {
                assert(!value);
                if (inject == Edge::Wake) rx = {0xfd};
                else r[kSIrqStatus/4] |= overrun;
                inject = Edge::None;
            }
            return value;
        }
    } bus;
    static inline IdleRig *s;
    PowerRequest power;
    unsigned ms = 0, pending = 0, snapshots = 0;
    bool active = false, stopping = false;
    unsigned gen = 0;
    Bytes tx, got;
    const Bytes audio{3,1,0,3,0xfc,0xfd,0xfe, 5,1,0,3,0,0xfe,0xfd,0xfc};
    TtyLink link{
        [](bool){}, []{return s->active;}, []{return s->gen;},
        []{++s->pending;return unsigned(s->tx.size());},
        [](unsigned g,uint8_t *p,unsigned n){
            assert(g == 1 && s->active && n >= s->tx.size() && !s->tx.empty());
            const unsigned count = unsigned(s->tx.size());
            memcpy(p,s->tx.data(),count);
            s->tx.clear();
            return count;
        },
        [](unsigned g,const uint8_t *p,unsigned n){
            assert(g == 1 && s->active);
            s->got.insert(s->got.end(),p,p+n);
            return n;
        },
        [](unsigned g){return g == 1 && s->stopping;},
        [](bool *a,unsigned *d,bool *stop){
            ++s->snapshots;
            *a = s->active; *d = s->stopping ? 1 : 0; *stop = s->stopping;
            return s->gen;
        }
    };
    Scenario scenario = Audio;
    void tick(unsigned delay) {
        ++ms;
        assert(delay == 1 && ms <= 2005);
        if (ms == 1000) {
            assert(bus.fifo == 1000 && bus.irq == 1000 && snapshots == 1000 && !pending);
            bus.rx = {0xfd};
        } else if (ms == 1001) {
            assert(bus.tx == Bytes{0xfc} && bus.rx.empty() && got.empty());
            active = true;
            gen = 1;
        } else if (ms == 1002) {
            // Exclude the handover, which samples RX in both paths.
            bus.fifo = bus.irq = pending = snapshots = 0;
        } else if (ms == 2002) {
            assert(bus.fifo == 1000 && bus.irq == 1000 && pending == 1000 && !snapshots);
            if (scenario == Overrun) bus.r[kSIrqStatus/4] = overrun;
            else if (scenario == Malformed) bus.rx = {0xff};
            else if (scenario == Cancel) power.stop();
            else if (scenario == BadDepth) bus.rx.assign(129,0xfd); // invalid 33-word report
            else if (scenario == LateWake) bus.inject = CountBus::Edge::Wake;
            else if (scenario == LateFault) bus.inject = CountBus::Edge::Fault;
            else tx = audio; // TX alone after a cached, clean boundary.
        } else if (scenario == LateWake && ms > 2002) {
            assert(bus.inject == CountBus::Edge::None && got.empty());
            if (ms == 2003) {
                assert(bus.tx == Bytes{0xfc} && bus.rx == Bytes{0xfd});
            } else {
                assert(ms == 2004 && bus.tx == Bytes({0xfc,0xfc}) && bus.rx.empty());
                active = false;
                stopping = true;
            }
        } else if (ms == 2003) {
            assert(scenario == Audio && tx.empty() && bus.tx.size() == 8);
            bus.rx = {0xfd};
        } else if (ms == 2004) {
            Bytes want{0xfc};
            want.insert(want.end(),audio.begin(),audio.end());
            want.push_back(0xfc);
            assert(bus.tx == want && bus.rx.empty() && got.empty());
            bus.rx = audio;
            bus.rx.insert(bus.rx.end(),{3,1,0,109});
            bus.rx.resize(128,0xfd); // exactly 32 packed words, no extra IBS
        } else if (ms == 2005) {
            Bytes want = audio;
            want.insert(want.end(),{3,1,0,109});
            want.resize(128,0xfd);
            assert(got == want && bus.rx.empty() && bus.tx.size() == audio.size()+2);
            active = false;
            stopping = true;
        }
    }
    void run(Scenario mode) {
        s = this;
        scenario = mode;
        GeniUart2Transport<CountBus> port(bus,23);
        assert(!port.initFifo(115200,false,true) && !port.startRx());
        unsigned event = 0;
        Wcn6855BtDriver<decltype(port)> driver(port);
        assert(driver.setOperatingBaud(pause3,event) == BtStatus::Ok && event);
        assert(port.baud() == 3000000 && port.info().rxFifoDepth == 32);
        assert(bus.read(kRxRfrWatermark) == 20 && !bus.read(kSeIrqEn) &&
               !bus.read(kMIrqEn) && !bus.read(kSIrqEn));
        bus.tx.clear();
        bus.fifo = bus.irq = 0;
        power.tty = &link;
        power.streamClock = []{return uint64_t(s->ms);};
        assert(power.claim() && power.arm() && power.begin(false));
        const char *rc = holdPower(power,port,LocalInfo{},[](unsigned n){s->tick(n);});
        if (mode == Audio || mode == LateWake) {
            assert(!strcmp(rc,"power-ok") && ms == (mode == Audio ? 2005u : 2004u) && power.metrics.ack == 2);
        } else {
            const char *why = mode == Cancel ? "core-cancel" :
                              mode == Malformed ? "core-frame" : "core-rx";
            assert(ms == 2002 && !strcmp(rc,why) && got.empty() && bus.tx == Bytes{0xfc});
            assert(port.rxErrors() == (mode == Overrun || mode == LateFault ? overrun : 0u));
            if (mode == BadDepth) assert(!port.ready() && bus.rx.size() == 129);
        }
        assert(port.stopFifo());
    }
};
} // namespace

int main() {
    ownership();
    rateAndFaults();
    resident();
    for (auto mode : {IdleRig::Audio, IdleRig::Overrun, IdleRig::Malformed, IdleRig::Cancel,
                      IdleRig::BadDepth, IdleRig::LateWake, IdleRig::LateFault})
        IdleRig{}.run(mode);
    std::puts("PASS 1000 gap + 1000 open polls, wake/fault after FIFO sample, full SCO/ISO FIFO, bad depth, overrun, malformed H4 and cancellation");
    std::puts("PASS managed ownership, exact clocks, 11 switch failures, cached IRQs, RX fault at TX completion and real qbt gap");
}
