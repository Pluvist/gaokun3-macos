// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host only. A fresh Bus models external link reset, never a live port.
#include "rbt_bus.h"
#include "GaokunBtIbs.h"
using namespace rbt;
struct Time { uint64_t ms = 0; uint64_t nowMs() const { return ms; } };
using Link = Wcn6855IbsLink<Uart, Time>;
using Tx = Link::Tx;
using Rx = Link::Rx;
constexpr uint8_t command[] = {1, 3, 12, 0};

int main() {
    Bus cold;
    Uart port(cold);
    Wcn6855BtDriver<Uart> bootstrap(port);
    assert(!port.ready() && !cold.starts && !cold.polls && !port.initFifo());
    cold.rx = {4, 14, 4, 1, 3, 12, 0};
    assert(bootstrap.hciReset() == BtStatus::Ok && cold.tx == Bytes({1, 3, 12, 0}));
    assert(cold.head == 7 && !cold.us);
    std::puts("cold bootstrap: one H4 command, zero IBS tokens");

    const Bytes frame{2, 1, 0, 4, 0, 0xfc, 0xfe, 0xfd, 0};
    uint8_t out[16];
    size_t n;
    unsigned faults = 0, recoveries = 0;
    for (size_t cut = 1; cut < frame.size(); ++cut) {
        Bus broken;
        Uart u(broken);
        Time t;
        assert(!u.initFifo());
        Link link(u, t);
        broken.rx.assign(frame.begin(), frame.begin() + cut);
        assert(link.receive(out, sizeof(out), n) == Rx::Progress && n == cut);
        broken.rx.insert(broken.rx.end(), frame.begin() + cut, frame.end());
        broken.faultOnPop = true;
        assert(link.receive(out, sizeof(out), n) == Rx::Failed && !n && !u.ready());
        const auto polls = broken.polls;
        assert(link.transmit(command, 4) == Tx::Failed && !broken.starts);
        assert(link.receive(out, sizeof(out), n) == Rx::Failed && broken.polls == polls);
        ++faults;

        Bus fresh;
        Uart next(fresh);
        assert(!next.initFifo());
        Link recovered(next, t);
        fresh.rx = frame;
        assert(recovered.receive(out, sizeof(out), n) == Rx::Progress && n == frame.size());
        assert(Bytes(out, out + n) == frame && !fresh.starts);
        assert(recovered.transmit(command, 4) == Tx::Waiting && fresh.tx == Bytes({0xfd}));
        fresh.rx.push_back(0xfc);
        assert(recovered.receive(out, sizeof(out), n) == Rx::Progress && !n);
        assert(recovered.transmit(command, 4) == Tx::Sent && fresh.tx == Bytes({0xfd, 1, 3, 12, 0}));
        ++recoveries;
    }
    std::printf("mid-stream faults: %u terminal, fresh-session recoveries: %u\n", faults, recoveries);

    Bus cycles;
    Uart serial(cycles);
    assert(!serial.initFifo());
    Time time{UINT32_MAX - 99ull};
    Link active(serial, time);
    for (unsigned i = 0; i < 1024; ++i) {
        assert(active.transmit(command, 4) == Tx::Waiting && active.delayMs() == 100);
        cycles.rx.insert(cycles.rx.end(), {0xfd, 0xfc, 0xfe});
        assert(active.receive(out, sizeof(out), n) == Rx::Progress && !n);
        assert(active.transmit(command, 4) == Tx::Sent && active.delayMs() == 2000);
        time.ms += 1999;
        assert(active.transmit(nullptr, 0) == Tx::Idle && active.delayMs() == 1);
        ++time.ms;
        assert(active.transmit(nullptr, 0) == Tx::Idle && active.delayMs() == UINT32_MAX);
        const auto polls = cycles.polls, starts = cycles.starts;
        assert(active.transmit(nullptr, 0) == Tx::Idle);
        assert(cycles.polls == polls && cycles.starts == starts && starts == (i + 1) * 4);
        assert(active.ibs().txState == IbsState::Asleep && active.ibs().rxState == IbsState::Asleep);
        assert(Bytes(cycles.tx.end() - 7, cycles.tx.end()) == Bytes({0xfd, 0xfc, 1, 3, 12, 0, 0xfe}));
    }
    assert(active.ibs().wakeAcksRecv == 1024 && active.ibs().sleepIndsRecv == 1024 && !cycles.us);
    std::puts("1024 idle cycles: 1024 wakes, 1024 peer ACK replies, 1024 H4 frames, 1024 sleeps, zero duplicate TX");
}
