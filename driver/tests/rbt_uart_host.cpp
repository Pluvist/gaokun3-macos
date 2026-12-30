// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "rbt_bus.h"
#include "GaokunBtQca.h"
#include <cstring>

using namespace rbt;

#ifndef RBT_BASELINE
// Script arrivals on a wrapping 32-bit bus clock. The real transport owns
// the wait budget, FIFO snapshots and cached tail. No wall-clock sleeps.
struct WaitBus : Bus {
    static constexpr uint32_t epoch = UINT32_MAX - 12u;
    uint32_t first = 0, second = 0;
    unsigned delays = 0;
    bool active = false;
    WaitBus() { us = epoch; }
    uint32_t elapsed() const { return uint32_t(us - epoch); }
    void delayUs(unsigned step) {
        ++delays;
        assert(step && step <= 10 && delays <= 9000);
        Bus::delayUs(step);
        if (first && elapsed() >= first) { rx.push_back(0x31); first = 0; }
        if (second && elapsed() >= second) { rx.push_back(0x72); second = 0; }
    }
    uint32_t read(uint32_t reg) {
        assert(polls < 10000); // also catch a tight poll loop without delays
        if (reg == kStatus) return active ? kStatusSActive : 0u;
        return Bus::read(reg);
    }
    void write(uint32_t reg, uint32_t word) {
        if (reg == kSCmd0 && word == kCmdStartRx) active = true;
        if (reg == kSCmdCtrl && word == kCmdCancel) active = false;
        Bus::write(reg, word);
    }
};
using WaitPort = GeniUart2Transport<WaitBus>;

static void checkWaits() {
    uint8_t out[2]{};
    for (unsigned limit : {0u, 1u, 9u, 10u, 11u, 23u, 5000u, 20000u, 30000u, 90000u}) {
        WaitBus b;
        WaitPort port(b, limit);
        assert(!port.initFifo(115200, false));
        const unsigned before = b.polls;
        assert(!port.readBytes(out, 1) && port.ready());
        assert(b.elapsed() == limit && b.delays == (limit + 9) / 10);
        assert(b.polls - before == b.delays + 1 && !b.fifoReads);
        b.rx = {0x81};
        assert(port.readBytes(out, 1) && out[0] == 0x81 && b.elapsed() == limit);
    }
    for (unsigned limit : {23u, UINT32_MAX}) {
        WaitBus b;
        WaitPort port(b, limit);
        assert(!port.initFifo(115200, false));
        // Two consecutive gaps. With a 23 us budget each arrival is on
        // the final poll. With the maximum budget, stop on early progress.
        b.first = 23;
        b.second = 46;
        assert(port.readBytes(out, 2) && out[0] == 0x31 && out[1] == 0x72);
        assert(b.elapsed() == (limit == 23 ? 46u : 50u) && b.us < WaitBus::epoch);
    }
    WaitBus late;
    WaitPort port(late, 23);
    assert(!port.initFifo(115200, false));
    const unsigned before = late.polls;
    for (unsigned i = 0; i < 1024; ++i) {
        size_t n = 1;
        assert(port.readAvailable(out, 1, n) && !n && port.ready());
    }
    assert(late.polls == before + 1024 && !late.delays && !late.fifoReads);
    late.first = 23;
    late.second = 47;
    assert(!port.readBytes(out, 2) && !port.ready() && late.elapsed() == 46);
    late.delayUs(1);
    assert(!port.readBytes(out, 1) && late.fifoReads == 1);
    assert(port.stopFifo() && !late.active);
    const char *error = port.initFifo(115200, false);
    assert(error && !std::strcmp(error, "fifo-not-empty") && !late.active);
    std::puts("UART idle budgets, deadline arrivals, clock wrap and partial timeout passed");
}

static void checkBacklogRecovery() {
    WaitBus b;
    WaitPort port(b, 23);
    assert(!port.initFifo(115200, false));
    Bytes out(133);
    for (unsigned i = 0; i < out.size(); ++i) b.rx.push_back(uint8_t(i));
    assert(port.readBytes(out.data(), 1) && port.pendingRx());
    const unsigned before = b.polls;
    size_t n = 0;
    assert(port.readAvailable(out.data() + 1, out.size() - 1, n));
    assert(n == 3 + 64 && b.polls == before + 1 && b.fifoReads == 17);
    assert(port.readBytes(out.data() + 1 + n, out.size() - 1 - n));
    assert(out == b.rx && !b.delays && !port.pendingRx());

    // A fault on the pop leaves three suspect bytes in the software cache.
    b.rx.insert(b.rx.end(), {1, 2, 3, 4});
    b.faultOnPop = true;
    assert(!port.readAvailable(out.data(), 1, n) && !n && !port.ready() && port.rxErrors());
    assert(!port.readBytes(out.data(), 1));
    const char *error = port.initFifo(115200, false);
    assert(error && !std::strcmp(error, "rx-owned"));
    b.faultOnPop = false;
    assert(port.stopFifo() && !port.initFifo(115200, false) && !port.rxErrors());
    b.rx.push_back(0xa7);
    assert(port.readBytes(out.data(), 1) && out[0] == 0xa7 && !port.pendingRx() && !b.delays);
    std::puts("UART cached tail plus full snapshot, fault and same-port recovery passed");
}

// The first word spans the H4 indicator, header and one payload byte.
// A valid-looking suffix and a line fault can appear on the same final poll.
struct ResetBus : WaitBus {
    uint32_t fault = 0;
    void write(uint32_t reg, uint32_t word) {
        WaitBus::write(reg, word);
        if (reg == kTxFifo0 && !left) rx = {4, 14, 4, 1};
    }
    void delayUs(unsigned step) {
        WaitBus::delayUs(step);
        if (elapsed() == 23) {
            rx.insert(rx.end(), {3, 12, 0});
            rxError = fault;
        }
    }
};

static void checkResetDeadline() {
    for (uint32_t fault : {0u, 1u << 25, UINT32_MAX}) {
        ResetBus b;
        b.fault = fault;
        GeniUart2Transport<ResetBus> port(b, 23);
        assert(!port.initFifo(115200, false));
        Wcn6855BtDriver<decltype(port)> driver(port);
        const auto result = driver.hciReset();
        assert(b.elapsed() == 23 && b.rx.size() == 7 && b.tx == Bytes({1, 3, 12, 0}));
        if (!fault) {
            assert(result == BtStatus::Ok && port.ready() && !port.pendingRx());
            assert(b.head == 7 && b.fifoReads == 2);
        } else {
            assert(result == BtStatus::UartError && !port.ready() && port.rxErrors() == fault);
            assert(b.head == 4 && b.fifoReads == 1); // reject before popping suspect data
            assert(b.rxError == (fault == UINT32_MAX ? fault : 0u));
            assert(driver.hciReset() == BtStatus::UartError);
        }
        assert(b.starts == 1);
    }
    std::puts("UART HCI reset deadline: clean tail, RX fault and unreadable IRQ passed");
}
#endif

int main() {
    uint8_t x = 0;
    Bus idle;
    Uart rx(idle);
    assert(!rx.initFifo());
#ifdef RBT_BASELINE
    assert(!rx.readBytes(&x, 1) && rx.ready());
    assert(idle.us == 20000 && idle.polls == 2001);
#else
    size_t n = 99;
    assert(rx.readAvailable(&x, 1, n) && n == 0 && rx.ready());
    assert(!idle.us && idle.polls == 1);
#endif
    unsigned cacheSuccess = 0, started = 0;
    for (uint32_t fault : {1u << 9, 1u << 10, 1u << 11, 1u << 12, 1u << 24, 1u << 25, UINT32_MAX}) {
        Bus a;
        Uart u(a);
        assert(!u.initFifo());
        a.rx = {4, 14, 1, 0};
        assert(u.readBytes(&x, 1) && x == 4 && a.fifoReads == 1);
        a.rxError = fault;
        uint8_t tail[3];
        cacheSuccess += u.readBytes(tail, sizeof(tail));
        assert(a.fifoReads == 1);
        Bus b;
        Uart port(b, 11);
        assert(!port.initFifo());
        b.rxError = fault;
        Wcn6855BtDriver<Uart> driver(port);
        assert(driver.hciReset() == BtStatus::UartError);
        started += b.starts;
#ifndef RBT_BASELINE
        assert(!port.ready() && !u.ready() && !u.writeBytes(&x, 1));
#endif
    }
    std::printf("idle: %u FIFO polls, %u requested us. RX fault: %u/7 cached reads succeeded, "
                "%u/7 H4 TX commands started\n", idle.polls, idle.us, cacheSuccess, started);
#ifdef RBT_BASELINE
    assert(cacheSuccess == 7 && started == 7);
#else
    assert(!cacheSuccess && !started);
    checkWaits();
    checkBacklogRecovery();
    checkResetDeadline();
    unsigned cases = 0;
    for (unsigned len = 1; len <= 260; ++len) {
        for (unsigned cap = 1; cap <= 65; ++cap) {
            Bus b;
            Uart port(b);
            assert(!port.initFifo());
            for (unsigned i = 0; i < len; ++i) b.rx.push_back(uint8_t(i * 17u));
            Bytes out(len);
            size_t done = 0;
            while (done != len) {
                const unsigned reads = b.fifoReads, polls = b.polls;
                assert(port.readAvailable(nullptr, 0, n) && !n && reads == b.fifoReads && polls == b.polls);
                assert(!port.readAvailable(nullptr, 1, n) && !n && port.ready());
                const size_t room = len - done < cap ? len - done : cap;
                assert(port.readAvailable(&out[done], room, n) && n > 0 && n <= room);
                assert(!b.us && b.polls - polls <= 1 && b.fifoReads - reads <= 16);
                done += n;
            }
            assert(out == b.rx && port.readAvailable(&x, 1, n) && !n);
            ++cases;
        }
    }
    Bus bad;
    Uart port(bad);
    assert(!port.initFifo());
    bad.rx = {0xfc};
    bad.faultOnPop = true;
    assert(!port.readAvailable(&x, 1, n) && n == 0 && !port.ready());
    std::printf("one-snapshot prefix cases: %u passed\n", cases);
#endif
}
