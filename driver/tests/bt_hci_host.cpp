// SPDX-License-Identifier: BSD-2-Clause-Patent
// C++17 host test. Synthetic H4 transactions only, no hardware or firmware.
#include "GaokunBtQca.h"
#include "GaokunGeniUart.h"
#include <cassert>
#include <cstdio>
#include <vector>

namespace {
using namespace gaokun::bt;
using Bytes = std::vector<uint8_t>;

struct Uart {
    Bytes input;
    size_t pos = 0;
    std::vector<Bytes> writes;
    bool writeOk = true, baudOk = true;
    uint32_t baud = 115200;

    void queue(const Bytes &data) { input.insert(input.end(), data.begin(), data.end()); }
    bool readBytes(uint8_t *out, size_t n) {
        assert(n);
        if (input.size() - pos < n) return false;
        memcpy(out, input.data() + pos, n);
        pos += n;
        return true;
    }
    bool writeBytes(const uint8_t *in, size_t n) {
        writes.emplace_back(in, in + n);
        return writeOk;
    }
    bool setBaud(uint32_t rate) {
        baud = rate;
        return baudOk;
    }
};
using Driver = Wcn6855BtDriver<Uart>;
const Bytes resetCmd{1, 3, 12, 0};
const Bytes resetOk{4, 14, 4, 1, 3, 12, 0};
const Bytes segmentOk{4, 14, 5, 1, 0, 0xfc, 0, 0x1e};

// Documented FC00/19 reply from UniXNU/QcaBluetooth 2e10ce0cb32
// tests/runtime.c. This is a protocol fixture, not a board capture.
const Bytes versionOk{4, 14, 18, 1, 0, 0xfc, 0, 0x19, 0, 0x21, 0, 0, 0,
                      0x34, 0x12, 0, 2, 0, 2, 0x0c, 0x40};

// Only emulate the GENI register bus. The real FIFO transport owns all
// byte packing, unaligned reads, clock selection and polling.
struct Bus {
    Bytes rx, tx;
    size_t pos = 0;
    uint32_t remaining = 0;
    bool setRootClock(uint32_t rate, uint32_t &hz) { hz = rate * 16; return true; }
    void delayUs(unsigned) {}
    void write(uint32_t reg, uint32_t word) {
        using namespace geni_uart;
        if (reg == kTxTransLen) remaining = word;
        if (reg == kTxFifo0) {
            for (unsigned i = 0; i < 4 && remaining; ++i, --remaining)
                tx.push_back(uint8_t(word >> (8 * i)));
        }
    }
    uint32_t read(uint32_t reg) {
        using namespace geni_uart;
        if (reg == kFwRevRo) return 2U << 8;
        if (reg == kSeHwParam0 || reg == kSeHwParam1) return (32U << 24) | (16U << 16);
        if (reg == kMIrqStatus) return remaining ? 0U : kMIrqCmdDone;
        if (reg == kRxFifoStatus) {
            const auto bytes = uint32_t(rx.size() - pos);
            return kRxFifoLast | ((bytes % 4) << 28) | ((bytes + 3) / 4);
        }
        if (reg != kRxFifo0) return 0;
        assert(pos < rx.size());
        uint32_t word = 0;
        for (unsigned i = 0; i < 4 && pos < rx.size(); ++i)
            word |= uint32_t(rx[pos++]) << (8 * i);
        return word;
    }
};

void fifo() {
    Bus b;
    GeniUart2Transport<Bus> uart(b, 64);
    assert(!uart.initFifo());
    Wcn6855BtDriver<decltype(uart)> d(uart);
    // Simultaneous wake, delayed baud report and an unaligned version event.
    b.rx = {0xfd, 0xfc, 4, 14, 4, 1, 0x48, 0xfc, 0};
    b.rx.insert(b.rx.end(), versionOk.begin(), versionOk.end());
    d.ibs().enterTxSleep();
    assert(d.setOperatingBaud(3200000, 17) == BtStatus::Ok && uart.baud() == 3200000);
    QcaSocVersion v;
    assert(d.probeSocVersion(v) == BtStatus::Ok && v.productId == 0x21 &&
           v.patchVer == 0x1234 && v.romVer == 0x200 && v.socId == 0x400c0200);
    assert(b.tx == Bytes({0xfd, 0xfc, 1, 0x48, 0xfc, 1, 17, 1, 0, 0xfc, 1, 0x19}));
    assert(b.pos == b.rx.size());
    for (unsigned i = 0; i < 64; ++i) b.rx.push_back(uint8_t(i));
    for (unsigned i = 0; i < 64; ++i) {
        uint8_t byte = 0;
        assert(uart.readBytes(&byte, 1) && byte == i);
    }
}

void failedStream() {
    for (size_t n = 0; n < versionOk.size(); ++n) {
        Uart u;
        Driver d(u);
        u.input.assign(versionOk.begin(), versionOk.begin() + n);
        QcaSocVersion v{1, 2, 3, 4};
        assert(d.probeSocVersion(v) == BtStatus::UartError);
        assert(!v.productId && !v.patchVer && !v.romVer && !v.socId);
        u.queue(versionOk);
        assert(d.probeSocVersion(v) == BtStatus::UartError && u.writes.size() == 1);
    }
    Uart u;
    Driver d(u);
    u.queue({4, 0x10, 1, 0xfd}); // Hardware Error followed by a stale success
    u.queue(resetOk);
    assert(d.hciReset() == BtStatus::ResetFailed);
    assert(d.hciReset() == BtStatus::UartError && u.writes.size() == 1 && u.pos == 4);
}

void wake() {
    Uart u;
    Driver d(u);
    assert(d.ibs().enterTxSleep() == 0xfe);
    assert(d.hciReset() == BtStatus::UartError);
    assert(d.hciReset() == BtStatus::UartError);
    assert((u.writes == std::vector<Bytes>{{0xfd}, {0xfd}}));
    u.queue({0xfe, 0xfd, 0xfc, 0xfd});
    u.queue(resetOk);
    assert(d.hciReset() == BtStatus::Ok);
    assert((u.writes == std::vector<Bytes>{{0xfd}, {0xfd}, {0xfd}, {0xfc}, resetCmd, {0xfc}}));
    assert(d.ibs().wakeAcksRecv == 1 && d.ibs().sleepIndsRecv == 1);
    assert(d.ibs().txState == IbsState::Awake && d.ibs().rxState == IbsState::Awake);

    Uart fail;
    Driver f(fail);
    f.ibs().enterTxSleep();
    fail.writeOk = false;
    assert(f.hciReset() == BtStatus::UartError);
    fail.writeOk = true;
    fail.queue(Bytes(32, 0xfe));
    assert(f.hciReset() == BtStatus::UartError);
    assert((fail.writes == std::vector<Bytes>{{0xfd}, {0xfd}}));
    assert(fail.pos > 0 && fail.pos < fail.input.size());
}

void completions() {
    Uart u;
    Driver d(u);
    // IBS-valued bytes inside an event are data. Even invalid events must
    // be consumed in full before the next command can start.
    u.queue({4, 0xff, 3, 0xfd, 0xfc, 0xfe});
    u.queue({4, 14, 5, 1, 3, 12, 0, 0});
    u.queue({4, 14, 4, 1, 3, 12, 1});
    u.queue({4, 14, 4, 1, 9, 16, 0});
    u.queue(resetOk);
    for (unsigned i = 0; i < 4; ++i) assert(d.hciReset() == BtStatus::ResetFailed);
    assert(d.hciReset() == BtStatus::Ok);
    assert(u.pos == u.input.size() && u.writes.size() == 5);
    assert(d.ibs().sleepIndsRecv == 0);

    QcaSocVersion v;
    u.queue({4, 14, 18, 1, 0, 0xfc, 0, 0x19, 0, 0xfe, 0xfd, 0xfc, 0, 0x34, 0x12,
             0, 2, 0x11, 0x22, 0x33, 0x44});
    assert(d.probeSocVersion(v) == BtStatus::Ok);
    assert(u.writes.back() == Bytes({1, 0, 0xfc, 1, 0x19}));
    assert(v.productId == 0xfcfdfe && v.patchVer == 0x1234 &&
           v.romVer == 0x200 && v.socId == 0x44332211);
    u.queue(segmentOk);
    assert(d.probeSocVersion(v) == BtStatus::BadResponse);
    assert(!v.productId && !v.patchVer && !v.romVer && !v.socId);
    u.queue({4, 14, 18, 1});
    assert(d.probeSocVersion(v) == BtStatus::UartError);
    const auto writes = u.writes.size();
    u.queue(resetOk);
    assert(d.hciReset() == BtStatus::UartError && writes == u.writes.size());
}

void speed() {
    for (bool late : {false, true}) {
        Uart u;
        Driver d(u);
        assert(d.setOperatingBaud(3200000, 14) == BtStatus::InvalidArg);
        assert(d.setOperatingBaud(0, 0) == BtStatus::InvalidArg);
        assert(u.writes.empty());
        assert(d.setOperatingBaud(3200000, 17) == BtStatus::Ok);
        assert(u.writes.back() == Bytes({1, 0x48, 0xfc, 1, 17}) && u.baud == 3200000);
        if (late) u.queue({4, 14, 4, 1, 0x48, 0xfc, 0});
        u.queue(resetOk);
        assert(d.hciReset() == BtStatus::Ok && u.pos == u.input.size());
    }
    Uart u;
    Driver d(u);
    u.baudOk = false;
    assert(d.setOperatingBaud(3000000, 14) == BtStatus::BaudSwitchFailed);
    assert(d.hciReset() == BtStatus::UartError && u.writes.size() == 1);
    Uart error;
    Driver e(error);
    assert(e.setOperatingBaud(3000000, 14) == BtStatus::Ok);
    error.queue({4, 14, 4, 1, 0x48, 0xfc, 1});
    assert(e.hciReset() == BtStatus::BaudSwitchFailed);
}

Bytes image(size_t size, uint8_t type, uint8_t mode) {
    Bytes b(size, 0xfd);
    b[0] = type;
    b[1] = uint8_t(size - 4);
    b[2] = uint8_t((size - 4) >> 8);
    b[3] = 0;
    b[14] = mode;
    return b;
}

void download() {
    for (uint8_t mode : {0, 1, 2, 3}) {
        for (size_t size : {242, 243, 244, 486, 487}) {
            Uart u;
            Driver d(u);
            const Bytes b = image(size, 1, mode);
            const size_t segments = (size + 242) / 243;
            const size_t replies = mode == 1 || mode == 3 ? 1 : segments;
            for (size_t i = 0; i < replies; ++i) u.queue(segmentOk);
            uint32_t count = 0;
            assert(d.downloadTlvImage(b.data(), b.size(), count) == BtStatus::Ok);
            assert(count == segments && u.writes.size() == segments && u.pos == u.input.size());
            Bytes actual;
            for (const auto &p : u.writes) {
                assert(p.size() > 6 && p.size() <= 249);
                assert(p[0] == 1 && p[1] == 0 && p[2] == 0xfc && p[3] == p.size() - 4);
                assert(p[4] == 0x1e && p[5] == p.size() - 6);
                actual.insert(actual.end(), p.begin() + 6, p.end());
            }
            assert(actual == b);
        }
    }
    Uart u;
    Driver d(u);
    uint32_t count = 99;
    auto b = image(244, 1, 4);
    assert(d.downloadTlvImage(b.data(), b.size(), count) == BtStatus::InvalidArg);
    assert(d.downloadTlvImage(b.data(), 14, count) == BtStatus::InvalidArg);
    b = image(27, 1, 0);
    assert(d.downloadTlvImage(b.data(), b.size(), count) == BtStatus::InvalidArg);
    b = image(28, 4, 0);
    b[4] = 2;
    b[5] = 21; // only 20 bytes left in this NVM container
    b[6] = b[7] = 0;
    assert(d.downloadTlvImage(b.data(), b.size(), count) == BtStatus::InvalidArg);
    assert(!count && u.writes.empty());
    b[5] = 20;
    Uart wrapped;
    Driver nvm(wrapped);
    wrapped.queue(segmentOk);
    assert(nvm.downloadTlvImage(b.data(), b.size(), count) == BtStatus::Ok && count == 1);
    b = image(244, 2, 3); // NVM ignores the patch's download-mode offset.
    u.queue(segmentOk);
    u.queue({4, 14, 5, 1, 0, 0xfc, 1, 0x1e});
    assert(d.downloadTlvImage(b.data(), b.size(), count) == BtStatus::FirmwareRejected);
    assert(count == 1 && u.writes.size() == 2);
    u.queue({4, 0xff, 2, 4, 0});
    assert(d.downloadTlvImage(b.data(), b.size(), count) == BtStatus::FirmwareRejected);
    assert(!count && u.writes.size() == 3);
    b = image(486, 1, 3);
    assert(d.downloadTlvImage(b.data(), b.size(), count) == BtStatus::UartError);
    assert(count == 1 && u.writes.size() == 5);
}

void hidp() {
    Bytes packet{2, 1, 0x20, 8, 0, 4, 0, 0x41, 0, 0xa1, 0xfc, 0xfd, 0xfe};
    const uint8_t *report = nullptr;
    size_t n = 0;
    const auto parse = [&]() {
        return Driver::extractHidpInputReport(packet.data(), packet.size(), 0x41, report, n);
    };
    assert(parse() && report == &packet[10] && n == 3);
    for (uint8_t flags : {0x10, 0x30, 0x60, 0xa0}) {
        packet[2] = flags;
        assert(!parse() && !report && !n);
    }
    packet[2] = 0x20;
    packet[5] = 3;
    assert(!parse());
    packet[5] = 4;
    packet.push_back(0);
    assert(!parse());
}
} // namespace

int main() {
    fifo();
    failedStream();
    wake();
    completions();
    speed();
    download();
    hidp();
    std::puts("bt_hci_host: ok");
}
