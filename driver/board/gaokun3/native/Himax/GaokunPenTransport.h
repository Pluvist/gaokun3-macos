// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stddef.h>
#include <stdint.h>

// THPB (HIMX0002), EGoTouchRev 6365e32 docs/linux_port_status.md sections
// 3-5 and Kernel/himax-thp/{gaokun3-thp-slave.dtso,himax-thp.c}.
// linux-gaokun 1ddd1bf sc8280xp-huawei-gaokun3.dts only enables THPA.
// Its .dts.bak agrees on SPI20 CS0 and pins but uses a level interrupt.
// Require a single falling edge per frame as in the tested THPB overlay.
//
// Dormant until a platform owner can independently claim QUP2 SE4 (SP21,
// 0x890000), validate power, clocks, GPIO87-90 mux, mode 0, CS0, and
// receive GPIO39 falling edges. The panel and both ICs must already be
// streaming in SPI mode (GPIO174 sampled low at reload, shared GPIO99
// reset owned by THPA). A failed read can leave GPIO39 low, so the owner
// also needs a validated recovery path before enabling this worker.
// The ID at 0x900000d0 is supplied by that owner. Reading it via AHB would
// itself require writes. Both chips share this ID, so it cannot select a bus.
// No native SPI20 backend, cascade bring-up, IRQ/recovery or HID routing
// is installed here. USB IF0 pressure gives no authority to access SPI20.
namespace gkpen::spi20 {

inline constexpr unsigned wireBytes = 3 + 336;
inline constexpr uint8_t readEvent[wireBytes] = {0xf5, 0x30, 0x00};

// Cached by the independent owner. Retire the nonzero generation on any
// unbind, loss of ownership, panel stop, reconfiguration or peer reset.
struct Peer {
    uint64_t generation = 0;
    uint32_t chipId = 0, clockHz = 0;
    unsigned bus = 0, cs = ~0U, mode = ~0U;
    bool acquired = false, cascadeReady = false;

    uint32_t validatedHz(uint64_t expected) const {
        if (!acquired || !cascadeReady || !expected || generation != expected ||
            bus != 20 || cs != 0 || mode != 0 || chipId != 0x83121a00U ||
            clockHz > 12000000) return 0;
        return clockHz;
    }
};

struct Edge {
    uint64_t generation = 0; // zero if no pending edge
    uint64_t irqUs = 0, deadlineUs = 0; // same monotonic clock as nowUs()
};

struct Completion {
    enum Code : uint8_t { Fault, BusyBeforeStart, Done };
    Code code = Fault;
    size_t bytes = 0; // preserve the backend count until the exact length check
};

struct Read {
    enum Status : uint8_t { NoEdge, PeerUnavailable, Expired, Busy, IoError, BadLength, Complete };
    Status status = NoEdge;
    const uint8_t *wire = nullptr;
    uint64_t irqUs = 0, generation = 0; // capture identity, even if delivery is deferred
};

// Single serialized worker. takeEdge() consumes one latched event without
// waiting or touching hardware. peer() snapshots the cached lease. transfer()
// must pin and recheck that generation at submission, enforce the absolute
// deadline and finish synchronously under one CS assertion. nowUs() must
// use a monotonic clock with microsecond resolution. BusyBeforeStart
// guarantees no clocks issued. Even a partial event-stack read can consume
// the frame, so never retry an ambiguous result or probe just the header.
//
// Keep rx in owner storage. Only Complete exposes the 339 raw bytes until
// storage reuse. Reject retired generations before consuming queued data.
// The first three RX bytes are opaque.
// Payload validation and pen semantics belong to the frame parser.
template<class Reader>
[[nodiscard]] Read readFrame(Reader &reader, uint8_t (&rx)[wireBytes]) {
    const Edge edge = reader.takeEdge();
    if (!edge.generation) return {Read::NoEdge};
    const uint32_t hz = reader.peer().validatedHz(edge.generation);
    if (!hz) return {Read::PeerUnavailable};
    // At 12 MHz even an ideal full-duplex transfer needs 226 us.
    const unsigned wireUs = (wireBytes * 8000000U + hz - 1) / hz;
    uint64_t lastUs = edge.irqUs;
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        const uint64_t start = reader.nowUs();
        if (start < lastUs || start >= edge.deadlineUs || edge.deadlineUs - start < wireUs)
            return {Read::Expired};

        const Completion io = reader.transfer(edge.generation, readEvent, rx, wireBytes,
                                              edge.deadlineUs);
        lastUs = reader.nowUs();
        if (reader.peer().validatedHz(edge.generation) != hz) return {Read::PeerUnavailable};
        if (lastUs < start || lastUs > edge.deadlineUs) return {Read::Expired};
        if (io.code == Completion::BusyBeforeStart && !io.bytes) continue;
        if (io.code != Completion::Done) return {Read::IoError};
        if (io.bytes != wireBytes) return {Read::BadLength};
        // A cached completion can leave a checksum-valid previous frame
        // in rx. Allow one microsecond for quantization of the endpoints.
        if (lastUs - start < wireUs - 1) return {Read::IoError};
        return {Read::Complete, rx, edge.irqUs, edge.generation};
    }
    return {Read::Busy};
}

} // namespace gkpen::spi20
