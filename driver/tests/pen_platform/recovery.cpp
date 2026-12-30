// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synthetic frames, pressure and proof follow the upstream pen_pipeline_host
// fixture. Reuse the actual upstream FIFO simulator and both production headers.
#define PEN_CHAIN_FIFO
#include "pstream_host.cpp"
#include "GaokunPenGeniLease.h"
#include "GaokunPenIf1.h"
#include "GaokunPenPipeline.h"

namespace {
using namespace gkpen;
struct RejectLift {
    unsigned remaining = 0, refused = 0, down = 0, lifted = 0;
    bool operator()(const uint8_t *b, unsigned n) {
        assert(n == 8 && b[0] == 1);
        if (b[1] == 3) {
            assert(down == lifted && !remaining);
            ++down;
            return true;
        }
        assert(!b[1] && down == lifted + 1);
        if (remaining) { --remaining; ++refused; return false; }
        ++lifted;
        return true;
    }
};

struct Worker : Fake {
    GeniLease<Worker> gate{*this};
    RejectLift sink;
    PenPipeline<RejectLift> pipe{sink};
    unsigned sequence = 0, delivered = 0, partials = 0;
    uint64_t retired = 0, eventSource = 0;
    bool removing = false;
    // The bulk endpoint and FIFO have independent epochs. Accept only
    // completions from the IF1 binding that belongs to this capture.
    // A positive status never establishes contact or admits a lease.
    void events(uint64_t source, const uint8_t *data, size_t bytes) {
        if (!source || source != eventSource) return;
        const auto batch = PenIf1Batch::parse(data, bytes);
        for (unsigned i = 0; i < batch.count; ++i) {
            const auto &e = batch.events[i];
            if (e.kind != PenIf1Batch::Kind::Connected || e.value) continue;
            eventSource = 0;
            const auto id = live.generation;
            removing = true;
            gate.retire(id);
            removing = false;
            (void)pipe.disconnect(id);
            return;
        }
    }

    void stage(uint64_t id) {
        assert(!pinned);
        const auto start = now + 700;
        static_cast<Fake &>(*this) = Fake{};
        live.generation = fifoGeneration = id;
        now = start;
        edge = {id, now + 100, now + 900};
        memset(bytes, 0, sizeof bytes);
        bytes[3] = 0x5a; bytes[4] = 0xa5;
        bytes[7] = 15; bytes[9] = 26; bytes[173] = bytes[175] = 0xff;
        bytes[91] = 0xa0; bytes[92] = 0x0f;
        unsigned sum = 0;
        for (unsigned i = 7; i < wireBytes; i += 2)
            sum += bytes[i] | (unsigned(bytes[i + 1]) << 8);
        bytes[5] = uint8_t(0u - sum); bytes[6] = uint8_t((0u - sum) >> 8);
        memcpy(rx, bytes, wireBytes); // valid old tail survives a short transfer
    }
    bool admit() {
        const auto id = live.generation;
        // This fixture has no queued work beyond the pin and pending HID lift.
        return gate.admit({id, live.clockHz, true, true, true, true, true, true},
            {retired, id, now, !pinned && !pipe.releasePending(), true, true, true, true, true});
    }
    Edge takeEdge(uint64_t id) {
        assert(id == edge.generation);
        return Fake::takeEdge();
    }
    void quarantine(uint64_t id) {
        assert(pinned != removing && id == live.generation && id > retired && !drops);
        retired = id;
        live.acquired = false;
        ++drops;
    }
    void consume(Peer p, Read r) {
        assert(!pinned && pipe.active() && !pipe.releasePending());
        const auto t = r.irqUs;
        assert(pipe.frame(p.generation, p, r,
            {p.generation, t, {t, ++sequence, 0, false}, true, true, true, true}, now));
        ++delivered;
    }
    Read::Status pump() {
        now = edge.irqUs + 10;
        return gate.service(edge.generation, rx, 500);
    }
    void stroke(uint64_t id) {
        stage(id);
        assert(admit());
        const uint8_t desc[]{6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
        assert(pipe.begin(live, now, {PenPitch::Csot, Hpp3Mode::Raw12, 20000, 15000, true},
                          desc, sizeof desc));
        for (unsigned i = 0; i < 3; ++i) {
            stage(id);
            if (i == 2) {
                const uint8_t report[]{0x55,7,13,0,0,0,0,0,0,255,15};
                assert(pipe.pressure({id, now, now}, live, report, sizeof report));
            }
            assert(pump() == Read::Complete);
        }
        assert(pipe.writer() && sink.down == sink.lifted + 1);
    }
    void interrupt(bool irq) {
        const unsigned before = delivered;
        if (irq) failPoll = 4;
        else { cut = 1; valid = 2; }
        assert(pump() == Read::IoError && !pinned && drops == 1 && commands == 1);
        assert(received > 0 && received < wireBytes && !memcmp(rx, bytes, wireBytes));
        assert(delivered == before && retired == edge.generation);
        ++partials;
    }
};
} // namespace

// Only synthetic frames. The inactive board driver does not route IF1 here.
static void reconnect(){
    constexpr uint8_t events[]{
        2,0,5,0,2,0x71,0x11,1,0, // unrelated keyboard status
        2,0,7,0,1,0x71,0x11,1,0, // disconnect
        2,0,7,0,1,0x71,0x11,1,1, // immediate reconnect
        2,0,7,0,1,0x2f,0x11,1,1, // tap cannot arm a new stroke
    };
    unsigned cases = 0;
    for(unsigned prefix=0; prefix<=sizeof events; ++prefix) for(unsigned n=0;n<5;++n){
        Worker w;
        w.stroke(7);
        w.eventSource=104;
        w.events(0, events, sizeof events);
        w.events(103, events, sizeof events);
        assert(w.pipe.writer() && !w.retired && w.sink.down==1 && !w.sink.lifted);
        w.sink.remaining=n;
        w.events(104, events, prefix);
        if(prefix<18){
            assert(w.eventSource==104 && w.pipe.writer() && !w.retired);
            w.events(104, events, sizeof events);
        }
        assert(!w.eventSource && w.retired==7 && !w.pipe.active() && !w.pipe.writer());
        w.stage(8);
        w.events(104, events, sizeof events);
        assert(w.gate.service(7,w.rx,500)==Read::NoEdge && w.pending);
        for(unsigned retry=0;retry<n;++retry){
            assert(w.pipe.releasePending() && !w.admit());
            assert(!w.pipe.service(7,w.live,++w.now));
        }
        assert(!w.pipe.releasePending() && w.sink.refused==n && w.sink.lifted==1);
        w.stroke(8);
        w.eventSource=106;
        w.events(104, events, sizeof events);
        const uint8_t stale[]{0x55,7,13,0,0,0,0,0,0,0,0};
        assert(!w.pipe.pressure({7,w.now,w.now},w.live,stale,sizeof stale));
        assert(w.pipe.writer() && w.sink.down==2 && w.sink.lifted==1);
        w.events(106, events, sizeof events);
        assert(!w.pipe.writer() && w.retired==8 && w.sink.lifted==2);
        ++cases;
    }
    printf("%u disconnect/reconnect and short bulk completions passed\n",cases);
}

int main() {
    reconnect();
    unsigned refused = 0, complete = 0, faults = 0;
    for (unsigned n = 1; n <= 8; ++n) for (bool irq : {false, true}) {
        Worker w;
        w.stroke(7);
        w.stage(7);
        w.interrupt(irq);
        w.sink.remaining = n;
        assert(!w.pipe.disconnect(7) && !w.pipe.writer() && w.pipe.releasePending());
        w.stage(8);
        assert(w.gate.service(7, w.rx, 500) == Read::NoEdge && w.pending);
        assert(!w.admit());
        for (unsigned i = 0; i < n; ++i) {
            assert(w.pipe.releasePending() && !w.admit());
            assert(w.gate.service(8, w.rx, 500) == Read::NoEdge && !w.pins && w.pending);
            assert(!w.pipe.service(7, w.live, ++w.now));
        }
        assert(!w.pipe.releasePending() && w.sink.lifted == 1 && w.sink.refused == n);
        refused += w.sink.refused;
        w.stroke(8);
        w.gate.retire(7); // stale cancellation cannot touch the new stroke
        w.stage(8);
        w.interrupt(!irq);
        assert(w.pipe.disconnect(8) && w.sink.lifted == 2 && w.delivered == 6);
        ++complete;
        faults += w.partials;
    }
    assert(complete == 16 && refused == 72 && faults == 32);
    printf("partial reads %u, rejected lifts %u, post-lift strokes %u/16\n", faults, refused, complete);
}
