// SPDX-License-Identifier: GPL-2.0-only
// Link with qbt_core.c and gk_runtime.c. All bytes and clock edges are synthetic.
#include "gk_runtime.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

#ifdef NDEBUG
#error This replay requires assertions
#endif

// Frame ends and the earliest complete prefix visible to the sink are
// specified by the fixture, independently of how the input gets fragmented.
static uint8_t wire[8192];
static size_t length, visible[sizeof(wire) + 1];
static bool boundary[sizeof(wire) + 1] = {true};

static void append(const uint8_t *header, size_t size, size_t body) {
    static const uint8_t pattern[] = {0xfc, 0xfd, 0xfe, 4, 0xff, 0, 2, 3, 5};
    size_t start = length;
    length += size + body;
    assert(length <= sizeof(wire));
    memcpy(wire + start, header, size);
    for (size_t i = 0; i < body; ++i)
        wire[start + size + i] = pattern[i % sizeof(pattern)];
    // Event is buffered whole. Other packets stream after a full header.
    size_t first = header[0] == 4 ? length : start + size;
    for (size_t i = start + 1; i <= length; ++i)
        visible[i] = i < first ? start : i;
    boundary[length] = true;
}

enum path { STOP, PINNED, FAULT_IN_STOP };
struct host {
    struct qbt *q;
    uint64_t now;
    const uint8_t *expected;
    size_t total, delivered, limit, consumed, until;
    unsigned inputs, calls, outputs;
    enum path path;
    bool stop_attempted;
};

static uint64_t ticks(void *p) { return ((struct host *)p)->now; }
static bool drained(void *p) { (void)p; return true; }
static size_t send_bytes(void *p, const uint8_t *data, size_t n) {
    (void)p; (void)data;
    return n;
}

static size_t deliver(void *p, const uint8_t *data, size_t n) {
    struct host *h = p;
    ++h->calls;
    assert(n && n <= h->total - h->delivered);
    assert(!memcmp(data, h->expected + h->delivered, n));
    size_t room = h->limit - h->delivered;
    if (n > room) n = room;
    if (n) ++h->outputs;
    h->delivered += n;
    return n;
}

static void offer(struct host *h, size_t end) {
    assert(h->consumed <= end && end <= h->total);
    size_t n = end - h->consumed;
    if (n) ++h->inputs;
    size_t used = qbt_receive(h->q, h->expected + h->consumed, n);
    assert(used <= n);
    h->consumed += used;
}

static int clock_vote(void *p, bool on) {
    struct host *h = p;
    if (on) return 0;
    assert(!h->stop_attempted);
    h->stop_attempted = true;
    if (h->path == PINNED) return -1; // Board keeps its clock and polls normally.
    offer(h, h->until);               // Optional RX handoff inside clock(false).
    if (h->path == FAULT_IN_STOP) qbt_fail(h->q, -EIO);
    return 0;
}

static void attach(struct host *h, const uint8_t *bytes, size_t n) {
    *h = (struct host){.now = 1, .expected = bytes, .total = n, .limit = n};
    struct qbt_platform ops = {
        .context = h, .now_ns = ticks, .uart_write = send_bytes,
        .uart_drained = drained, .clock = clock_vote, .receive = deliver
    };
    h->q = gk_runtime_attach(&ops);
    assert(h->q && gk_runtime_idle(h->q) && !gk_runtime_failed(h->q));
}

static void check_prefix(struct host *h, size_t end) {
    assert(h->consumed == end && h->delivered == visible[end]);
    assert(gk_runtime_boundary(h->q) == boundary[end]);
    assert(!gk_runtime_failed(h->q));
}

static void handoff(struct host *h, enum path path, size_t before, size_t until, size_t limit) {
    static const uint8_t prime[] = {3, 1, 0, 0};
    attach(h, wire, length);
    // Arm the real idle deadline without manipulating any private state.
    assert(!qbt_transmit(h->q, prime, sizeof(prime)));
    qbt_step(h->q);
    h->now = qbt_deadline(h->q);
    assert(h->now && h->now < UINT64_MAX);
    offer(h, before);
    check_prefix(h, before);
    h->path = path;
    h->until = until;
    h->limit = limit;
    qbt_step(h->q);
    qbt_step(h->q);
    assert(h->stop_attempted);
    if (path == PINNED) offer(h, until);
    assert(gk_runtime_failed(h->q) == (path == FAULT_IN_STOP));
}

static void finish(struct host *h) {
    struct qbt_stats stats;
    qbt_get_stats(h->q, &stats);
    assert(stats.rx_bytes == h->total && stats.delivered_bytes == h->total);
    assert(h->delivered == h->total && h->consumed == h->total);
    assert(gk_runtime_idle(h->q) && !gk_runtime_failed(h->q));
    gk_runtime_detach(h->q);
}

static void resume(struct host *h) {
    h->limit = length;
    if (h->path != PINNED) qbt_rx_wake(h->q);
    assert(!qbt_receive(h->q, NULL, 0));
    check_prefix(h, h->consumed);
    for (size_t i = h->consumed + 1; i <= length; ++i) {
        offer(h, i);
        check_prefix(h, i);
    }
    finish(h);
}

// A short vendor event followed by an independent SCO packet.
static const uint8_t fresh[] = {4, 0xff, 2, 0x81, 0x82, 3, 2, 0, 1, 0x83};
enum { FIRST = 5, BYTEWISE = FIRST + 1 };

static void retire(struct host *h) {
    size_t sent = h->delivered;
    unsigned calls = h->calls;
    if (h->path != FAULT_IN_STOP) qbt_fail(h->q, -EIO);
    h->limit = length;
    qbt_rx_wake(h->q);
    qbt_step(h->q);
    assert(!qbt_receive(h->q, NULL, 0));
    assert(!qbt_receive(h->q, wire + h->consumed, length - h->consumed));
    assert(!qbt_receive(h->q, fresh, sizeof(fresh)));
    struct qbt_info info;
    qbt_get_info(h->q, &info);
    assert(info.error == -EIO && gk_runtime_failed(h->q));
    assert(h->delivered == sent && h->calls == calls);
    gk_runtime_detach(h->q);
}

static void fault(struct host *h) {
    retire(h);
    // Only a fresh transport can receive again. No retired suffix may leak.
    attach(h, fresh, sizeof(fresh));
    offer(h, 1);
    assert(!h->delivered && !gk_runtime_boundary(h->q));
    offer(h, sizeof(fresh));
    finish(h);
}

struct recovery {
    unsigned cases, calls, outputs, max_inputs, max_steps;
    size_t max_bytes;
};

static void event_prefix(struct host *h, size_t end) {
    offer(h, end);
    assert(h->consumed == end && !h->calls);
    assert(gk_runtime_boundary(h->q) == (end == 0));
}

// Measure recovery from a fresh transport boundary. No input from the second
// packet or timer tick may be needed to release the first complete event.
static void first_packet(struct host *h, unsigned split, bool refuse, struct recovery *r) {
    retire(h);
    attach(h, fresh, sizeof(fresh));
    if (refuse) h->limit = 0;
    if (split == BYTEWISE) {
        for (size_t i = 1; i < FIRST; ++i) event_prefix(h, i);
    } else if (split < FIRST) event_prefix(h, split);
    offer(h, FIRST);
    assert(h->consumed == FIRST && h->calls == 1);
    unsigned steps = 0;
    if (refuse) {
        assert(!h->outputs && !gk_runtime_boundary(h->q));
        h->limit = h->total;
        qbt_step(h->q);
        ++steps;
    }
    assert(h->outputs == 1 && h->delivered == FIRST && gk_runtime_idle(h->q));
    // Neither an empty poll nor a subsequent step can replay the event.
    offer(h, FIRST);
    qbt_step(h->q);
    assert(h->calls == 1u + refuse && h->outputs == 1 && h->delivered == FIRST);
    ++r->cases;
    r->calls += h->calls;
    r->outputs += h->outputs;
    if (h->inputs > r->max_inputs) r->max_inputs = h->inputs;
    if (steps > r->max_steps) r->max_steps = steps;
    if (h->consumed > r->max_bytes) r->max_bytes = h->consumed;
    offer(h, sizeof(fresh));
    finish(h);
}

static void every_cut(void) {
    struct host h;
    struct recovery ready = {0}, blocked = {0};
    unsigned normal = 0;
    for (enum path path = STOP; path <= FAULT_IN_STOP; ++path) {
        for (size_t cut = 0; cut <= length; ++cut) {
            if (path != FAULT_IN_STOP) {
                // Split on the way into the handoff, then on the way out.
                handoff(&h, path, cut, length, length);
                check_prefix(&h, length);
                finish(&h);
                handoff(&h, path, 0, cut, length);
                check_prefix(&h, cut);
                if (path == STOP) qbt_rx_wake(h.q);
                offer(&h, length);
                check_prefix(&h, length);
                finish(&h);
                normal += 2;
            }
            for (unsigned split = 0; split <= BYTEWISE; ++split) {
                handoff(&h, path, 0, cut, length);
                assert(h.consumed == cut && h.delivered == visible[cut]);
                first_packet(&h, split, false, &ready);
                if (cut == length) continue;
                handoff(&h, path, 0, length, cut);
                assert(h.delivered == cut && !gk_runtime_boundary(h.q));
                first_packet(&h, split, true, &blocked);
            }
        }
    }
    assert(normal == 4 * (length + 1));
    assert(ready.cases == 3 * (length + 1) * (BYTEWISE + 1));
    assert(blocked.cases == 3 * length * (BYTEWISE + 1));
    printf("PASS H4 all cuts input=%zu sink=%zu normal=%u\n", length + 1, length, normal);
    for (unsigned i = 0; i < 2; ++i) {
        const struct recovery *r = i ? &blocked : &ready;
        assert(r->outputs == r->cases && r->calls == (1 + i) * r->cases);
        assert(r->max_bytes == FIRST && r->max_inputs == FIRST && r->max_steps == i);
        printf("PASS H4 first refuse=%u cases=%u calls=%u outputs=%u "
               "max_bytes=%zu max_inputs=%u max_steps=%u\n",
               i, r->cases, r->calls, r->outputs, r->max_bytes, r->max_inputs, r->max_steps);
    }
}

int main(void) {
    append((uint8_t[]){4, 0xff, 6}, 3, 6);
    append((uint8_t[]){2, 1, 0x20, 9, 0}, 5, 9);
    append((uint8_t[]){3, 2, 0, 5}, 4, 5);
    append((uint8_t[]){5, 3, 0, 7, 0}, 5, 7);
    append((uint8_t[]){4, 0xff, 0}, 3, 0);
    append((uint8_t[]){5, 4, 0, 0, 0}, 5, 0);
    append((uint8_t[]){3, 5, 0, 0}, 4, 0);
    append((uint8_t[]){2, 6, 0, 0, 0}, 5, 0);
    struct host h;
    unsigned splits = 0, faults = 0, stalls = 0;
    for (enum path path = STOP; path <= PINNED; ++path) {
        for (size_t end = 0; end <= length; ++end) {
            for (size_t start = 0; start <= end; ++start) {
                handoff(&h, path, start, end, length);
                check_prefix(&h, end);
                resume(&h);
                ++splits;
            }
            handoff(&h, path, 0, end, length);
            check_prefix(&h, end);
            fault(&h);
            ++faults;
        }
        for (size_t limit = 0; limit < length; ++limit) {
            for (unsigned fail = 0; fail < 2; ++fail) {
                handoff(&h, path, 0, length, limit);
                assert(h.delivered == limit && !gk_runtime_boundary(h.q));
                size_t held = h.consumed;
                offer(&h, length);
                assert(h.consumed == held && h.delivered == limit);
                if (fail) { fault(&h); ++faults; }
                else { resume(&h); ++stalls; }
            }
        }
    }
    // A UART error may be reported by the executor before the stop returns.
    // Keep a prefix from before the stop and vary both RX and sink cut points.
    unsigned inside = 0;
    for (size_t end = 1; end <= length; ++end) {
        handoff(&h, FAULT_IN_STOP, 1, end, length);
        assert(h.consumed == end && h.delivered == visible[end]);
        fault(&h);
        handoff(&h, FAULT_IN_STOP, 1, length, end - 1);
        assert(h.delivered == end - 1);
        fault(&h);
        inside += 2;
    }
    printf("PASS H4 short bytes=%zu split_pairs=%u resumed_stalls=%u "
           "fault_after_stop=%u fault_in_stop=%u\n", length, splits, stalls, faults, inside);

    size_t start = length;
    append((uint8_t[]){4, 0xff, 255}, 3, 255);
    append((uint8_t[]){3, 1, 0, 255}, 4, 255);
    append((uint8_t[]){2, 2, 0, 1, 8}, 5, 2049);
    append((uint8_t[]){5, 3, 0, 1, 8}, 5, 2049);
    for (enum path path = STOP; path <= PINNED; ++path) {
        handoff(&h, path, start + 1, length, length);
        check_prefix(&h, length);
        resume(&h);
        handoff(&h, path, start + 2, length - 1, length);
        check_prefix(&h, length - 1);
        resume(&h);
        handoff(&h, path, start, length, start + 1024);
        assert(h.delivered == start + 1024 && h.consumed < length);
        resume(&h);
    }
    printf("PASS H4 mixed bytes=%zu long_handoffs=6\n", length);
    every_cut();
    return 0;
}
