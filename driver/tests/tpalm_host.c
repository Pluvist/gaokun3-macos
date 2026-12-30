// SPDX-License-Identifier: GPL-2.0-only
// Run with the device build's adapted, sample-rate-patched Linux solver.
// H=board/gaokun3/native/Himax, G=directory containing generated hx-algo.c/.h
// clang -std=gnu11 -O2 -I"$H" -I"$G" tests/tpalm_host.c "$H/HimaxFrame.c" "$G/hx-algo.c" -o tpalm
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

enum { status = 2 + 40*60, checked = status + 128 };
static uint16_t wire[5132/2];
static struct GkContact out[10];
static void *solver;

// Synthetic offset-binary grid. Vary the timestamp even on stationary scans.
static void clear_grid(void) {
    for (unsigned i = 2; i < status; ++i) wire[i] = 0x8000;
    wire[status+54] = wire[status+55] = 0xffff;
}

static void patch(unsigned row, unsigned col, unsigned size, unsigned peak) {
    assert(row + size <= 40 && col + size <= 60);
    for (unsigned r = 0; r < size; ++r)
        for (unsigned c = 0; c < size; ++c)
            wire[2 + (row+r)*60 + col+c] = (uint16_t)(0x8000 + peak - 50*(r+c));
    wire[status+54] = (uint16_t)col;
    wire[status+55] = (uint16_t)row;
}

static int scan(void) {
    ++wire[status+9];
    uint32_t sum = 0;
    for (unsigned i = 2; i < checked; ++i) sum += wire[i];
    wire[1] = (uint16_t)(0u - sum);
    return gk_hx_decode(solver, wire, sizeof(wire), out);
}

static void begin(void) {
    gk_hx_begin(solver);
    memset(wire, 0, sizeof(wire));
    wire[0] = 0xa55a;
    clear_grid();
    assert(scan() == 0 && !gk_hx_starting(solver));
}

static void unrelated_starts(void) {
    begin();
    patch(10, 10, 2, 1200);
    assert(scan() == 0 && gk_hx_starting(solver));
    clear_grid();
    patch(30, 50, 2, 1200);
    // A different track on the next scan cannot confirm the first spike.
    assert(scan() == 0 && gk_hx_starting(solver));
    clear_grid();
    assert(scan() == 0 && !gk_hx_starting(solver));
}

static void intermittent_neighbor(void) {
    begin();
    patch(15, 28, 2, 1300);
    assert(scan() == 0 && scan() == 1);
    const struct GkContact first = out[0];
    // The same isolated peak recurs beside a stationary finger. It must
    // never become a second tip, including on the intervening blank scans.
    for (int i = 0; i < 6; ++i) {
        clear_grid();
        patch(15, 28, 2, 1300);
        if (!(i & 1)) patch(15, 32, 2, 1300);
        assert(scan() == 1 && out[0].id == first.id && !out[0].palm);
        assert(out[0].x == first.x && out[0].y == first.y);
    }
    // Let the last tentative neighbor expire before a clean landing.
    assert(scan() == 1);
    // A sustained neighbor still needs exactly the usual three scans.
    patch(15, 32, 2, 1300);
    assert(scan() == 1 && scan() == 1 && scan() == 2);
    assert(out[0].id == first.id && !out[1].palm && out[1].id != first.id);
    const int second = out[1].id;
    clear_grid();
    patch(15, 28, 2, 1300);
    assert(scan() == 2 && out[1].id == second);
    patch(15, 32, 2, 1300);
    assert(scan() == 2 && out[1].id == second);
    clear_grid();
    assert(scan() == 2 && scan() == 0 && !gk_hx_starting(solver));
}

static void short_neighbor(void) {
    for (int gap = 1; gap <= 2; ++gap) {
        begin();
        patch(15, 28, 2, 1300);
        assert(scan() == 0 && scan() == 1);
        const int id = out[0].id;
        for (int i = 0; i < 4; ++i) {
            clear_grid();
            patch(15, 28, 2, 1300);
            if (i != gap) patch(15, 32, 2, 1300);
            assert(scan() == (i == 3 ? 2 : 1));
            assert(out[0].id == id);
        }
        assert(out[1].id != id && !out[1].palm);
    }
}

static void held_fingers(int n) {
    clear_grid();
    patch(15, 28, 2, 1300);
    if (n == 2) patch(30, 50, 2, 1300);
}

static void expired_neighbor(void) {
    for (int n = 1; n <= 2; ++n) {
        begin();
        held_fingers(n);
        assert(scan() == 0 && scan() == n);
        const int first = out[0].id, second = n == 2 ? out[1].id : 0;
        // Two hits then two misses leave no credit for a new landing.
        patch(15, 32, 2, 1300);
        assert(scan() == n && scan() == n);
        held_fingers(n);
        assert(scan() == n && scan() == n);
        patch(15, 32, 2, 1300);
        assert(scan() == n && scan() == n && scan() == n+1);
        assert(out[0].id == first && (n == 1 || out[1].id == second));
        const int id = out[n].id;
        assert(id != first && id != second && !out[n].palm);
        // A confirmed contact keeps its ID across the same two misses.
        held_fingers(n);
        for (int i = 0; i < 2; ++i) assert(scan() == n+1 && out[n].id == id);
        patch(15, 32, 2, 1300);
        assert(scan() == n+1 && out[n].id == id);
        clear_grid();
        assert(scan() == n+1 && scan() == 0 && !gk_hx_starting(solver));
    }
}

static void third_contact(void) {
    // A false third DOWN cancels a two-finger gesture. Keep the same
    // IDs and positions through isolated peaks and a real landing.
    for (int gap = 0; gap <= 2; ++gap) {
        begin();
        held_fingers(2);
        assert(scan() == 0 && scan() == 2);
        const struct GkContact held[2] = {out[0], out[1]};
        for (int i = 0; i < 8; ++i) {
            held_fingers(2);
            if (!(i & 1)) patch(15, 32, 2, 1300);
            assert(scan() == 2);
            for (int j = 0; j < 2; ++j) {
                assert(!out[j].palm && out[j].id == held[j].id);
                assert(out[j].x == held[j].x && out[j].y == held[j].y);
            }
        }
        const int last = gap ? 3 : 2;
        for (int i = 0; i <= last; ++i) {
            held_fingers(2);
            if (!gap || i != gap) patch(15, 32, 2, 1300);
            assert(scan() == (i == last ? 3 : 2));
            assert(out[0].id == held[0].id && out[1].id == held[1].id);
        }
        const int third = out[2].id;
        assert(!out[2].palm && third != held[0].id && third != held[1].id);
        held_fingers(2);
        assert(scan() == 3 && out[2].id == third);
        patch(15, 32, 2, 1300);
        assert(scan() == 3 && out[2].id == third);
        clear_grid();
        assert(scan() == 3 && scan() == 0 && !gk_hx_starting(solver));
    }
}

static void cancelled_survivor(void) {
    for (int gap = 0; gap <= 2; ++gap) {
        begin();
        patch(10, 10, 2, 1200);
        assert(scan() == 0 && scan() == 1);
        const int id = out[0].id;
        clear_grid();
        patch(7, 7, 8, 1200);
        patch(30, 50, 2, 600); // far, weak finger begins on the cancel scan
        assert(scan() == 1 && out[0].palm && out[0].id == id);
        const struct GkContact cancel = out[0];
        const int last = gap ? 3 : 2;
        for (int i = 1; i <= last; ++i) {
            clear_grid();
            if (i != gap) patch(30, 50, 2, 600);
            // A rejected read must neither release nor age the survivor.
            wire[0] = 0;
            assert(scan() == -1);
            wire[0] = 0xa55a;
            assert(scan() == 1 && !gk_hx_starting(solver));
            if (i < last) {
                assert(out[0].palm && out[0].id == id);
                assert(out[0].x == cancel.x && out[0].y == cancel.y);
            } else {
                assert(!out[0].palm && out[0].id != id);
            }
        }
        clear_grid();
        assert(scan() == 1 && scan() == 0 && !gk_hx_starting(solver));
        // A real lift releases the cancellation. A weak tap still takes
        // three scans, then a strong one takes two, with the normal UP.
        for (int strength = 600; strength <= 1200; strength += 600) {
            patch(30, 50, 2, strength);
            assert(scan() == 0 && gk_hx_starting(solver));
            if (strength == 600) assert(scan() == 0 && gk_hx_starting(solver));
            assert(scan() == 1 && !out[0].palm);
            clear_grid();
            assert(scan() == 1 && scan() == 0 && !gk_hx_starting(solver));
        }
    }
}

static void noisy_empty(void) {
    clear_grid();
    for (unsigned i = 2; i < status; ++i)
        wire[i] = (uint16_t)(0x8000 + (int)((i + wire[status+9]) % 17) - 8);
}

static void expect_marker(struct GkContact saved) {
    assert(scan() == 1 && out[0].palm && out[0].id == saved.id);
    assert(out[0].x == saved.x && out[0].y == saved.y);
}

static void cancel_retouch(void) {
    struct hx_algo *a = solver;
    // Wrap the tracker sequence on the first palm, repeat or lift.
    for (unsigned offset = 0; offset < 3; ++offset) {
        begin();
        patch(10, 10, 2, 1200);
        assert(scan() == 0 && scan() == 1);
        const struct GkContact down = out[0];
        a->frame_seq = UINT32_MAX - offset;
        clear_grid();
        patch(7, 7, 8, 1200);
        expect_marker(down);
        expect_marker(down);
        noisy_empty();
        assert(scan() == 0 && gk_hx_frame_quiet(solver));
        assert(a->frame_seq == 2 - offset && !a->gk_cancel.id);

        // A quick retouch inside the remembered hand is filtered by
        // Linux. It must not resurrect the cancelled contact or marker.
        clear_grid();
        patch(10, 10, 2, 1200);
        const u32 dropped = a->stats.hand_peaks;
        assert(scan() == 0 && !gk_hx_starting(solver));
        assert(a->stats.hand_peaks == dropped + 1 && !a->gk_cancel.id);
        for (unsigned i = 0; i < a->hand_hold_frames; ++i) {
            noisy_empty();
            assert(scan() == 0 && gk_hx_frame_quiet(solver));
        }
        clear_grid();
        patch(10, 10, 2, 1200);
        assert(scan() == 0 && gk_hx_starting(solver));
        assert(scan() == 1 && !out[0].palm && out[0].id == down.id);
        assert(out[0].x == down.x && out[0].y == down.y);
    }
}

static void cancel_noise(int bursts) {
    const struct hx_algo *a = solver;
    begin();
    patch(10, 10, 2, 1200);
    assert(scan() == 0 && scan() == 1);
    const struct GkContact down = out[0];
    clear_grid();
    patch(7, 7, 8, 1200);
    assert(scan() == 1 && out[0].palm);
    // A weak spike reuses the cancelled slot immediately. While it
    // debounces, report the original palm position, never the new peak.
    clear_grid();
    patch(30, 50, 2, 600);
    for (int i = 0; i < 2; ++i) {
        expect_marker(down);
        assert(a->tracks[down.id-1].active && a->tracks[down.id-1].debounce);
        noisy_empty();
    }
    // Alternate distant spikes with one blank between hits. Do not
    // require indefinite cancellation, but never report a noise tip.
    for (int i = 1; i < bursts; ++i) {
        clear_grid();
        patch((i & 1) ? 6 : 30, 50, 2, 600);
        for (int j = 0; j < 2; ++j) {
            const int n = scan();
            assert(n == 0 || (n == 1 && out[0].palm && out[0].id == down.id));
            noisy_empty();
        }
    }
    assert(scan() == 0 && gk_hx_frame_quiet(solver) && !a->gk_cancel.id);
    clear_grid();
    patch(30, 50, 2, 1200);
    assert(scan() == 0 && gk_hx_starting(solver));
    assert(scan() == 1 && !out[0].palm && out[0].id == down.id);
    assert(out[0].x != down.x && out[0].y != down.y);
}

static void cancel_replacement(void) {
    begin();
    patch(10, 10, 2, 1200);
    patch(30, 50, 2, 1200);
    assert(scan() == 0 && scan() == 2);
    const int first = out[0].id, second = out[1].id;
    clear_grid();
    patch(7, 7, 8, 1200);
    patch(30, 50, 2, 1200);
    assert(scan() == 2 && out[0].palm && out[0].id == first);
    assert(!out[1].palm && out[1].id == second);
    assert(scan() == 1 && !out[0].palm && out[0].id == second);
    // Replace the survivor without an all-up. The old slot becomes
    // a real finger again, with no zero to rearm the router in between.
    clear_grid();
    patch(6, 50, 2, 600);
    for (int i = 0; i < 2; ++i)
        assert(scan() == 1 && !out[0].palm && out[0].id == second);
    assert(scan() == 2 && !out[0].palm && out[0].id == first);
    assert(!out[1].palm && out[1].id == second);
    assert(scan() == 1 && !out[0].palm && out[0].id == first);
    noisy_empty();
    assert(scan() == 1 && scan() == 0 && gk_hx_frame_quiet(solver));
    clear_grid();
    patch(6, 50, 2, 1200);
    patch(30, 50, 2, 1200);
    assert(scan() == 0 && scan() == 2);
    assert(!out[0].palm && !out[1].palm && out[0].id != out[1].id);
}

static void cancel_second(bool both) {
    const struct hx_algo *a = solver;
    begin();
    patch(10, 10, 2, 1200);
    patch(30, 50, 2, 1200);
    assert(scan() == 0 && scan() == 2);
    const struct GkContact first = out[0], second = out[1];
    assert(!first.palm && !second.palm && first.id != second.id);
    clear_grid();
    patch(10, 10, 2, 1200);
    patch(27, 47, 8, 1200);
    assert(scan() == 2 && !out[0].palm && out[0].id == first.id);
    assert(out[1].palm && out[1].id == second.id);
    // The first finger either turns into a palm too, or times out
    // while the second palm remains. Replay the last cancellation
    // after both Linux tracks have retired, including across a bad read.
    clear_grid();
    patch(27, 47, 8, 1200);
    if (both) {
        patch(7, 7, 8, 1200);
        assert(scan() == 1 && out[0].palm && out[0].id == first.id);
    } else {
        for (int i = 0; i < 3; ++i)
            assert(scan() == 1 && !out[0].palm && out[0].id == first.id);
    }
    const struct GkContact last = both ? first : second;
    expect_marker(last);
    const u32 seq = a->frame_seq;
    noisy_empty();
    wire[status+6] = 1;
    assert(scan() == -3 && a->frame_seq == seq);
    wire[status+6] = 0;
    clear_grid();
    patch(27, 47, 8, 1200);
    expect_marker(last);
    noisy_empty();
    assert(scan() == 0 && gk_hx_frame_quiet(solver) && !a->gk_cancel.id);
    clear_grid();
    patch(30, 10, 2, 1200);
    assert(scan() == 0 && gk_hx_starting(solver));
    assert(scan() == 1 && !out[0].palm);
}

static void sustained_palm(void) {
    for (int followed = 0; followed <= 1; ++followed) {
        begin();
        if (followed) {
            patch(10, 10, 2, 1200);
            assert(scan() == 0 && scan() == 1);
        }
        const int id = followed ? out[0].id : 0;
        clear_grid();
        patch(7, 7, 8, 1200);
        for (int i = 0; i < 8; ++i) {
            assert(scan() == followed && !gk_hx_starting(solver));
            if (followed) assert(out[0].palm && out[0].id == id);
        }
        clear_grid();
        assert(scan() == 0 && !gk_hx_starting(solver));
    }
}

static void palm_transition(bool confirmed) {
    begin();
    patch(10, 10, 2, 1200);
    assert(scan() == 0 && gk_hx_starting(solver));
    if (confirmed) {
        assert(scan() == 1 && !out[0].palm && !gk_hx_starting(solver));
    }
    const int id = confirmed ? out[0].id : 0;
    clear_grid();
    patch(7, 7, 8, 1200);
    // Only a previously reported finger needs a cancellation.
    assert(scan() == (confirmed ? 1 : 0));
    if (confirmed) assert(out[0].palm && out[0].id == id);
    assert(!gk_hx_starting(solver));
    clear_grid();
    patch(30, 50, 2, 1200);
    // After a delivered cancellation the router waits for all tracks up.
    // A spurious zero here would unblock it and click the remaining finger.
    if (confirmed) {
        assert(scan() == 1 && !out[0].palm && out[0].id != id);
    } else {
        assert(scan() == 0 && gk_hx_starting(solver));
    }
    assert(scan() == 1 && !out[0].palm && !gk_hx_starting(solver));
    const int survivor = out[0].id;
    assert(!out[0].held);
    clear_grid();
    assert(scan() == 1 && out[0].id == survivor && out[0].held); // bridge one miss
    assert(scan() == 0 && !gk_hx_starting(solver));
}

static void edge_and_integrity(void) {
    begin();
    patch(38, 58, 2, 400);
    assert(scan() == 0 && gk_hx_starting(solver));
    uint64_t h, other;
    assert(gk_hx_frame_hash(wire, sizeof(wire), &h) == 0);
    wire[checked] ^= 1;
    assert(gk_hx_frame_hash(wire, sizeof(wire), &other) == 0 && h == other);
    wire[checked-1] ^= 1;
    assert(gk_hx_frame_hash(wire, sizeof(wire), &other) == -2);
    assert(gk_hx_decode(solver, wire, sizeof(wire), out) == -2);
    wire[checked-1] ^= 1;
    wire[status+6] = 1;
    assert(scan() == -3 && gk_hx_starting(solver));
    wire[status+6] = 0;
    assert(scan() == 0 && gk_hx_starting(solver));
    assert(gk_hx_frame_hash(wire, sizeof(wire), &other) == 0 && h != other);
    assert(scan() == 1 && !out[0].palm && !gk_hx_starting(solver));
    // Last two sensor rows/columns project to the upper left after rotation.
    assert(out[0].x >= 0 && out[0].x < 86 && out[0].y >= 0 && out[0].y < 80);
    patch(10, 10, 2, 1200);
    assert(scan() == 2 && !out[0].palm && !out[1].palm && out[0].id != out[1].id);
    const int edge = out[0].id, second = out[1].id;
    clear_grid();
    patch(10, 10, 2, 1200);
    // The firmware still sees the second finger. Linux bridges three
    // unmatched scans in this case and retires only the missing ID.
    assert(!out[0].held && !out[1].held);
    for (int i = 0; i < 3; ++i) {
        assert(scan() == 2 && out[0].id == edge && out[1].id == second);
        assert(out[0].held && !out[1].held);
    }
    assert(scan() == 1 && out[0].id == second && !out[0].held);
    clear_grid();
    assert(scan() == 1 && out[0].id == second);
    assert(scan() == 0 && !gk_hx_starting(solver));
}

static void mixed_rate_reversal(void) {
    begin();
    patch(38, 54, 2, 1200);
    assert(scan() == 0 && gk_hx_starting(solver));
    assert(scan() == 1 && !out[0].palm);
    const int id = out[0].id;
    int x = out[0].x;
    for (unsigned i = 1; i <= 8; ++i) {
        clear_grid();
        patch(38, i <= 4 ? 54+i : 62-i, 2, 1200);
        assert(gk_hx_set_interval(solver, i%2 ? 8333333 : 16666667) == (i%2 ? 120u : 60u));
        if (i == 5) {
            // Lose the first scan after the reversal. No synthetic UP,
            // and the following frame spans both sample periods.
            wire[0] = 0;
            assert(gk_hx_decode(solver, wire, sizeof(wire), out) == -1);
            wire[0] = 0xa55a;
            assert(gk_hx_set_interval(solver, 25000000) == 40);
        }
        assert(scan() == 1 && out[0].id == id && !out[0].palm);
        assert(i <= 4 ? out[0].x < x : out[0].x > x);
        x = out[0].x;
    }
    // Cold restart with a live track and no UP must forget the old DOWN.
    begin();
    patch(38, 54, 2, 1200);
    assert(scan() == 0 && gk_hx_starting(solver));
    assert(scan() == 1 && !out[0].palm);
    clear_grid();
    assert(scan() == 1);
    assert(scan() == 0 && !gk_hx_starting(solver));
}

int main(void) {
    solver = malloc(gk_hx_state_size());
    assert(solver);
    unrelated_starts();
    intermittent_neighbor();
    short_neighbor();
    expired_neighbor();
    third_contact();
    cancelled_survivor();
    cancel_retouch();
    cancel_noise(1);
    cancel_noise(64);
    cancel_replacement();
    cancel_second(false);
    cancel_second(true);
    sustained_palm();
    palm_transition(false);
    palm_transition(true);
    edge_and_integrity();
    mixed_rate_reversal();
    free(solver);
    puts("PASS tpalm_host");
    return 0;
}
