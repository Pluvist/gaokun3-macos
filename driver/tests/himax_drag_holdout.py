#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Frozen off-line drag holdout. Use -B and point --root at the HX source tree."""
import argparse
from collections import Counter, defaultdict, namedtuple
import csv
import hashlib
from itertools import product
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

TEST = Path(__file__).resolve()
HEADER = "board/gaokun3/native/Himax/HimaxDrag.h"
FROZEN = "e43c1ac1bb4847aebe558a0512e50f7b6ddfbfc5afa32b243e07bb6ecd529d46"
# dt in 120 Hz ticks. Rotate the asymmetric sequence across event boundaries.
IRREGULAR = (1, 3, 1, 2, 2, 1, 1, 2, 3)
CLOCKS = ((1,), (2,), IRREGULAR, IRREGULAR[4:] + IRREGULAR[:4])
Case = namedtuple("Case", "kind key noise lead pause score")
# Every sample is (elapsed ticks, observed x, observed y, true x, true y).
# Integer targets make a byte-for-byte corpus on every supported host.


def point(o, x, y):
    if o & 4:
        x, y = y, x
    return 1280 + (-x if o & 1 else x), 800 + (-y if o & 2 else y)


def motion(kind, clock, o, speed, pause, amp, seed, direction, after, width):
    # speed / 2 px per tick, direction vectors in fifths of full speed.
    # Restart noise is independent of the other tests and matched for equal
    # prefixes. The score window begins at the first post-event observation.
    noise = hashlib.shake_256(f"hx-independent-v1/{clock}/{o}/{speed}/{seed}".encode()).digest(160)
    samples = []

    def append_segment(start, vec, count, rate, offset=(0, 0)):
        elapsed = 0
        for _ in range(count):
            i = len(samples)
            dt = CLOCKS[clock][i % len(CLOCKS[clock])]
            elapsed += dt

            def move(v):
                return (1 if v >= 0 else -1) * ((abs(v)*rate*elapsed + 5)//10)

            x = start[0] + move(vec[0]) + offset[0]
            y = start[1] + move(vec[1]) + offset[1]
            u, v = point(o, x, y)
            nx, ny = (noise[2*i+j] % (2*amp+1) - amp for j in range(2))
            samples.append((dt, u+nx, v+ny, u, v))
        return x, y

    tip = append_segment((0, 0), direction, 25, speed)
    if pause:
        append_segment(tip, (0, 0), pause, 0)
    fine = kind.startswith("fine")
    if fine:
        append_segment(tip, (0, 0), width, 0, after)
    else:
        append_segment(tip, after, width, 12-speed)
    key = (clock, o, speed, pause, amp, seed, *direction, *after, width)
    return Case(kind, key, amp, samples[:25], samples[25:-width], samples[-width:])


def cases():
    axis, diagonal = (5, 0), (4, 3)
    for clock, o, speed in product(range(len(CLOCKS)), range(8), (3, 7, 11)):
        for amp, seed in ((0, 0), (1, 71), (1, 97), (1, 113), (3, 71), (3, 97), (3, 113)):
            args = clock, o, speed
            for kind, v, w in (("reverse", axis, (-5, 0)), ("diagonal_back", diagonal, (-4, -3)),
                               ("diagonal_90", diagonal, (-3, 4)), ("diagonal_axis", diagonal, (0, 5))):
                yield motion(kind, *args, 0, amp, seed, v, w, 17)
            for n in (1, 3, 5):
                yield motion("resume", *args, n, amp, seed, axis, axis, 17)
                yield motion("resume_back", *args, n, amp, seed, axis, (-5, 0), 17)
        # Score clean endpoints at five different release prefixes. No
        # observation noise can accidentally stand in for the 1-3 px move.
        for n, px, width in product((4, 13), (1, 2, 3), (1, 2, 3, 5, 8)):
            for name, shift in (("forward", (px, 0)), ("back", (-px, 0)), ("side", (0, px))):
                yield motion(f"fine_{name}{px}", clock, o, speed, n, 0, 0, axis, shift, width)
    # Full-frame horizontal HID paths. Include a stationary release control.
    # lead starts with idle then 3 press observations. Two empty frames
    # (hold, UP) and one more idle follow the target dwell.
    for phase, sign, n, px, width in product(range(len(IRREGULAR)), (-1, 1), (2, 9),
                                            range(-3, 4), (1, 2, 3, 5, 8)):
        dx = [-16]*3 + list(range(-13, 9, 3)) + [8]*n + [8+px]*width
        frames = []
        for i, x in enumerate([0, *dx, 0, 0, 0]):
            dt = IRREGULAR[(phase+i) % len(IRREGULAR)]
            frames.append((dt, 1280+sign*x, 800, 1280+sign*x, 800))
        yield Case(f"hid{abs(px)}", (phase, sign, n, px, width), 0,
                   frames[:12], frames[12:12+n], frames[12+n:])


def freeze():
    h = hashlib.sha256()
    traces = list(cases())
    assert len({(c.kind, c.key) for c in traces}) == len(traces)
    wire = bytearray()
    for i, c in enumerate(traces):
        frames = c.lead + c.pause + c.score
        h.update(f"{i} {c.kind} {c.key} {len(c.lead)} {len(c.pause)} {len(c.score)}\n".encode())
        wire.extend(f"{i} {int(c.kind.startswith('hid'))} {len(c.lead)} {len(c.pause)} {len(c.score)}\n".encode())
        for dt, x, y, tx, ty in frames:
            assert 1 <= dt <= 3 and 0 <= x < 2560 and 0 <= y < 1600
            h.update(f"{dt} {x} {y} {tx} {ty}\n".encode())
            wire.extend(f"{dt} {x} {y}\n".encode())
    print("corpus sha256", h.hexdigest(), "paths", len(traces), "input bytes", len(wire), flush=True)
    assert h.hexdigest() == FROZEN, "holdout or its truth changed"
    return traces, wire


# Versioned separately to preserve the original holdout and output hashes.
RETOUCH = "92cf7b2fb72161065d5d6dd42dea44702f46bdeb64a481cb4ddf63e29d961c3d"
IDLE, START, FRESH, HELD, UP = range(5)


def retouches():
    # One blank bridges the old drag. Two end it. On an UP, the callback
    # accepts immediately, retries at the next poll, or accepts only when
    # the next contact is submitted. Never reset the solver between tips.
    cases = []
    wire = bytearray()
    for phase, sign, px, dwell, shift, mode in product(
            range(len(IRREGULAR)), (-1, 1), (1, 2, 3), (1, 5, 8), (0, 3), range(4)):
        tip = 8-px
        path = [(IDLE, 0), (START, -16), (FRESH, -16), (FRESH, -16)]
        path += [(FRESH, x) for x in range(-13, 9, 3)] + [(FRESH, 8)]*3
        path += [(FRESH, tip)]*dwell + [(HELD, 0)]
        if mode:
            path += [(UP, 0), (START, tip+shift)]
        path += [(FRESH, tip+shift)]*3 + [(HELD, 0), (UP, 0), (IDLE, 0)]
        frames = [(IRREGULAR[(phase+i) % len(IRREGULAR)], state, sign*x)
                  for i, (state, x) in enumerate(path)]
        wire.extend(f"{len(cases)} {len(frames)} {mode}\n".encode())
        for dt, state, x in frames:
            wire.extend(f"{dt} {state} {x}\n".encode())
        cases.append((mode, frames))
    digest = hashlib.sha256(wire).hexdigest()
    print("retouch sha256", digest, "paths", len(cases), "frames", sum(len(f) for _, f in cases), flush=True)
    assert digest == RETOUCH, "retouch corpus changed"
    return cases, wire


def replay(root, work, label, header, corpus, retouch_wire, sanitize):
    variant = work / label
    variant.mkdir()
    (variant / "HimaxDrag.h").write_bytes(header)
    himax = (root / HEADER).parent
    exe = variant / "holdout.exe"
    print(label, "header sha256", hashlib.sha256(header).hexdigest(), flush=True)

    def run(flags):
        common = ["-DGK3_MAIN=1", "-Wall", "-Wextra", "-Werror", *flags,
                  "-I", variant, "-I", work, "-I", himax, "-I", root / "tests"]
        objects = []
        for path in (TEST.with_suffix(".c"), himax / "HimaxFrame.c", work / "hx-algo.c"):
            obj = variant / (path.stem + ".o")
            subprocess.run([os.environ.get("CC", "clang"), "-std=gnu11", *common,
                            "-c", path, "-o", obj], check=True, cwd=work)
            objects.append(obj)
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", *common,
                        "-I", himax.parent, "-DGK3_NATIVE_TOUCH=1", "-fno-rtti", "-fno-exceptions",
                        TEST.with_suffix(".cpp"), *objects, "-o", exe], check=True, cwd=work)
        return (subprocess.check_output([exe], cwd=work, input=corpus, timeout=90),
                subprocess.check_output([exe, "--retouch"], cwd=work, input=retouch_wire, timeout=90))

    data = run(["-O2"])
    if sanitize:
        assert data == run(["-O1", "-fsanitize=undefined", "-fsanitize-trap=undefined"]), label
    for name, result in zip(("output", "retouch"), data):
        digest = hashlib.sha256(result.replace(b"\r\n", b"\n")).hexdigest()
        print(label, name, "sha256", digest, flush=True)
    return data[0].splitlines(), data[1].splitlines()


def read_edges(i, mode, frames, line):
    ident, *events, rejected = map(int, line.split())
    assert ident == i and rejected == (0, 0, 2, 4)[mode], (i, rejected)
    actual = list(zip(events[::3], events[1::3], events[2::3], strict=True))
    expected = []
    tick = 0
    for j, (dt, state, dx) in enumerate(frames):
        tick += dt
        if state == FRESH and frames[j-1][1] == START:
            expected.append((1, tick, dx))
        elif state == UP:
            # The rejected first lift waits through the next tentative
            # detection, or until the new tip is submitted. Only accepted
            # callbacks are allowed to advance the receiver's contact state.
            delay = max(mode-1, 0) if len(expected) == 1 else 0
            accepted = tick + sum(r[0] for r in frames[j+1:j+1+delay])
            expected.append((0, accepted, frames[j-2][2]))
    assert len(actual) == len(expected) == (4 if mode else 2), (i, actual, expected)
    for j, (a, e) in enumerate(zip(actual, expected, strict=True)):
        assert a[:2] == e[:2], ("edge order or tick", i, j, a, e)
        # The initial drag can lag on lift. The new stationary contact
        # must retain its exact coordinate, even at an immediately reused ID.
        if j != 1:
            assert a[2] == e[2], ("stale coordinate", i, j, a, e)
    return actual, expected[1][2]


def check_retouch(cases, base, current, output):
    totals = [Counter() for _ in range(4)]
    rows = []
    normal = None
    for i, ((mode, frames), left, right) in enumerate(zip(cases, base, current, strict=True)):
        old, target = read_edges(i, mode, frames, left)
        new, _ = read_edges(i, mode, frames, right)
        a, b = old[1][2], new[1][2]
        # Only the time of the first accepted UP may change when the
        # delivery callback rejects it. The sensor trace itself is identical.
        if mode == 1:
            normal = frames, old, new
        elif mode > 1:
            original, previous, now = normal
            assert original == frames
            for ref, retried in ((previous, old), (now, new)):
                assert ref[:1] + ref[2:] == retried[:1] + retried[2:]
                assert ref[1][2] == retried[1][2], ("retry changed UP", i)
        totals[mode].update(paths=1, edges=len(new), old_miss=a != target, new_miss=b != target,
                            lost=a == target != b, gained=b == target != a)
        if output:
            row = [i, mode, target]
            for events in (old, new):
                row.extend(v for event in events for v in event)
                row.extend([None] * (12 - 3*len(events)))
            rows.append(row)
    for mode, counts in enumerate(totals):
        assert counts["paths"] == 324
        print("retouch", mode, *[f"{k}={n}" for k, n in counts.items()])
    if output:
        with output.open("w", encoding="utf8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["case", "mode", "target_dx"] + [
                f"{label}_{j}_{field}" for label in ("base", "current")
                for j in range(4) for field in ("tip", "tick", "dx")])
            writer.writerows(rows)
    return sum(c["lost"] for c in totals)


def decode(c, i, line):
    ident, *values, down, up = map(int, line.split())
    assert ident == i
    raw = c.kind.startswith("hid")
    frames = c.lead + c.pause + c.score
    ticks = [r[0] for r in frames]
    assert (down, up) == ((sum(ticks[:3]), sum(ticks[:-1])) if raw else (0, 0)), (i, c.key)
    if raw:
        frames = frames[:-3]
    reports = list(zip(values[::2], values[1::2], strict=True))
    assert len(reports) == len(frames)-len(c.lead)+1
    assert all(0 <= x < 2560 and 0 <= y < 1600 for x, y in reports)
    return reports, down, up


def errors(frames, out):
    # Keep the last pre-change report for the first step. Count backwards
    # movement only when the noiseless target moved on this observation.
    diffs = [(x-r[3], y-r[4]) for r, (x, y) in zip(frames, out, strict=True)]
    pos, step = [], []
    wrong = 0
    for j, (x, y) in enumerate(diffs[1:], 1):
        u, v = diffs[j-1]
        pos.append(x*x + y*y)
        step.append((x-u)**2 + (y-v)**2)
        dx, dy = (frames[j][k]-frames[j-1][k] for k in (3, 4))
        wrong += dx*(out[j][0]-out[j-1][0]) + dy*(out[j][1]-out[j-1][1]) < 0
    return pos, step, wrong


class Stats:
    def __init__(self):
        self.totals = Counter()
        self.hist = Counter()

    def add(self, a, b):
        p = a[0]
        q, t, v = b
        self.hist.update(q)
        self.totals.update(paths=1, n=len(q), pos=sum(q), step=sum(t), wrong=v,
                           miss=q[-1] > 0, lost=p[-1] == 0 < q[-1], gained=q[-1] == 0 < p[-1],
                           worse=sum(q) > sum(p), better=sum(q) < sum(p))

    def summary(self):
        t = self.totals
        rank = (99*t["n"]+99)//100
        for e, count in sorted(self.hist.items()):
            rank -= count
            if rank <= 0:
                break
        return [t["paths"], t["n"], round(math.sqrt(t["pos"]/t["n"]), 5),
                round(math.sqrt(t["step"]/t["n"]), 5), e, max(self.hist),
                *(t[k] for k in ("wrong", "miss", "lost", "gained", "worse", "better"))]


def compare(traces, base, current, output):
    stats = defaultdict(lambda: (Stats(), Stats()))
    # Mirroring a clean axial path about its constant axis can repeat it.
    # Preserve all design cells and also score distinct inputs with their truth.
    distinct = set()
    fields = ["case", "kind", "parameters", "down_tick", "up_tick", "target_x", "target_y", "unique"]
    metrics = ["sse", "step_sse", "peak2", "wrong", "last2", "pre_x", "pre_y", "last_x", "last_y"]
    rows = []
    for i, (c, left, right) in enumerate(zip(traces, base, current, strict=True)):
        old, down, up = decode(c, i, left)
        new, _, _ = decode(c, i, right)
        raw = c.kind.startswith("hid")
        fine = c.kind.startswith("fine")
        seq = c.lead[-1:] + c.pause + (c.score[:-3] if raw else c.score)
        n = len(c.pause)

        def measure(key, start, end):
            window = slice(start, end)
            a = errors(seq[window], old[window])
            b = errors(seq[window], new[window])
            for group in key:
                first, second = stats[group]
                first.add(a, a)
                second.add(a, b)
            return a, b

        groups = [c.kind]
        name = "hid" if raw else "fine" if fine else c.kind
        if raw or fine:
            groups.extend([name, f"{name}_width{c.key[-1]}"])
        else:
            groups.append(f"{c.kind}_noise{c.noise}")
            measure([c.kind+"_first3"], n, n+4)
            if n:
                measure([c.kind+"_pause"], 0, n+1)
        fingerprint = (raw, len(c.pause), tuple(c.lead + c.pause + c.score))
        unique = fingerprint not in distinct
        if unique:
            distinct.add(fingerprint)
            groups.append(name + "_unique")
        a, b = measure(groups, n, None)
        if output:
            row = [i, c.kind, " ".join(map(str, c.key)), down, up, *seq[-1][3:], int(unique)]
            for (pos, step, wrong), reports in ((a, old), (b, new)):
                row.extend((sum(pos), sum(step), max(pos), wrong, pos[-1], *reports[n], *reports[-1]))
            rows.append(row)
    print("phase build paths scans rmse step_rmse p99_sq max_sq backwards end_miss lost gained worse better")
    for name, pair in sorted(stats.items()):
        for label, part in zip(("base", "current"), pair):
            print(name, label, *part.summary())
    if output:
        with output.open("w", encoding="utf8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(fields + [k+"_"+m for k in ("base", "current") for m in metrics])
            writer.writerows(rows)
    print("Distinct inputs with truth and phase boundaries", len(distinct))
    return sum(stats[g][1].totals["lost"] for g in ("fine", "hid")), stats


def motion_regressions(stats):
    # Strict diagnostic, without tolerances learned from any particular build.
    changes = []
    for name in ("reverse", "diagonal_back", "diagonal_90", "diagonal_axis", "resume", "resume_back"):
        for group in (name, name + "_first3"):
            old, new = stats[group]
            assert old.totals["n"] == new.totals["n"] > 0
            for metric in ("pos", "step", "wrong", "max_sq"):
                a, b = (max(s.hist) if metric == "max_sq" else s.totals[metric] for s in (old, new))
                if b > a:
                    changes.append(f"{group} {metric} {a} -> {b}")
    return changes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=TEST.parents[1])
    from himax_edge_adjust import cached, reference, reference_arguments
    reference_arguments(parser)
    parser.add_argument("--header", type=Path, help="candidate HimaxDrag.h (default working tree)")
    parser.add_argument("--build-dir", type=Path, help="local cache containing linux and touchref")
    parser.add_argument("--csv", type=Path, help="paired per-path metrics and coordinates")
    parser.add_argument("--retouch-csv", type=Path, help="accepted edges, ticks and x offsets for both builds")
    parser.add_argument("--check-motion", action="store_true", help="reject increased motion SSE, backwards steps or peaks")
    parser.add_argument("--sanitize", action="store_true", help="compare optimized and UBSan trap runs")
    parser.add_argument("--check-endpoints", action="store_true", help="reject newly missed fine, HID or retouch targets")
    parser.add_argument("--freeze-only", action="store_true", help="verify corpus without building or reading the solver")
    args = parser.parse_args()
    if not __debug__:
        parser.error("assertions required")
    traces, wire = freeze()
    extra, retouch_wire = retouches()
    if args.freeze_only:
        return
    root = args.root.resolve()
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(root / "tools/_lib"), str(root / "tests")]
    import native_touch
    native_touch.X = (args.build_dir or root / ".build").resolve()
    head = reference(root, args)
    current = (args.header or root / HEADER).read_bytes()
    with tempfile.TemporaryDirectory(prefix="hx-holdout-") as tmp:
        work = Path(tmp)
        with patch.object(native_touch, "pinned", cached):
            native_touch.himax_tracker(work)
            native_touch.digitizer(work)
        assert not (work / "HimaxDrag.h").exists()
        a, first = replay(root, work, "base", head, wire, retouch_wire, args.sanitize)
        b, second = replay(root, work, "current", current, wire, retouch_wire, args.sanitize)
    lost, stats = compare(traces, a, b, args.csv)
    extra_lost = check_retouch(extra, first, second, args.retouch_csv)
    suffix = " + UBSan" if args.sanitize else ""
    print(f"PASS paired tracker and HID invariants {len(traces)} paths + {len(extra)} retouches{suffix}",
          "newly missed fine/HID endpoints", lost, "retouch", extra_lost, flush=True)
    failures = []
    if args.check_endpoints and (lost or extra_lost):
        failures.append(f"{lost} newly missed fine or HID endpoints, {extra_lost} retouch lifts")
    if args.check_motion:
        failures.extend(motion_regressions(stats))
    if failures:
        raise SystemExit("FAIL " + "\nFAIL ".join(failures))


if __name__ == "__main__":
    main()
