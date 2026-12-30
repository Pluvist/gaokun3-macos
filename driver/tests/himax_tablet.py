#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Offline single-finger tablet replay. Compare headers with identical --csv trials."""
import argparse
import csv
import hashlib
import math
from pathlib import Path
import random
from statistics import fmean
import subprocess
import sys
import tempfile

TEST = Path(__file__).resolve()
EDGES = ("left", "right", "top", "bottom")
CASES = (*EDGES, "corner", "coast", "restart", "gap_turn")
RATES = ("60", "120", "mixed")
LEAD, HOLD = 240_000, 400_000  # microseconds
TRIALS = 8


def build(args, tmp):
    # Reuse the production patch series, replacing its optional downloader with
    # a local-only digest check. No changes to the cache or the product tree.
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(args.root / "tools/_lib"))
    import native_touch

    def local(directory, base, name, digest):
        path = directory / name
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError(f"pin mismatch: {path}")
        return data.decode("utf8")

    native_touch.pinned = local
    native_touch.X = args.build_dir or args.root / ".build"
    native_touch.himax_tracker(tmp)
    board = args.root / "board/gaokun3/native/Himax"
    header = args.header or board / "HimaxDrag.h"
    # hx-algo.c includes this by name. The staged copy wins quoted lookup.
    (tmp / "HimaxDrag.h").write_bytes(header.read_bytes())
    for file in (tmp / "hx-algo.c", tmp / "hx-algo.h", board / "HimaxFrame.c",
                 board / "HimaxFrame.h", tmp / "HimaxDrag.h"):
        print(file.name, hashlib.sha256(file.read_bytes()).hexdigest(), file=sys.stderr)
    exe = tmp / "tablet.exe"
    subprocess.run([args.cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-DGK3_MAIN=1", "-I", tmp, "-I", board, TEST.with_suffix(".c"),
                    board / "HimaxFrame.c", tmp / "hx-algo.c", "-o", exe, "-lm"], check=True)
    return exe


def path(case, k):
    """Return continuous ideal landscape position, transition, tangent and stop."""
    sx, sy = (1 if k & 1 else -1), (1 if k & 2 else -1)
    v = (220, 360, 510, 630)[k // 2]
    if case in EDGES:
        inset = (0, 6, 12, 18)[k // 2]
        if case in ("left", "right"):
            x = inset if case == "left" else 2559 - inset
            return lambda t: (x, 764 + k * 10 + sx * v * t), 0, (0, sx), 540_000
        y = inset if case == "top" else 1599 - inset
        return lambda t: (1216 + k * 14 + sx * v * t, y), 0, (sx, 0), 540_000
    x, y = 1050 + 29 * k, 689 + 23 * k
    if case in ("corner", "gap_turn"):
        # 4-11 degrees off horizontal. Alternate continuing and opposing Y.
        slope = math.tan(math.radians(4 + k)) * (1 if k & 4 else -1)
        def corner(t):
            d = v * min(.36, t)
            return x + sx * d, y + sy * (slope * d + v * max(0, t - .36))
        return corner, 360_000, (0, sy), 760_000
    if case == "coast":
        def coast(t):
            # Constant velocity for 360 ms, then linear deceleration to rest.
            d = v * (t - max(0, t - .36) ** 2 / .72)
            return x + sx * .6 * d, y + sy * .8 * d
        return coast, 0, (.6 * sx, .8 * sy), 720_000
    # Stop in contact for 400 ms and restart on a different axis, slowly.
    def restart(t):
        return x + sx * v * min(.36, t), y + sy * (85 + 21 * k) * max(0, t - .76)
    return restart, 760_000, (0, sy), 1_160_000


def generate(case, rate, k, noisy):
    position, event, axis, stop = path(case, k)
    # Independent streams keep the sampling times identical in both arms.
    clock = random.Random(4100 + k)
    control = "corner" if case == "gap_turn" else case
    rng = random.Random(8100 + k + 100 * CASES.index(control))
    t, i, tail = -LEAD, 0, 0
    samples = []
    while tail < 22:
        if rate == "mixed":
            dt = clock.choice((8333, 16667, clock.randrange(8500, 18601)))
        else:
            dt = round(1e6 / int(rate))
        if i:
            t += dt
        active = 0 <= t < LEAD + stop + HOLD
        if t >= LEAD + stop + HOLD:
            tail += 1
        # After twelve empty scans, challenge debounce with an isolated
        # strong one-frame false finger. Do not count it as intended DOWN.
        probe = tail == 13
        u = t - LEAD
        # Same cadence, sensor noise and trajectory as the intact corner.
        # Send a valid empty matrix on the first scan at/after the turn.
        if case == "gap_turn" and u - dt < event <= u:
            active = False
        x, y = position(max(0, min(stop, u)) / 1e6)
        a, b = (1900., 410.) if probe else (x, y)
        seed = 0
        if noisy:
            seed = rng.randrange(1, 2**32)
            radius = 3.1 if rng.random() < .08 else 1.25
            a += rng.uniform(-radius, radius)
            b += rng.uniform(-radius, radius)
        request = f"{dt if i else 0} {int(active or probe)} {a:.6f} {b:.6f} {seed}\n"
        samples.append((u, x, y, tail, request))
        i += 1
    return samples, event, axis, stop


def measure(key, spec, replies, trace):
    samples, event, (ax, ay), stop = spec
    case, rate, k, noisy = key
    label = dict(case=case, rate=rate, trial=k, noisy=noisy)
    pos, ident, stale, ghost, cleared, down = [], 0, 0, 0, False, None
    gap = None
    if case == "gap_turn":
        gap = next(i for i, p in enumerate(samples) if p[0] >= event)
    resume_hz, resume_px = 0, 0.

    def check(ok, message):
        if not ok:
            raise ValueError(f"{key} {message}")

    for i, (u, x, y, tail, request) in enumerate(samples):
        n, tag, palm, px, py, quiet, held, hz = map(int, next(replies).split())
        if trace:
            trace.writerow((*key, u, x, y, tail, *request.split(), n, tag, palm, px, py, quiet, held, hz))
        check(0 <= n <= 1 and not palm and 0 <= px < 2560 and 0 <= py < 1600,
              f"bad contact at {u} us: {n, tag, palm, px, py}")
        if u < -LEAD:
            check(not n, f"phantom before press at {u} us")
        elif tail:
            if not n:
                cleared = True
            elif cleared or tag != ident or not held or (px, py) != pos[-1][3:]:
                ghost += 1
            else:
                stale += 1
        elif not ident and not n:
            check(u + LEAD < 70_000, "no DOWN within 70 ms")
        else:
            if down is None:
                down, ident = u + LEAD, tag
                check(down < 70_000, f"late DOWN at {down} us")
            if i == gap:
                check(n == 1 and held and tag == ident and (px, py) == pos[-1][3:],
                      f"missed scan was not held in place at {u} us")
            else:
                check(n == 1 and not held and tag == ident and 1 <= tag <= 10,
                      f"lost, stale or changed ID at {u} us")
            if gap is not None and i == gap + 1:
                # A held report has no new coordinates. The next update
                # spans both intervals, including mixed 60/120 Hz scans.
                span = u - pos[-2][0]
                expected = min(120, (1_000_000 + span // 2) // span)
                check(hz == expected, f"resume frequency {hz} != {expected} Hz")
                resume_hz, resume_px = hz, math.hypot(px - x, py - y)
            pos.append((u, x, y, px, py))
    check(quiet and cleared, "adapter not quiet after release")
    check(stale <= 1 and not ghost, f"{stale} retained scans, {ghost} false contact scans")

    # The event windows alone cannot see drift before motion, a freeze
    # mid-stroke, or a wrong approach to the corner. Check the full path.
    press = [p for p in pos if p[0] < 0]
    press_px = max(math.dist(p[3:], press[0][3:]) for p in press)
    check(press_px < 4 and math.dist(press[0][1:3], press[0][3:]) < 16,
          f"press moved or misplaced ({press_px:.2f} px)")
    # Allow the initial tap lock its full radius during the first 120 ms.
    onset = max(math.dist(p[1:3], p[3:]) for p in pos if 0 <= p[0] < 120_000)
    path_px = max(math.dist(p[1:3], p[3:]) for p in pos if 120_000 <= p[0] < stop)
    check(onset < 32 and path_px < 16, f"path error onset={onset:.2f} later={path_px:.2f} px")

    origin = path(case, k)[0](event / 1e6)
    run = [p for p in pos if event <= p[0] < stop]
    def crossing(offset):
        def reached(p):
            return (p[offset] - origin[0]) * ax + (p[offset+1] - origin[1]) * ay >= 12
        for a, b in zip(run, run[1:]):
            if reached(a) and reached(b):
                return a[0]
        raise ValueError(f"{key} no sustained 12 px crossing")
    delay = (crossing(3) - crossing(1)) / 1000
    early = [p for p in run if p[0] < event + 100_000]
    lag = fmean((x-px)*ax + (y-py)*ay for _, x, y, px, py in early)
    cross = max(abs((x-px)*ay - (y-py)*ax) for _, x, y, px, py in early)
    holds = [stop] + ([360_000] if case == "restart" else [])
    jitter, peak, step, error = [], [], [], []
    for start in holds:
        window = [p for p in pos if start <= p[0] < start + HOLD]
        settled = [p for p in window if p[0] >= start + 120_000]
        check(len(settled) >= 12, "short hold")
        mx, my = (fmean(p[j] for p in settled) for j in (3, 4))
        jitter.append(math.sqrt(fmean((px-mx)**2 + (py-my)**2 for _, _, _, px, py in settled)))
        peak.append(max(math.hypot(px-mx, py-my) for _, _, _, px, py in window))
        step.append(max(math.dist(a[3:], b[3:]) for a, b in zip(settled, settled[1:])))
        error.append(math.dist((mx, my), settled[-1][1:3]))
    # Broad synthetic guardrails, not physical panel specifications.
    check(abs(delay) < 100 and abs(lag) < 20 and cross < 20, "motion out of bounds")
    check(max(error) < 16 and max(jitter) < 2 and max(step) < 8 and max(peak) < 10,
          "unstable or displaced hold")
    return dict(**label, down_ms=down/1000, delay_ms=delay, lag_px=lag, cross_px=cross,
                jitter_px=max(jitter), settle_px=max(peak), step_px=max(step),
                bias_px=max(error), stale=stale, ghost=ghost, press_px=press_px,
                onset_px=onset, path_px=path_px, resume_hz=resume_hz, resume_px=resume_px)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=TEST.parents[1])
    parser.add_argument("--build-dir", type=Path, help="local cache with linux/himax/hx-algo.[ch]")
    parser.add_argument("--header", type=Path, help="replacement HimaxDrag.h, staged only in temp")
    parser.add_argument("--cc", default="clang")
    parser.add_argument("--work-dir", type=Path, help="directory for temporary host build")
    parser.add_argument("--csv", type=Path, help="per-trial metrics")
    parser.add_argument("--trace", type=Path, help="per-scan truth, sensor input and adapter output")
    args = parser.parse_args()
    args.root = args.root.resolve()
    trials = {(case, rate, k, noisy): generate(case, rate, k, noisy)
              for case in CASES for rate in RATES for k in range(TRIALS) for noisy in (0, 1)}
    payload = "".join(s[-1] for spec in trials.values() for s in spec[0])
    print("stimulus", hashlib.sha256(payload.encode()).hexdigest(), file=sys.stderr)
    with tempfile.TemporaryDirectory(dir=args.work_dir) as directory:
        exe = build(args, Path(directory).resolve())
        data = subprocess.check_output([exe], text=True, input=payload, timeout=120)
    replies = iter(data.splitlines())
    trace = args.trace.open("w", newline="") if args.trace else None
    try:
        writer = csv.writer(trace) if trace else None
        if writer:
            writer.writerow("case rate trial noisy us x y tail dt_us finger cx cy seed n id palm px py quiet held hz".split())
        rows = [measure(key, spec, replies, writer) for key, spec in trials.items()]
        if next(replies, None) is not None:
            raise ValueError("extra outputs")
    finally:
        if trace:
            trace.close()
    if args.csv:
        with args.csv.open("w", newline="") as out:
            w = csv.DictWriter(out, fieldnames=rows[0])
            w.writeheader()
            w.writerows(rows)
    print("case noise trials mean_delay_ms p95_delay_ms mean_lag_px mean_jitter_px "
          "max_step_px max_settle_px max_cross_px max_bias_px max_stale ghosts")
    for case in ("edge", "corner", "coast", "restart", "gap_turn"):
        for noisy in (0, 1):
            group = [r for r in rows if r["noisy"] == noisy and
                     (r["case"] in EDGES if case == "edge" else r["case"] == case)]
            delays = sorted(r["delay_ms"] for r in group)
            metrics = [fmean(delays), delays[math.ceil(.95 * len(group)) - 1],
                       fmean(r["lag_px"] for r in group), fmean(r["jitter_px"] for r in group)]
            metrics += [max(r[name] for r in group)
                        for name in ("step_px", "settle_px", "cross_px", "bias_px")]
            print(case, noisy, len(group), *(f"{v:.3f}" for v in metrics),
                  max(r["stale"] for r in group), sum(r["ghost"] for r in group))
    print("PASS", len(rows), "trials", len(data.splitlines()), "scans")


if __name__ == "__main__":
    main()
