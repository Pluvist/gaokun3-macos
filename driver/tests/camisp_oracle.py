# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Compare the compiled ISP against unquantized CC0 tuning, without the generator."""

import argparse
from decimal import Decimal as D, getcontext
from itertools import product
from pathlib import Path
import re
import subprocess

getcontext().prec = 40
ROOT = Path(__file__).resolve().parents[1]
NAMES = ("hi846", "s5k4h7", "ov13b10", "s5k3l6")


def read_curve(section, field, width):
    entries = re.findall(r"- ct: (\d+)[^\n]*\n\s+" + field + r":\s*\[([^]]+)\]", section)
    curve = [(D(t), tuple(map(D, row.split(",")))) for t, row in entries]
    assert len(curve) > 1 and all(len(row) == width for _, row in curve)
    return curve


def load(refs, name):
    path = refs / "android_device_huawei_gaokun3/camera/ipa-data/qcom-ife" / (name + ".yaml")
    text = path.read_text(encoding="utf-8")
    gains = read_curve(text.split("colourGains:")[1].split("priors:")[0], "gains", 2)
    matrices = read_curve(text.split("ccms:")[1].split("- Gamma:")[0], "ccm", 9)
    inverse = [(r - b, (t,)) for t, (r, b) in gains]
    assert len(gains) == 6 and all(a[0] < b[0] for a, b in zip(inverse, inverse[1:]))
    return gains, matrices, inverse


def interpolate(curve, x):
    if x <= curve[0][0]:
        return curve[0][1]
    for (lo, a), (hi, b) in zip(curve, curve[1:]):
        if x <= hi:
            weight = (x - lo) / (hi - lo)
            return tuple(u + weight * (v - u) for u, v in zip(a, b))
    return curve[-1][1]


def ideal(profile, rgb):
    gains, matrices, inverse = profile
    r, g, b = rgb
    # Exact rational input to one Decimal division, no Q-format arithmetic.
    k, = interpolate(inverse, D(g * (b - r)) / (r * b))
    return k, interpolate(gains, k), interpolate(matrices, k)


def peak_slope(curve):
    return max(abs(v - u) / (hi - lo)
               for (lo, a), (hi, b) in zip(curve, curve[1:]) for u, v in zip(a, b))


def bounds(profile):
    gains, matrices, inverse = profile
    # Two rounded ratios, one rounded Kelvin, Q7 output after a 1e-4 gain
    # rounding, then Q9 matrix rounding at both endpoints and at output.
    k = D("0.5") + D("0.0001") * peak_slope(inverse)
    return (k, D("0.5") + 128 * (D("0.00005") + k * peak_slope(gains)),
            1 + 512 * k * peak_slope(matrices))


def inputs(gains):
    for k in range(2300, 7501):
        r, b = interpolate(gains, D(k))
        yield round(12000 / r), 12000, round(12000 / b)
    yield from product((0, 1, 2, 3, 8, 512, 16381, 16382, 16383, 16384, 65535), repeat=3)


def error(observed, expected, scale):
    return max(abs(v - scale * u) for v, u in zip(observed, expected))


def fmt(row):
    return " ".join(f"{v:.5f}" for v in row)


def check(exe, refs):
    profiles = [load(refs, name) for name in NAMES]
    cases = [(i, rgb) for i, (gains, _, _) in enumerate(profiles) for rgb in inputs(gains)]
    request = [str(len(cases))] + [f"{i+1} {r} {g} {b}" for i, (r, g, b) in cases]
    rows = subprocess.run([exe], input="\n".join(request) + "\n", text=True,
                          capture_output=True, check=True).stdout.splitlines()
    assert len(rows) == len(cases)
    peaks = [[D(0)] * 3 for _ in NAMES]
    totals = [D(0)] * 6
    rejected = samples = 0
    dark = [{} for _ in NAMES]
    for (i, rgb), line in zip(cases, rows):
        row = list(map(int, line.split()))
        assert len(row) == 14
        if min(rgb) == 0 or max(rgb) >= 16383:
            assert not any(row), (i, rgb, row)
            rejected += 1
            continue
        assert row[1] == 1024 and row[3] == 128
        k, wb, ccm = ideal(profiles[i], rgb)
        errs = (abs(row[0] - k), error(row[2:5:2], wb, 128), error(row[5:], ccm, 512))
        peaks[i] = list(map(max, peaks[i], errs))
        if rgb in ((1, 1, 1), (1, 1, 2), (16382, 16382, 16382)):
            dark[i][rgb] = row[0]
        if rgb[1] != 12000:
            continue
        # Ablate sensor choice, AWB and CCM independently on the same sweep.
        # Each metric is the worst channel/element deviation per sample, in LSB.
        _, shared_wb, shared_ccm = ideal(profiles[0], rgb)
        identity = (512, 0, 0, 0, 512, 0, 0, 0, 512)
        deltas = (errs[1], error((128, 128), wb, 128),
                  error([round(128 * x) for x in shared_wb], wb, 128),
                  errs[2], error(identity, ccm, 512),
                  error([round(512 * x) for x in shared_ccm], ccm, 512))
        totals = [a + b for a, b in zip(totals, deltas)]
        samples += 1
    print(f"cases={len(cases)} rejected={rejected} sweep={samples}")
    assert samples == 4 * 5201 and rejected == 4 * (11**3 - 7**3)
    for i, name in enumerate(NAMES):
        limits = bounds(profiles[i])
        assert all(a <= b for a, b in zip(peaks[i], limits)), (name, peaks[i], limits)
        assert dark[i][(1, 1, 1)] == dark[i][(16382, 16382, 16382)]
        print(name, "max K/Q7/Q9", fmt(peaks[i]), "bounds", fmt(limits),
              "dark K", dark[i][(1, 1, 1)], "->", dark[i][(1, 1, 2)])
    print("mean peak LSB: full / identity / Hi846-only")
    for label, start in (("AWB Q7", 0), ("CCM Q9", 3)):
        means = [s / samples for s in totals[start:start+3]]
        assert means[0] < min(means[1:])
        print(label, fmt(means))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("probe", type=Path)
    parser.add_argument("--refs", type=Path, default=ROOT.parent / "refs")
    args = parser.parse_args()
    check(args.probe.resolve(), args.refs)
