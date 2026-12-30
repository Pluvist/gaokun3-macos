#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay HID readings and probe the R35 backlight API without a lux policy.

Requires the local pinned R35 source. Only IOKit, time, sample input and MMIO
are simulated. The two fixtures have distinct IOKit ABIs, so pass observations
between host processes. No CoreBrightness behavior is inferred or synthesized.
"""

import argparse
import contextlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest import mock

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=HERE.parent)
    ap.add_argument("--sanitize", action="store_true")
    args = ap.parse_args()
    root = args.root.resolve()
    sys.path.insert(0, str(root / "tests"))
    import lid_power_replay as replay
    import test_lid_standby as lid
    import test_slpi_als_integration as als

    drivers = lid.board_drivers
    os.environ["GIT_NO_LAZY_FETCH"] = "1"
    if not (drivers.R35 / ".git").exists():
        ap.error("local pinned Gaokun3-UniXNU checkout required")

    def prepare(out):
        name = "GaokunBacklight.cpp"
        (out / name).write_text(drivers.source(name), encoding="utf-8", newline="\n")
        subprocess.run(["git", "apply", "--no-index", drivers.ROOT / "patches/r35/backlight.patch"],
                       cwd=out, check=True)

    def build(work, fixture, source, name):
        # Keep the upstream stubs and hardware substitutions. Replace only
        # the fixture's test driver, leaving the original test suite intact.
        if fixture.count("int main(") != 1:
            raise RuntimeError(f"unexpected {name} fixture entry point")
        host = work / "trace.cpp"
        host.write_text(fixture.split("int main(")[0] + (HERE / name).read_text(encoding="utf-8"),
                        encoding="utf-8")
        exe = work / ("trace.exe" if os.name == "nt" else "trace")
        san = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", *san,
                        "-I", work / "stubs", "-I", drivers.ROOT / "native",
                        host, source, "-o", exe], cwd=work, check=True)
        return exe

    with tempfile.TemporaryDirectory() as td:
        sensor, panel = Path(td) / "als", Path(td) / "bl"
        # Stop the existing ALS fixture at the compiler boundary.
        with mock.patch.object(als, "tempfile") as tmp, mock.patch.object(als, "subprocess"):
            tmp.TemporaryDirectory.return_value = contextlib.nullcontext(sensor)
            als.TestSlpiAlsIntegration().test_real_gaokun_slpi_als_cpp_under_asan()
        codec = (root / "tests/gaokun_slpi_codec_host.cpp").read_text(encoding="utf-8")
        packet = replay.section(codec, "std::vector<uint8_t> buildIndicationQmi(",
                                "void testQmiCodecAndTcs3701(")
        (sensor / "qmi_packet.inc").write_text(packet, encoding="utf-8")
        fixture = (sensor / "slpi_als_integration_host.cpp").read_text(encoding="utf-8")
        hid = build(sensor, fixture, als.NATIVE / "GaokunSlpiAls.cpp", "als_backlight_hid.inc")
        subprocess.run([hid, "disabled"], check=True, timeout=10, cwd=sensor)
        trace = subprocess.run([hid, "enabled"], check=True, timeout=10, cwd=sensor,
                               stdout=subprocess.PIPE, text=True).stdout
        with mock.patch.object(drivers, "prepare", prepare):
            fixture = replay.generate(lid, panel, "bl")
        # R35 GaokunBacklight.cpp kRegDmaLen is 0x04C. Correct the older
        # fixture's 0x048 observation in memory only. The driver is unchanged.
        length = "h.regs[0x04CU / 4U]"
        fixture = fixture.replace("len = h.regs[0x048U / 4U]", "len = " + length)
        # Also record the FIFO at the second controller's trigger.
        fixture = replay.replace_once(fixture, "static std::vector<DcsEvent> gDcsLog;",
                                     "static std::vector<DcsEvent> gDcsLog, gDcs1;")
        fixture = replay.replace_once(
            fixture, "if (idx == 0) {\n            ++gDsi0WrCount;",
            "if (idx == 1) gDcs1.push_back({h.fifo[0], h.fifo[1], " + length + "});\n"
            "        if (idx == 0) {\n            ++gDsi0WrCount;")
        bl = build(panel, fixture, panel / "gen/GaokunBacklightTest.cpp", "als_backlight_dsi.inc")
        subprocess.run([bl], input=trace, text=True, check=True, timeout=10, cwd=panel)
        print("HID trace (lux, '-' = no reading):", " ".join(trace.split()).replace("-1", "-"))


if __name__ == "__main__":
    main()
