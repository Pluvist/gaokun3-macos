#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Join the existing generated EC and DSI mocks at the real lid callback."""

import argparse
import contextlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest import mock

HERE = Path(__file__).resolve().parent


def section(text, start, stop):
    i = text.index(start)
    return text[i:text.index(stop, i)]


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError(f"standby fixture changed at {old!r}")
    return text.replace(old, new)


def generate(fixture, work, kind):
    # Reuse the fixture's own MMIO substitutions. Stop at its compile boundary.
    name = {"ec": "ec_recovery_and_lid_optout", "bl": "backlight_recovery_and_midfade"}[kind]
    with mock.patch.object(fixture, "tempfile") as tmp, mock.patch.object(fixture, "subprocess") as proc:
        tmp.TemporaryDirectory.return_value = contextlib.nullcontext(work)
        getattr(fixture.TestLidStandby(), f"test_generated_{name}_under_asan")()
        assert proc.run.call_args_list[0].args[0][0] == "clang++"
    return (work / f"harness_{kind}.cpp").read_text(encoding="utf-8")


def join(ec, bl):
    # Share the EC fixture clock, boot arguments and kmod. Dispatch MMIO by address.
    ec = ec[:ec.index("static void replayLidGaps(")]  # omit the EC-only test driver
    ec = replace_once(ec, '!strcmp(arg, "gaokun-ec")', '(!strcmp(arg, "gaokun-ec") || !strcmp(arg, "gaokun-bl"))')
    ec = ec.replace(section(ec, "static std::vector<bool> gBacklightLidEvents", "enum class BatMode"), "")
    ec = ec.replace(section(ec, "static void assertNoSyntheticKeys", "void IODelay"), "")
    ec = ec.replace(section(ec, "void IOSleep(", "static uint32_t gFakeGcc"), "")
    ec = replace_once(ec, "void *mock_map_range(", "static void *ec_map_range(")
    ec = replace_once(ec, "if (o == 0x0610U) {", """if (o == 0x0610U) {
            if (gReadWait && !gCancelDone) { --gReadWait; ++gWaited; return 0U; }""")
    ec = replace_once(ec, "gRxWordIdx = 0U;\n        }", """gRxWordIdx = 0U;
            if (gLastReqReg == 0x80U && gLidConsumed) {
                if (gLidConsumed == 2 && gBeforeReplyMs) {
                    gSleepNs += uint64_t(gBeforeReplyMs) * 1000000ULL;
                    gBeforeReplyMs = 0;
                }
                const char c = gTrace[gLidConsumed - 1];
                gReadWait = c == 'T' ? 50000 : c == 'D' ? 49999 : 0;
            }
        }""")
    bl = (bl[:bl.index("kmod_info_t g_kernel")] +
          section(bl, 'extern "C" int gaokun_backlight_sysctl_anchor', "static uint64_t gNowNs") +
          section(bl, "static std::vector<bool> gPerfPanelOffEvents", "int main("))
    bl = replace_once(bl, "void *mock_map_range(uint64_t base, uint64_t) {",
                    "void *mock_map_range(uint64_t base, uint64_t) {\n"
                    "    if (auto *mapped = ec_map_range(base, 0)) return mapped;")
    return ("static const char *gTrace;\nstatic unsigned gReadWait, gWaited, gBeforeReplyMs;\n" +
            ec + "\n" + bl)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=HERE.parent)
    ap.add_argument("--patches", type=Path, help="override the two local r35 patches")
    ap.add_argument("--baseline", action="store_true", help="assert the original failure signatures")
    ap.add_argument("--suite", choices=("all", "ec", "wake", "stock"), default="all",
                    help="all runs both replay suites, stock runs the original generated host tests")
    ap.add_argument("--sanitize", action="store_true", help="enable ASan/UBSan in the joint replay")
    args = ap.parse_args()
    root = args.root.resolve()
    sys.path.insert(0, str(root / "tests"))
    import test_lid_standby as fixture
    drivers = fixture.board_drivers
    os.environ["GIT_NO_LAZY_FETCH"] = "1"
    with tempfile.TemporaryDirectory() as td:
        work = Path(td)
        def prepare(out):
            for name, patch in (("GaokunBacklight", "backlight"), ("GaokunEcBattery", "battery")):
                filename = name + ".cpp"
                (out / filename).write_text(drivers.source(filename), encoding="utf-8", newline="\n")
                patches = args.patches or (drivers.ROOT / "patches/r35")
                subprocess.run(["git", "apply", "--no-index", (patches / (patch + ".patch")).resolve()],
                               cwd=out, check=True)

        with mock.patch.object(drivers, "prepare", prepare):
            if args.suite == "stock":
                case = fixture.TestLidStandby()
                case.test_generated_backlight_recovery_and_midfade_under_asan()
                case.test_generated_ec_recovery_and_lid_optout_under_asan()
                return
            ec = generate(fixture, work / "ec", "ec")
            bl = generate(fixture, work / "bl", "bl")
        host = work / "host.cpp"
        host.write_text(join(ec, bl) + (HERE / "lid_power_replay.inc").read_text(encoding="utf-8"),
                        encoding="utf-8")
        exe = work / ("replay.exe" if os.name == "nt" else "replay")
        sanitize = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", *sanitize,
                        "-I", work / "ec/stubs", "-I", drivers.ROOT / "native",
                        work / "ec/gen/GaokunEcTest.cpp", work / "bl/gen/GaokunBacklightTest.cpp",
                        host, "-o", exe], check=True, cwd=work)
        # O/C = valid open/closed, T = real read timeout, D = last-poll success,
        # N = NACK, S = close sample followed by simulated suspend.
        def run(trace, power="battery", busy=0, scenario="normal", gap_ms=0, expected=""):
            subprocess.run([exe, trace, power, "original" if args.baseline else "fixed",
                            str(busy), scenario, str(gap_ms), expected], check=True, timeout=10, cwd=work)

        if args.suite != "wake":
            for power in ("battery", "ac", "invalid"):
                for trace in ("OTTTTTTOO", "ONCNOO", "ODDO", "OCCNTTTOO", "OCTTTC", "COO",
                              "OCTC", "OCNC", "OCTTC", "OSCO", "OCCOO", "OCCOOOO", "OCCTTTTTT",
                              "OCTCCOO", "OCCOTO", "OCCOTOO", "OCTCTCTCCOO", "TTTCOO", "TTTTTT"):
                    run(trace, power)
                run("OCCOOT", power, scenario="optout")
            # Reject the voltage sample at reopen, then publish on the next
            # scheduled status tick. Distinguish battery metadata from IOPM.
            run("OCC" + "O" * 18, scenario="stale")
            if not args.baseline:
                # Hold the third read until the exact interval since the second.
                # Two nominal periods imply that one poll was missed.
                for power in ("battery", "ac", "invalid"):
                    run("OCCOO", power, scenario="read-gap", gap_ms=499, expected="OOCCO")
                    run("OCCO", power, scenario="read-gap", gap_ms=500, expected="OOOO")
                    # Resume inside the first read's pacing sleep. Its reply
                    # predates suspend even if the next worker tick is timely.
                    run("OCCO", power, scenario="first-tail", gap_ms=1500, expected="OOOO")
                    run("OCCCOO", power, scenario="first-tail", gap_ms=1500, expected="OOOCCO")
                    # A hold before receiving the first reply leaves both
                    # received samples fresh. Confirm the real close on time.
                    run("OCCOO", power, scenario="before-reply", gap_ms=1500, expected="OOCCO")
                    # Additional stalls between polls, independent of bus pacing.
                    run("OCCO", power, scenario="panel", gap_ms=251, expected="OOOO")
                    run("OCCO", power, scenario="suspend", gap_ms=59000, expected="OOOO")
                    run("OCCCOO", power, scenario="suspend", gap_ms=1500, expected="OOOCCO")
                    run("COTOTO", power, scenario="suspend", gap_ms=1500, expected="CCCCCO")
                for power in ("battery", "ac"):
                    run("OCCCOO", power, scenario="switch", gap_ms=1000, expected="OOOCCO")
        if args.suite != "ec":
            for busy in (1, 4, 12, 15, 16, 17, 18, 19, 20, 1000):
                run("OTTOOOOO", busy=busy)
            for ms in (32, 33, 60, 72, 73, 74, 82, 83, 182, 183, 332, 333, 500, 532, 533, 5000):
                run("OCCOO", "ac", ms, "timed")
            for scenario in ("sleep", "retarget", "partial", "hard"):
                run("OCCOO", "battery", 60, scenario)
            run("OCCOOCCOO", "battery", 60, "reclose")


if __name__ == "__main__":
    main()
