#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the two M9 governor workers on a shared virtual clock (python -B thermal_pair_host.py)."""
import argparse
import json
import os
import subprocess
import tempfile
from pathlib import Path

from perf_loop_host import NATIVE, build_fixture

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
GPU = ROOT / "gpu/native"


def between(source, start, end):
    return source[source.index(start):source.index(end, source.index(start))]


def prepare(work):
    build_fixture(work)
    cpu = (work / "perf_fixture.inc").read_text(encoding="utf-8")
    gpu = (ROOT / "tests/ecogpu_host.cpp").read_text(encoding="utf-8")
    # Use the actual DCVS panel callback from GaokunDcvs.inc.
    cpu = cpu.replace("void gaokun_dcvs_set_panel_off(bool) {}", "")
    fixture = (
        between(cpu, "#include <assert.h>", "static unsigned gMockGpuLevel") +
        between(cpu, "static uint32_t gEpssRegs", "static uint64_t gNowNs") +
        between(cpu, "static void syncObservedFromVotes()", 'extern "C" kern_return_t mock_host_statistics') +
        between(cpu, "static void initMockHardware()", "int main(") +
        between(gpu, "using namespace gaokun;", "using event_t") +
        between(gpu, "bool preemption_enabled()", "int kernel_thread_start(") +
        between(gpu, "int AdrenoHfiExchange(", "unsigned gaokun_gpuss_temperature(") +
        between(gpu, 'extern "C" bool gaokun_ifpc_active()', 'static bool frameBudget;') +
        between(gpu, "namespace gaokun::telemetry {", '#include "GaokunDcvs.inc"'))
    hz = json.loads((ROOT / "board/a690-live.json").read_bytes())["freq_hz"][:6]
    assert len(hz) == 6 and all(v % 1000000 == 0 for v in hz)
    fixture += "\nconstexpr unsigned mhz[] = {0," + ",".join(str(v // 1000000) for v in hz) + "};\n"
    (work / "thermal_pair.inc").write_text(fixture, encoding="utf-8")
    (work / "kern/cpu_data.h").touch()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        prepare(work)
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        exe = work / ("pair.exe" if os.name == "nt" else "pair")
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-pthread",
                        "-DGK3_MAIN=1", "-Wall", "-Wextra", "-Werror", *flags, "-I", work,
                        "-I", NATIVE, "-I", GPU, work / "perf.cpp", HERE / "thermal_pair_host.cpp",
                        "-o", exe], check=True)
        # Run the original L2/120 ms traces with the explicit rollback.
        # Replay resume and mixed touch/thermal events with frame budgeting too.
        for scenario in ("steady", "rebase", "missing", "unknown", "falling", "standby",
                         "frozen", "recovery", "delayed", "retained", "regained",
                         "resume-pair", "resume-anchor", "resume-lost", "resume-release",
                         "resume-partial", "resume-below", "mixed-hot", "mixed-first",
                         "mixed-mid", "mixed-late"):
            subprocess.run([exe, scenario], check=True, timeout=12)
            if scenario.startswith(("resume-", "mixed-")):
                subprocess.run([exe, scenario, "--frame"], check=True, timeout=12)
