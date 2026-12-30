# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the real LivePanel conversion, blank and resume paths with the DPU host bus."""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile


HERE = Path(__file__).resolve()


def part(text, start, end):
    if text.count(start) != 1:
        raise ValueError(f"expected one definition of {start!r}")
    pos = text.index(start)
    return text[pos:text.index(end, pos)]


def sources(root):
    def read(name):
        return (root / name).read_text(encoding="utf-8")

    # Share the CP, mapping, guard and source doubles with the single-mode test.
    # The synchronous Scan double and its assumed job-slot/page correspondence
    # do not apply across a real restore. Use both production Scanouts instead.
    host = read("tests/gaokun_live_resume_host.cpp")
    buses = read("tests/ubwc4_dpu8_rot_host.cpp")
    # The real A2D encoder validates the address range and page alignment.
    # Give the synthetic import a valid source VA instead of its sentinel.
    if host.count("va=55;") != 1:
        raise ValueError("review mock compositor source address")
    host = host.replace("va=55;", "va=gkproof::frameBase;")
    yield "adapters.inc", (
        part(host, "#include <cassert>", "namespace packed {")
        + part(host, "struct Hardware {", "namespace gkproof {")
        + part(host, "bool gaokun_live_take() {", "void gaokun_release_scan(")
        + part(host, "uint64_t kvtophys(", "struct Job {")
        + part(host, "namespace gkpanel {", "namespace nm::blit {")
        + part(host, "namespace gkcache {", "namespace ubwc4 {")
        + part(host, "namespace ubwc_trial {", "bool gaokun_wait_rotation(")
        + part(host, "bool gaokun_descriptor_source()", "bool gaokun_descriptor_isolated()")
        + part(host, "bool gaokun_wc_pages(", "struct TrialBus {")
        + part(buses, "struct MockMdssBus", "// Unpack canonical")
    )
    panel = read("gpu/native/GaokunLivePresent.inc")
    members = (
        part(panel, "    bool parallel=false", "    ReadBus trialMdss")
        + "#endif\n"
        + part(panel, "    bool ubwcScanRequested=false", "    uint32_t ubwcDbg")
        + part(panel, "    bool flipRequested=false", "#endif")
        + part(panel, "    unsigned delivered[", "\n};\nLivePanel *livePanel;")
    )
    # Match the existing host port of the three AArch64 barriers in convert().
    members, count = re.subn(r'__asm__ volatile\("dsb sy"\s*:::\s*"memory"\);',
                             "__atomic_thread_fence(__ATOMIC_SEQ_CST);", members)
    if count != 3:
        raise ValueError("review host barriers for this revision")
    yield "members.inc", members
    yield "entry.inc", panel[panel.index("LivePanel *livePanel;"):]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, default=HERE.parents[1])
    cli.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    cli.add_argument("--ubsan", action="store_true")
    cli.add_argument("--repeat", type=int, default=1, help="run this many times after one compilation")
    args = cli.parse_args()
    if args.repeat < 1:
        cli.error("--repeat must be positive")
    root = args.root.resolve()
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        for name in ("sys/systm.h", "IOKit/IOLib.h"):
            (tmp / name).parent.mkdir(exist_ok=True)
            (tmp / name).touch()
        for name, body in sources(root):
            (tmp / name).write_text(body, encoding="utf-8")
        env = os.environ.copy()
        env.update(TMP=str(tmp), TEMP=str(tmp), TMPDIR=str(tmp))
        if os.name == "nt" and Path(args.cxx).is_file():
            env["PATH"] = str(Path(args.cxx).resolve().parent) + os.pathsep + env["PATH"]
        flags = ["-fsanitize=undefined", "-fsanitize-trap=undefined"] if args.ubsan else []
        exe = tmp / "ubwc_resume_cycle.exe"
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-pthread", "-Wall", "-Wextra",
                        "-Werror", "-DGK3_MAIN=1", *flags, "-I", tmp, "-I", root / "gpu/native",
                        "-I", root / "board/gaokun3/display", HERE.with_suffix(".cpp"), "-o", exe],
                       check=True, timeout=60, env=env)
        for _ in range(args.repeat):
            subprocess.run([exe], check=True, timeout=20, env=env)


if __name__ == "__main__":
    main()
