# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay overlapping producers through the UBWC presenter and display discard callback."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, default=HERE.parents[1])
    cli.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    cli.add_argument("--ubsan", action="store_true")
    args = cli.parse_args()
    root = args.root.resolve()
    display = root / "board/gaokun3/display"
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(root / "tests"))
    from ubwc_resume_cycle import sources, part

    host = (root / "tests/ubwc_resume_cycle.cpp").read_text(encoding="utf8")
    fixture = part(host, "#include <algorithm>", "// The first retry leaves a post.")
    # A more specific overload than the fixture's fallback ellipsis. Only the
    # scheduler double changes. Keep waitOutside and the presenter unmodified.
    hook = "bool gaokun_wait_slice(std::nullptr_t,unsigned,unsigned,unsigned *);\n"
    if fixture.count("struct LivePanel {") != 1:
        raise ValueError("review the LivePanel scheduler adapter")
    fixture = fixture.replace("struct LivePanel {", hook + "struct LivePanel {")
    stats = (root / "gpu/native/GaokunStats.inc").read_text(encoding="utf8")
    patch = (display / "live-rotate.patch").read_text(encoding="utf8")
    added = "\n".join(line[1:] for line in patch.splitlines() if line.startswith("+"))
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        for name in ("sys/systm.h", "IOKit/IOLib.h"):
            (tmp / name).parent.mkdir(exist_ok=True)
            (tmp / name).touch()
        for name, body in sources(root):
            (tmp / name).write_text(body, encoding="utf8")
        (tmp / "fixture.inc").write_text(fixture, encoding="utf8")
        (tmp / "query.inc").write_text(part(stats, "static bool readGaokunFences(",
                                            'extern "C" void gaokun_client_sample('), encoding="utf8")
        (tmp / "guard.inc").write_text(part(added, "        struct ScanGuard {",
                                            "        // gpuWrote already"), encoding="utf8")
        (tmp / "discard.inc").write_text(part(added, "                        if(liveResult<0)",
                                              "                        if((deferFlush"), encoding="utf8")
        exe = tmp / "ubwc_visible.exe"
        flags = ["-fsanitize=undefined", "-fsanitize-trap=undefined"] if args.ubsan else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-pthread", "-Wall", "-Wextra", "-Werror",
                        "-UNDEBUG", "-DGK3_MAIN=1", *flags, "-I", tmp, "-I", root / "gpu/native",
                        "-I", display, HERE.with_suffix(".cpp"), "-o", exe], check=True, timeout=60)
        subprocess.run([exe], check=True, timeout=20)


if __name__ == "__main__":
    main()
