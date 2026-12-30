# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run python -B tests/gaokun_live_resume_host.py [--cxx clang++] [--source FILE]."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile


HERE = Path(__file__).resolve()
SOURCE = HERE.parents[1] / "gpu/native/GaokunLivePresent.inc"


def extract(panel, start, end):
    if panel.count(start) != 1:
        raise ValueError(f"expected one production definition for {start!r}")
    pos = panel.index(start)
    return panel[pos:panel.index(end, pos)]


def run(args):
    raw = args.source.read_bytes()
    print("GaokunLivePresent.inc sha256", hashlib.sha256(raw).hexdigest(), flush=True)
    panel = raw.decode("utf-8").replace("\r\n", "\n")
    # Keep convert and the complete outer decision intact, including both scan modes.
    # Only the three ARM store barriers need a host equivalent on x86.
    convert = extract(panel, "    bool convert(Desktop &", "\n};\nLivePanel *livePanel;")
    convert, replaced = re.subn(r'__asm__ volatile\("dsb sy"\s*:::\s*"memory"\);',
                                "__atomic_thread_fence(__ATOMIC_SEQ_CST);", convert)
    if replaced != 3:
        raise ValueError("review convert host barriers before running this revision")
    members = (
        extract(panel, "    bool parallel=false", "#if GK3_MAIN")
        + extract(panel, "    bool flipRequested=false", "#endif")
        + extract(panel, "    unsigned delivered[", "#if GK3_MAIN\n    // The descriptor remains")
        + convert
    )
    entry = extract(panel, 'extern "C" int gaokun_live_present(', "\n}\n") + "\n}\n"
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        (tmp / "members.inc").write_text(members, encoding="utf-8")
        (tmp / "entry.inc").write_text(entry, encoding="utf-8")
        exe = tmp / "live_resume.exe"
        env = os.environ.copy()
        env.update(TMP=str(tmp), TEMP=str(tmp), TMPDIR=str(tmp))
        if os.name == "nt" and Path(args.cxx).is_file():
            env["PATH"] = str(Path(args.cxx).resolve().parent) + os.pathsep + env["PATH"]
        flags = ["-fsanitize=undefined", "-fsanitize-trap=undefined"] if args.ubsan else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", *flags,
                        "-DGK3_MAIN=1", "-I", tmp, HERE.with_suffix(".cpp"), "-o", exe],
                       check=True, timeout=60, env=env)
        subprocess.run([exe], check=True, timeout=15, env=env)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--source", type=Path, default=SOURCE)
    parser.add_argument("--ubsan", action="store_true", help="Clang UBSan in trap mode")
    run(parser.parse_args())
