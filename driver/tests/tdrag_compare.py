# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the pointer replay with python -B tests/tdrag_compare.py [--baseline bb4eecf]."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
NATIVE = Path("board/gaokun3/native")
HEADERS = ("GaokunTouchPointer.h", "GaokunTouchStats.h", "GaokunLidStandby.h",
           "PianoTouch/TouchGesture.h", "PianoTouch/TouchHid.h")


def replay(work, include, label):
    output = work / (label + (".exe" if os.name == "nt" else ""))
    subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O2",
                    "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti",
                    "-I", include, ROOT / "tests/tdrag_host.cpp", "-o", output], check=True)
    result = subprocess.run([output], stdout=subprocess.PIPE, text=True)
    # Baseline assertion failures are useful data. A crash is always an error.
    lines = result.stdout.splitlines()
    if result.returncode == 1 and label == "baseline" and lines:
        failures = sum(line.startswith("FAIL ") for line in lines)
        if failures and lines[-1] == f"tdrag failures={failures}":
            print("\n".join(line for line in lines if not line.startswith("FAIL ")), flush=True)
            return
    print(result.stdout, end="", flush=True)
    result.check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", help="Git revision for the optional earlier run")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="tdrag-") as tmp:
        work = Path(tmp)
        if args.baseline:
            revision = subprocess.check_output(
                ["git", "rev-parse", "--verify", "--end-of-options", args.baseline + "^{commit}"],
                cwd=ROOT, text=True).strip()
            for name in HEADERS:
                dest = work / name
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(subprocess.check_output(
                    ["git", "show", f"{revision}:{NATIVE.as_posix()}/{name}"], cwd=ROOT))
            print("Baseline", revision, flush=True)
            replay(work, work, "baseline")
        print("Working tree", flush=True)
        replay(work, ROOT / NATIVE, "current")


if __name__ == "__main__":
    main()
