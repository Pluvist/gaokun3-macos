# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run python -B tests/evm_source_host.py [--baseline bb4eecf] [--sanitize]."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def run(args):
    def source(name):
        path = f"gpu/native/{name}"
        if args.baseline:
            return subprocess.check_output(
                ["git", "show", f"{args.baseline}:{path}"], cwd=ROOT, encoding="utf-8"
            )
        return (ROOT / path).read_text(encoding="utf-8")

    # Build the real page comparison and completion gate without generated
    # shaders, XNU, ring operations or device access.
    rotate = source("GaokunLiveRotate.h")
    present = source("GaokunLivePresent.inc")
    pages = rotate.index("template<class Span>\nbool samePages(")
    publish = present.index("if(postFenceRequested && !job.input8 && descriptorMatched")
    with tempfile.TemporaryDirectory() as work:
        tmp = Path(work)
        for name, body in {
            "evm_vm.inc": source("GaokunLiveVm.inc"),
            "evm_pages.inc": rotate[pages:rotate.index("template<class Memory> struct Presenter", pages)],
            "evm_completion.inc": present[publish:present.index("#endif", publish)],
        }.items():
            (tmp / name).write_text(body, encoding="utf-8")
        out = tmp / "evm.exe"
        flags = ["-DEVM_LIVE"]
        if args.baseline:
            flags.append("-DEVM_BASELINE")
        if args.sanitize:
            flags.extend(["-fsanitize=address,undefined", "-fno-sanitize-recover=all"])
        subprocess.run(
            [args.cxx, "-std=c++17", "-O2", "-pthread", "-Wall", "-Wextra", "-Werror",
             *flags, "-I", tmp, ROOT / "tests/evm_source_host.cpp", "-o", out],
            check=True,
        )
        subprocess.run([out], check=True, timeout=20)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", help="Run the original ordered scan from this Git revision")
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    run(parser.parse_args())
