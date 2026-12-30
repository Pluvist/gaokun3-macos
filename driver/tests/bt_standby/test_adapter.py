# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the actual BlueTool handler without dispatch, macOS, or device access."""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=HERE.parents[1] / "board/gaokun3/bluetooth")
    parser.add_argument("--standby", type=Path, help="optional alternate standby.h")
    parser.add_argument("--work", type=Path, help="parent of the temporary build directory")
    args = parser.parse_args()
    source = args.source.resolve()
    tool = (source / "BlueTool.c").read_text(encoding="utf-8")
    handler = tool[tool.index("static int power_on(void)"):tool.index('#include "lifecycle.h"')]
    device, imports = re.subn(r"^#include <(?:sys/ioctl|sys/stat|fcntl)\.h>$", "",
                              (source / "device.h").read_text(encoding="utf-8"), flags=re.M)
    if (imports != 3 or handler.count('#include "device.h"') != 1 or
            device.count('#include "standby.h"') != 1 or device.count('#include "owner.h"') != 1):
        raise RuntimeError("Review BlueTool and devfs imports against the host fixture")
    with tempfile.TemporaryDirectory(dir=args.work) as temp:
        work = Path(temp).resolve()
        (work / "adapter.inc").write_text(handler, encoding="utf-8")
        (work / "device.h").write_text(device, encoding="utf-8")
        if args.standby:
            (work / "standby.h").write_bytes(args.standby.read_bytes())
        exe = work / ("adapter.exe" if os.name == "nt" else "adapter")
        env = dict(os.environ, TMP=str(work), TEMP=str(work), TMPDIR=str(work))
        subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O1",
                        "-I", work, "-I", source, HERE / "adapter.c", "-o", exe],
                       env=env, check=True)
        failures = []
        for scenario in ("park", "wake", "bad-phase", "denied", "post-open",
                         "stop-missing", "lost-ready", "bad-descriptor",
                         "active-replay", "active-offline", "active-stop", "active-handoff"):
            print("Testing", scenario, flush=True)
            result = subprocess.run([exe, scenario], env=env, timeout=10,
                                    stderr=subprocess.PIPE, text=True)
            if result.returncode:
                print(result.stderr, end="", flush=True)
                failures.append(scenario)
        if failures:
            raise SystemExit("Failed scenarios: " + ", ".join(failures))


if __name__ == "__main__":
    main()
