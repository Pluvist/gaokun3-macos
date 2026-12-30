# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build and run the actual header-only RAW route, with checks enabled."""
import os
from pathlib import Path
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[1]
    cxx = os.environ.get("CXX", "clang++")
    flags = ["-std=c++17", "-Wall", "-Wextra", "-Werror", "-UNDEBUG",
             "-I", "board/gaokun3/native"]
    builds = {
        "O2": ["-O2", "-fno-rtti", "-fno-exceptions"],
        "ASan": ["-O1", "-g", "-fsanitize=address", "-fno-omit-frame-pointer"],
    }
    subprocess.run([cxx, "--version"], check=True)
    with tempfile.TemporaryDirectory(prefix="hisp-", dir=root) as tmp:
        env = dict(os.environ, TEMP=tmp, TMP=tmp, TMPDIR=tmp)
        for name, extra in builds.items():
            binary = Path(tmp) / ("hisp.exe" if os.name == "nt" else "hisp")
            cmd = [cxx, *flags, *extra, "tests/hisp_raw_route.cpp", "-o", str(binary)]
            print(" ".join(cmd[:-2]), flush=True)
            subprocess.run(cmd, cwd=root, env=env, check=True)
            subprocess.run([str(binary)], cwd=root, env=env, check=True)
            print(name, "PASS", flush=True)


if __name__ == "__main__":
    main()
