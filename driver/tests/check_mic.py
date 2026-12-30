#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the VA capture wire format and mono HAL helpers without a device."""
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import tomllib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import adsp
from board_drivers import source
from paths import SOURCES_LOCK, upstream_root


def check(work):
    rev = tomllib.loads(SOURCES_LOCK.read_text())["audio_mic"]["commit"]
    repo = upstream_root() / "UniXNU-sheng-latest"
    if not repo.is_dir():
        raise SystemExit("Run python3 tools/fetch.py --audio-mic first")
    for name in ("hal/ShengAudioMic.h", "package/tests/audio_mic_host.c"):
        dest = work / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        r = sp.run(["git", "-C", repo, "show", f"{rev}:{name}"], capture_output=True)
        if r.returncode:
            raise SystemExit("Run python3 tools/fetch.py --audio-mic first")
        dest.write_bytes(r.stdout)
    # Deliberately use the current board v1 control layout, not sheng v2.
    (work/"hal/ShengAudioAbi.h").write_text(source("ShengAudioAbi.h"))
    lib = adsp.stage(work)
    flags = ["-O1", "-g", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
             "-fno-sanitize-recover=all", "-I", work/"hal", "-I", lib,
             "-I", ROOT/"board/gaokun3/native"]
    toolchain = ["xcrun"] if sys.platform == "darwin" else []
    cc = [*toolchain, "clang", "-std=c11", *flags]
    sp.run([*cc, work/"package/tests/audio_mic_host.c", "-lm", "-o", work/"input"], check=True)
    sp.run([work/"input"], check=True)
    objects = []
    for name in ("QcomGpr", "QcomAudioReach"):
        objects.append(work/(name+".o"))
        sp.run([*cc, "-c", lib/(name+".c"), "-o", objects[-1]], check=True)
    sp.run([*toolchain, "clang++", "-std=c++17", *flags, ROOT/"tests/adsp_capture_host.cpp",
            *objects, "-o", work/"capture"], check=True)
    sp.run([work/"capture"], check=True)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        check(Path(temp))
