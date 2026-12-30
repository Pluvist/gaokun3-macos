#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay a restart inside the pinned HAL timestamp callback without a device."""
import argparse
import os
from pathlib import Path
import re
import subprocess as sp
import sys
import tempfile
import tomllib

HERE = Path(__file__).resolve().parent


def check(work, root, patch):
    sys.path.insert(0, str(root / "tools/_lib"))
    from paths import SOURCES_LOCK, upstream_root

    pin = tomllib.loads(SOURCES_LOCK.read_text(encoding="utf-8"))["audio_hal"]["commit"]
    repo = upstream_root() / "UniXNU-pipa-macos27"
    for name in ("userland-shims/audio/macos/PipaAudioPlugIn.c", "package/ShengAudioAbi.h"):
        data = sp.check_output(["git", "-C", repo, "show", f"{pin}:{name}"])
        (work / Path(name).name).write_bytes(data)
    sp.run(["git", "apply", "--no-index", "--whitespace=error", patch.resolve()], cwd=work, check=True)
    source = (work / "PipaAudioPlugIn.c").read_text(encoding="utf-8")

    def section(start, end):
        i = source.index(start)
        return source[i:source.index(end, i)]

    # Pause the writer immediately after it publishes the new frame. The reader
    # hook below also lets a full restart run between two snapshot loads.
    lifecycle = section("static OSStatus StartIO(", "static OSStatus GetZeroTimeStamp(")
    lifecycle, count = re.subn(r"(?m)^([ \t]*gZeroOrigin = [^;\n]+;)$",
                               r"\1\n                probePublication();", lifecycle)
    if count != 1:
        raise ValueError("review StartIO origin publication hook")
    code = (section("static const Float64 kRate", "static AudioServerPlugInHostRef gHost")
            + section("static ShengAudioControl *gControl", "static _Atomic Float32 gVolume")
            + section("static Float64 gHostTicksPerFrame;", "// ---- Kernel service")
            + section("static bool outputReady", "static int connectService")
            + lifecycle
            + "#define gZeroOrigin observedOrigin()\n"
            + section("static OSStatus GetZeroTimeStamp(", "static OSStatus WillDoIOOperation(")
            + "#undef gZeroOrigin\n"
            + section("static inline int16_t toS16", "static OSStatus EndIOOperation("))
    (work / "restart.inc").write_text(code, encoding="utf-8")
    exe = work / ("restart.exe" if os.name == "nt" else "restart")
    sp.run([os.getenv("CC", "clang"), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-I", work, HERE / "audio_hal_restart.c", "-lm", "-o", exe], check=True)
    return sp.run([exe], timeout=5).returncode


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=HERE.parent)
    parser.add_argument("--patch", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        sys.exit(check(Path(tmp), args.root, args.patch or
                       args.root / "board/gaokun3/patches/pipa/audio-hal.patch"))
