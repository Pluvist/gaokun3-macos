#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Replay two Gen1 sessions over the pinned queue, simulated firmware and clock."""
import argparse
import os
from pathlib import Path
import platform
import subprocess as sp
import sys
import tempfile

TEST = Path(__file__).resolve()
ROOT = TEST.parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import iris
from iris_decode import edit, function
import iris_vt


def prepare(work):
    native = ROOT / "board/gaokun3/native/iris"
    # Use the same locked git blobs and transformations as the VT image.
    iris.common(work)
    vt = iris_vt.stage(work)
    transport = work / "IrisQueues.c"
    if platform.machine().lower() in ("amd64", "x86", "x86_64", "i386", "i686"):
        # No ARM instructions on the host. Keep the portable memory fence.
        code = transport.read_text(encoding="utf-8")
        transport.write_text(edit(code, '__asm__ volatile("dsb sy" ::: "memory");', ''),
                             encoding="utf-8")
    kit = "UniXNU/QcomIris"
    (work / "QcomIrisBuffers.h").write_bytes(iris.source(kit, "include/QcomIrisBuffers.h"))
    base = iris.source(kit, "src/IrisSession.c").decode()
    media = (vt / "IrisMedia.cpp").read_text(encoding="utf-8")
    device = (vt / "IrisDeviceInternals.inc").read_text(encoding="utf-8")
    session = (native / "GaokunIrisSession.cpp").read_text(encoding="utf-8")
    runtime = (native / "GaokunIrisRuntime.cpp").read_text(encoding="utf-8")

    def body(source, token):
        start = source.index(token)
        return source[start:source.index("\n}", start) + 2] + "\n"

    # Keep the real waiter, dispatch and cleanup paths. Stub only the surrounding
    # platform and Gen1 packet layout in the companion file.
    parts = [
        "#define fail kit_fail\n", function(base, "fail"),
        body(base, "void qcom_iris_session_fail("), "#undef fail\n",
        body(base, "static void destroy_internal(").replace("static void destroy_internal", "void gk_iris_free"),
        body(runtime, "void abortCore("),
        iris.section(runtime, 'extern "C" void gk_iris_quarantine(', "bool QcomIrisDeviceReady("),
        body(runtime, "bool releaseLease("), body(runtime, "void QcomIrisDeviceRelease("),
        function(device, "QcomIrisDeviceWait"), function(device, "QcomIrisDeviceReleaseInternal"),
    ]
    for token in ("bool opWait(", "void opRelease("):
        line, = (s for s in media.splitlines() if s.startswith(token))
        parts.append(line + "\n")
    parts += [
        iris.section(session, "constexpr unsigned timeoutMs", "constexpr qcom_iris_buffer inputTypes"),
        iris.section(session, "bool valid(", "int alloc("),
        body(session, "int stopHardware("), body(session, "int replyInput("),
        body(session, "int replyPicture("),
        iris.section(session, "int complete(", "} // namespace"),
        body(session, 'extern "C" int gk_iris_reply('),
        session[session.index('extern "C" int qcom_iris_session_stop('):],
        body(runtime, "bool pending("), body(runtime, "bool drainMessages("),
    ]
    (work / "replay.inc").write_text("".join(parts), encoding="utf-8")
    return vt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kit", type=Path, help="local QcomIris git repository")
    parser.add_argument("--sheng", type=Path, help="local UniXNU-sheng git repository")
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    repos = {"QcomIris": args.kit, "UniXNU-sheng-latest": args.sheng}
    fallback = iris.upstream_repo
    iris.upstream_repo = lambda name: repos.get(name) or fallback(name)
    os.environ["GIT_NO_LAZY_FETCH"] = "1"
    with tempfile.TemporaryDirectory(prefix="iris-close-") as temp:
        work = Path(temp)
        vt = prepare(work)
        native = ROOT / "board/gaokun3/native"
        flags = ["-Wall", "-Wextra", "-Werror", "-O1", "-I", work, "-I", vt,
                 "-I", native / "iris", "-I", native]
        if args.sanitize:
            flags += ["-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        obj = work / "ring.o"
        exe = work / ("teardown.exe" if os.name == "nt" else "teardown")
        sp.run(["clang", "-std=gnu11", *flags, "-c", work / "IrisQueues.c", "-o", obj], check=True)
        sp.run(["clang++", "-std=c++20", *flags, TEST.with_suffix(".cpp"), obj, "-o", exe], check=True)
        sp.run([exe], check=True, timeout=15)


if __name__ == "__main__":
    main()
