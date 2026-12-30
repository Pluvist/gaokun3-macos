#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Offline Gen1 queue and clock regression. Run with python3 -B after make fetch."""
import argparse
import platform
from pathlib import Path
import subprocess as sp
import sys
import tempfile

TEST = Path(__file__).resolve()
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--root", type=Path, default=TEST.parents[1], help="source tree")
parser.add_argument("--runtime", type=Path, help="optional runtime source under review")
parser.add_argument("--kit", type=Path, help="explicit local QcomIris source snapshot")
parser.add_argument("--sanitize", action="store_true", help="enable ASan and UBSan")
args = parser.parse_args()
native = args.root.resolve() / "board/gaokun3/native"
sys.path.insert(0, str(args.root.resolve() / "tools/_lib"))
import iris
from iris_decode import edit, function


def stage(work):
    if args.kit:
        def local(repo, name):
            if repo != "UniXNU/QcomIris":
                raise ValueError(repo)
            return (args.kit / name).read_bytes()
        iris.source = local
    iris.common(work)
    # The host runs single-threaded. Retain the C fence, omit ARM's DSB on x86.
    transport = work / "IrisQueues.c"
    if platform.machine().lower() in ("amd64", "x86", "x86_64", "i386"):
        code = transport.read_text()
        if '"dsb sy"' in code:
            transport.write_text(edit(code, '__asm__ volatile("dsb sy" ::: "memory");', ''))
    for name in ("QcomIrisSession.h", "QcomIrisBuffers.h", "QcomIrisCore.h", "QcomIrisVpu.h"):
        header = iris.source("UniXNU/QcomIris", "include/" + name).decode()
        if name == "QcomIrisSession.h":
            header = edit(header, '#include "QcomIrisHfi.h"', '#include "GaokunIrisState.h"')
            header = edit(header, 'struct qcom_iris_session {',
                          'struct qcom_iris_session {\n    struct gk_gen1_state g1;')
        elif name == "QcomIrisCore.h":
            header = edit(header, '#include "QcomIrisHfi.h"', '#include "IrisQueues.h"')
        (work / name).write_text(header)
    runtime = (args.runtime or native / "iris/GaokunIrisRuntime.cpp").read_text()
    power = (native / "GaokunVideoPower.h").read_text()
    session = (native / "iris/GaokunIrisSession.cpp").read_text()
    hfi = (native / "GaokunVideoHfi.h").read_text()
    # Compile actual bodies, keeping kernel/firmware dependencies outside the test.
    (work / "core.inc").write_text(iris.section(hfi, "struct iris_core {", "enum Domain"))
    (work / "power.inc").write_text(iris.section(power, "inline constexpr unsigned kVideoOppCount",
                                                 "struct ClockRun {"))
    (work / "session.inc").write_text(
        iris.section(session, "bool valid(", "int fail(") +
        iris.section(session, "gk_gen1_channel channel(", "int waitAck(") +
        iris.section(session, "int notify(", "} // namespace") +
        function(session, "qcom_iris_session_queue_input"))
    (work / "runtime.inc").write_text(
        function(runtime, "computeVideoDemandLocked") + function(runtime, "sessions") +
        function(runtime, "pending") + function(runtime, "drainMessages") + function(runtime, "pump"))


with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    stage(work)
    flags = ["-Wall", "-Wextra", "-Werror", "-O2", "-I", work, "-I", native, "-I", native / "iris"]
    if args.sanitize:
        flags += ["-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    obj = work / "ring.o"
    exe = work / ("queue.exe" if sys.platform == "win32" else "queue")
    sp.run(["clang", "-std=gnu11", *flags, "-c", work / "IrisQueues.c", "-o", obj], check=True)
    sp.run(["clang++", "-std=gnu++20", *flags, TEST.with_suffix(".cpp"), obj, "-o", exe], check=True)
    sys.exit(sp.run([exe], timeout=15).returncode)
