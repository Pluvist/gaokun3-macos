# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the SLPI worker's receive, publication and reader code with two clocks."""
import os
from pathlib import Path
import subprocess
import tempfile
import tomllib
import unittest

ROOT = Path(__file__).resolve().parents[1]
SHENG = ROOT / ".build/src/UniXNU-sheng"
NATIVE = Path("board/gaokun3/native")


def snapshot_source(text):
    def span(a, b):
        start = text.index(a)
        return text[start:text.index(b, start)]

    # Preserve the worker's actual time capture and the critical section that
    # publishes the live sample. Omit unrelated DMA, SMEM and diagnostic fields.
    return "\n".join([
        span("IOLock      *gSnapLock", "struct SmemWindow"),
        span("uint64_t monotonicMs()", "void wakeSlpi("),
        "struct SlpiRuntime { QrtrRouter qrtr; QrtrTxQueue qrtrTx; SscController ssc;",
        "uint32_t ipcrtrUp = 0; int error = 0;",
        span("uint32_t lastAlsMeasCnt", "volatile uint8_t *smemVa"),
        "};",
        span("void sscRxCb(", "void frpcStateCb("),
        "static void capture(SlpiRuntime *rt) { const uint64_t nowMs = monotonicMs();",
        span("if (rt->ssc.tracker.alsMeasCnt !=", "if (rt->ipcrtrUp && rt->qrtrTx.count"),
        "}",
        "static void publish(SlpiRuntime *rt) { auto &tr = rt->ssc.tracker;",
        "IOLock *lk = gSnapLock; SlpiSnapshot s{};",
        span("gaokun::slpi_als::AlsSample als{};", "int sendIpcrtrRaw("),
        text[text.index('extern "C" bool gaokun_slpi_als_ready(void) {'):],
    ])


def stage_headers(wd, names):
    pins = tomllib.loads((ROOT / "pins/sources.lock.toml").read_text(encoding="utf-8"))
    rev = pins["kernel_src"]["UniXNU/UniXNU-sheng"]["commit"]
    for name in names:
        blob = subprocess.check_output(["git", "-C", SHENG, "show", f"{rev}:package/{name}"],
                                       timeout=30)
        (wd / name).write_bytes(blob)


def replay(wd):
    code = (ROOT / NATIVE / "GaokunSlpi.cpp").read_text(encoding="utf-8")
    (wd / "snapshot.inc").write_text(snapshot_source(code), encoding="utf-8")
    exe = wd / "resume.exe"
    cmd = [os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-UNDEBUG",
           "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
           "-fno-sanitize-recover=all", "-I", wd, "-I", ROOT / NATIVE,
           ROOT / "tests/slpi_resume_host.cpp", "-o", exe]
    subprocess.run(cmd, cwd=wd, check=True, timeout=60)
    return subprocess.check_output([exe], cwd=wd, timeout=20, text=True)


class TestSlpiResume(unittest.TestCase):
    @unittest.skipUnless((SHENG / ".git").exists(), "optional pinned sheng checkout absent")
    def test_snapshot_resume(self):
        with tempfile.TemporaryDirectory() as tmp:
            wd = Path(tmp)
            stage_headers(wd, ("QcomGlink.h", "QcomSmp2p.h"))
            print(replay(wd), end="")


if __name__ == "__main__":
    unittest.main()
