# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the actual ADSP worker and period loops with no device or kernel SDK."""
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import adsp


def build(work, native=ROOT / "board/gaokun3/native", fixture=ROOT / "tests/eadsp_host.cpp"):
    sources, includes = adsp.sources(work)
    adsp.output_service(work)
    # Leave out IOKit publication, board setup and DMA mapping. Only the
    # physical DMA barriers need a host substitute inside the selected loops.
    for name, start, stop in (
        ("Output", "constexpr unsigned kRingFrames", "static void releaseOutputMemory"),
        ("Playback", "template<class Pump> static int deliverPeriods", "// Gaokun3 R35 graphCmd"),
        ("Input", "struct CapturePump", "static int startCapture"),
    ):
        source = (native / f"GaokunAdsp{name}.inc").read_text()
        section = source[source.index(start):source.index(stop)]
        section = section.replace('__asm__ volatile("dsb sy":::"memory")',
                                  "__atomic_thread_fence(__ATOMIC_SEQ_CST)")
        (work / f"{name}.inc").write_text(section)
    request = (native / "GaokunAdsp.cpp").read_text()
    (work / "Request.inc").write_text(request[request.index('extern "C" int sheng_audio_request('):])
    mic = (native / "GaokunMicService.inc").read_text()
    (work / "MicPublish.inc").write_text(mic[mic.index("static void sendMicPeriod"):mic.index("struct DuplexStats")])
    (work / "MicRun.inc").write_text(mic[mic.index("struct DuplexStats"):])
    flags = ["-O2", "-Wall", "-Wextra", "-Werror", *includes]
    objects = []
    for src in sources:
        if src.stem in ("QcomGpr", "QcomAudioReach"):
            obj = work / (src.stem + ".o")
            sp.run([os.getenv("CC", "clang"), "-std=c11", *flags, "-c", src, "-o", obj], check=True)
            objects.append(obj)
    exe = work / ("eadsp.exe" if os.name == "nt" else "eadsp")
    sp.run([os.getenv("CXX", "clang++"), "-std=c++17", *flags, "-I", work, "-I", native,
            fixture, *objects, "-o", exe], check=True)
    return exe


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        sp.run([build(Path(tmp))], check=True, timeout=10)
