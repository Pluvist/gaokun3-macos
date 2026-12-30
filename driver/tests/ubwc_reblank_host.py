# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay a second blank while a sampler owns the first post after wake."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent


def part(text, start, stop):
    i = text.index(start)
    return text[i:text.index(stop, i)]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, default=HERE.parent)
    cli.add_argument("--panel", type=Path, help="override GaokunLivePresent.inc")
    cli.add_argument("--display", type=Path, help="optional display header overlay")
    cli.add_argument("--ubsan", action="store_true")
    cli.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    args = cli.parse_args()
    root = args.root.resolve()
    tests, gpu = root / "tests", root / "gpu/native"
    panel = (args.panel or gpu / "GaokunLivePresent.inc").read_text(encoding="utf8")
    if args.display and not (args.display / "GaokunDpuUbwcRot.h").is_file():
        cli.error("--display must contain GaokunDpuUbwcRot.h")
    host = (tests / "ordered_display_host.cpp").read_text(encoding="utf8")
    buses = (tests / "ubwc4_dpu8_rot_host.cpp").read_text(encoding="utf8")
    desktop = (gpu / "GaokunDesktop.cpp").read_text(encoding="utf8")
    # Reuse only the host adapters and scheduler. Freeze at the publication
    # boundary after poll() has run, without editing any driver method.
    host = "#include <functional>\n" + host[:host.index("bool capture() {")]
    field = "dpu_ubwc_rot::Scanout<MockMdssBus,Bus,false> ubwcScan{mdss,bus};"
    if host.count(field) != 1:
        raise RuntimeError("ordered display fixture has changed")
    host = host.replace(field, """struct Observed : dpu_ubwc_rot::Scanout<MockMdssBus,Bus,false> {
        using Scanout::Scanout;
        bool pollPending() const {
            const bool pending=Scanout::pollPending();
            if(freezeRelease && !atMarker)pauseSampler();
            return pending;
        }
    } ubwcScan{mdss,bus};""")
    # Let the slave catch up on an exact pause, including the last permitted
    # pause. Until then both counters stay frozen one scan apart.
    bus = "struct Bus:MockDpuBus {"
    if host.count(bus) != 1:
        raise RuntimeError("ordered display bus adapter has changed")
    host = host.replace(bus, bus + """
        unsigned catchAfter=0,stepUs=500;
        uint64_t edgeAt=0;
        std::function<void()> edge;
        uint32_t read(uint32_t off) const {
            using namespace GaokunDpuProbe;
            const auto value=MockDpuBus::read(off);
            if(edgeAt && us()==edgeAt && off==kCtlBase+kCtlFlushRegOff)edge();
            return value;
        }
        void pause() {
            using namespace GaokunDpuProbe;
            MockDpuBus::pause();
            clockUs+=stepUs-500;
            if(catchAfter && !--catchAfter) {
                ++regs[(kIntf2Base+kIntfFrameCntOff)/4];
                advanceFramesOnPause=true;
            }
        }
        """)
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        # A partial overlay may replace the shared probe. Resolve quoted
        # includes in its siblings through the same search path, so the
        # original probe isn't included a second time from their directory.
        if args.display and (args.display / "GaokunDpuProbe.h").is_file():
            for name in ("GaokunDpuPacked.h", "GaokunDsiProbe.h"):
                if not (args.display / name).is_file():
                    (tmp / name).write_bytes((root / "board/gaokun3/display" / name).read_bytes())
        for name in ("kern/clock.h", "kern/thread.h", "kern/sched_prim.h", "kern/cpu_data.h",
                     "IOKit/IOLib.h", "sys/systm.h"):
            (tmp / name).parent.mkdir(exist_ok=True)
            (tmp / name).touch()
        for name, body in {
            "buses.inc": part(buses, "struct MockMdssBus", "// Unpack canonical"),
            "panel.inc": part(panel, "    uint64_t pendingHandle=", "    bool convert("),
            "capture.inc": part(panel, 'extern "C" void gaokun_capture_scan(uint32_t target)', '#endif') +
                           part(panel, 'extern "C" void gaokun_live_before_unmap(const void *vm',
                                'extern "C" int gaokun_live_present('),
            "present.inc": part(panel, 'extern "C" int gaokun_live_present(volatile void *dst',
                                "#if GK3_MAIN || defined(GK3_PACKED_TEST)\n// Reuse"),
            "return.inc": panel[panel.index("#if GK3_MAIN || defined(GK3_PACKED_TEST)\n// Reuse"):],
            "submit.inc": part(desktop, "bool rotationReads(const void *vm,uint64_t handle) {",
                               "static unsigned reasons["),
            "reblank.cpp": host + Path(__file__).with_suffix(".inc").read_text(encoding="utf8"),
        }.items():
            (tmp / name).write_text(body, encoding="utf8")
        exe = tmp / ("reblank.exe" if os.name == "nt" else "reblank")
        extra = ["-I", args.display.resolve()] if args.display else []
        if args.ubsan:
            extra.extend(["-fsanitize=undefined", "-fsanitize-trap=undefined"])
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-pthread", "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=0", "-DBASELINE=0",
                        *extra, "-I", tmp, "-I", gpu, "-I", root / "board/gaokun3/display",
                        tmp / "reblank.cpp", "-o", exe], check=True, timeout=60)
        raise SystemExit(subprocess.run([exe], timeout=15).returncode)


if __name__ == "__main__":
    main()
