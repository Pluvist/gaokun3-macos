# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay producer-to-rotation association across swaps, without XNU or a GPU."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


def part(source, begin, end):
    start = source.index(begin)
    return source[start:source.index(end, start)]


def run(args):
    gpu = args.root / "gpu/native"

    def read(name):
        return (gpu / name).read_text(encoding="utf8")

    panel = read("GaokunLivePresent.inc")
    desktop = read("GaokunDesktop.cpp")
    rotate = read("GaokunLiveRotate.h")
    client = "\n".join(line[1:] for line in read("manifest-flex.patch").splitlines()
                       if line.startswith("+"))
    # Keep both source lookups, including revalidation after the lock drop.
    # The fixture supplies a seeded full UBWC destination. Pixel sampling,
    # shader encoding, DMA execution and panel latching are outside this test.
    pieces = {
        "pages.inc": part(rotate, "using Segment =", "template<class Memory> struct Presenter"),
        "issue.inc": part(rotate, "    template<class Vm,class Ring,class Encode>",
                          "    const uint32_t *acquire("),
        "query.inc": read("GaokunStats.inc").split('extern "C" void gaokun_client_sample(')[0],
        "methods.inc": part(desktop, "static gkproof::Lease trial{};",
                            '\n}\nextern "C" int gaokun_present_seconds'),
        "consume.inc": part(client, "const uint32_t reply=gkcache::checkPresent", "        memcpy(output,"),
        "capture.inc": part(panel, 'extern "C" void gaokun_capture_scan(uint32_t target)', "#endif"),
        "unmap.inc": part(panel, 'extern "C" void gaokun_live_before_unmap(const void *vm,',
                          'extern "C" int gaokun_live_present('),
        "wait.inc": part(panel, "    unsigned get(const unsigned &n) const", "    bool resumeLate(")
                    + part(panel, "    unsigned waitOutside(", "\n#if GK3_MAIN"),
        "catchup.inc": part(panel, "    bool catchUp(Desktop &s,uint32_t &fence)", "\n#endif"),
        "source.inc": part(panel, "        auto match=[this,sourceBytes]",
                           "#if GK3_MAIN || defined(GK3_PACKED_TEST)"),
        "queued.inc": part(panel, "if(useFullUbwc)gaokun_release_scan(fence);", "#endif"),
        "complete.inc": part(panel, "if(postFenceRequested && !job.input8 && descriptorMatched", "#endif"),
        "front.inc": part(panel, "    if(!ok && livePanel->ubwcScanRequested &&", "#endif")
                     + part(panel, "    return (drop || discard)", "\n}"),
    }
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        for name, body in pieces.items():
            (tmp / name).write_text(body, encoding="utf8")
        exe = tmp / ("frames.exe" if os.name == "nt" else "frames")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-UNDEBUG", "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=0", *flags, "-I", tmp, "-I", gpu,
                        Path(__file__).with_suffix(".cpp"), "-o", exe], check=True, timeout=60)
        subprocess.run([exe], check=True, timeout=20)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    run(parser.parse_args())
