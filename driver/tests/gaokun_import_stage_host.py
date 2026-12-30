#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the staged A650 import, handle publication and release code with fake IOKit."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def section(text, first, end):
    start = text.index(first)
    return text[start:text.index(end, start)]


def extract(ring, out):
    def staged(name):
        return (ring / ("NativeAdreno" + name)).read_text(encoding="utf-8")

    def emit(name, text):
        (out / (name + ".inc")).write_bytes((text + "\n").encode())

    memory = staged("Memory.h").replace('#include "GaokunPreflight.h"', "")
    memory = memory.replace("#include <IOKit/IOTypes.h>", "")
    emit("memory", memory.replace("class NativeAdrenoMemory final {",
                                  "class NativeAdrenoMemory final { public:"))
    pub = staged("Publish.cpp")
    (count,) = re.findall(r"enum : unsigned \{NativeAdrenoMaxClients=\d+\};", pub)
    emit("clientcount", count)
    body = pub[pub.index("static_assert(gkimp::kMaxImportBytes"):]
    emit("dispatch", section(body, "IOReturn status=kIOReturnNotReady;",
                             "native_adreno_metal_diag.inflight=0;"))
    board = ROOT / "board/gaokun3/native"
    parallel = (board / "GaokunParallel.cpp").read_text(encoding="utf-8")
    # No worker thread on this host. Exercise the production caller-slice path.
    pool = section(parallel, "namespace {", "void worker(")
    pool = pool.replace('__asm__ volatile("dsb sy" ::: "memory");', "")
    emit("parallel", pool + "}\n" + section(parallel, 'extern "C" void gaokun_parallel_start(void) {',
                                            'extern "C" void gaokun_acquire_sample'))
    mem = staged("Memory.cpp")
    emit("lifecycle", section(mem, "static bool outputWidth(", "/* The pool (see reservePool)")
         + "static volatile uint32_t native_adreno_pool_stats[8];\n"
         + section(mem, 'extern "C" {volatile uint32_t native_adreno_import_persistent',
                   "IOReturn NativeAdrenoMemory::makeWriteCombined")
         + mem[mem.index("IOReturn NativeAdrenoMemory::release()"):])
    client = staged("UserClient.cpp")
    emit("entry", section(staged("UserClient.h"), "    struct Entry {", "    /* Allocated at open()"))
    emit("userclient", section(client, "static void noteImport(", "#include <IOKit/IOLib.h>")
         + section(client, "void NativeAdrenoUserClient::publish(", "size_t NativeAdrenoUserClient::liveObjects")
         + section(client, "IOReturn NativeAdrenoUserClient::importBo(", "IOReturn NativeAdrenoUserClient::mapBo("))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ring", type=Path, required=True, help="staged stable desktop_gpu.core output")
    parser.add_argument("--sanitize", action="store_true")
    parser.add_argument("--cxx", default="clang++")
    args = parser.parse_args()
    ring = args.ring.resolve()
    with tempfile.TemporaryDirectory(prefix="gaokun-import-") as tmp:
        out = Path(tmp)
        extract(ring, out)
        cmd = [args.cxx, "-std=c++17", "-fno-exceptions", "-fno-rtti", "-I", str(out),
               "-I", str(ring), "-I", str(ROOT / "gpu/native"), str(Path(__file__).with_suffix(".cpp"))]
        ir = subprocess.check_output(cmd + ["-S", "-emit-llvm", "-o", "-"], cwd=out)
        symbols = [line for line in ir.splitlines() if b"importSlots" in line]
        if not any(b"zeroinitializer" in line for line in symbols) or any(b"ZGV" in line for line in symbols):
            raise RuntimeError("import slot storage requires dynamic initialization")
        if args.sanitize:
            cmd += ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        exe = out / "import.exe"
        subprocess.run(cmd + ["-O1", "-o", str(exe)], cwd=out, check=True)
        subprocess.run([str(exe)], cwd=out, check=True)
        subprocess.run([str(exe), "--quarantine"], cwd=out, check=True)


if __name__ == "__main__":
    main()
