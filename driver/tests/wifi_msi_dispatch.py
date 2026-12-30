# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline host replay. Only local source files are read. No build generator is run."""
import argparse
import ast
import hashlib
import os
from pathlib import Path
import re
import subprocess as sp
import tempfile

HERE = Path(__file__).resolve().parent
NATIVE = Path("board/gaokun3/native")
HOST = Path("tests/gaokun_wifi_msi_host.cpp")
ROOT = HERE.parent


def section(text, begin, end):
    start = text.index(begin)
    return text[start:text.index(end, start)]


def read(path, digest=None):
    # Git for Windows may export text as CRLF. Compare to the pinned LF blob.
    data = path.read_bytes().replace(b"\r\n", b"\n")
    key = hashlib.sha256(data).hexdigest()
    if digest and key != digest:
        raise ValueError("reference changed: " + str(path))
    return data.decode("utf-8")


def need(text, token):
    if token not in text:
        raise ValueError("missing production wiring: " + token)


def build_fixture(args, *, raw_irq=False):
    native = ROOT / NATIVE
    lib = ROOT / "tools/_lib"
    adapter = read(lib / "wifi/port.py")
    core = read(lib / "wifi/ath11k.py")
    need(read(lib / "device.py"), 'if kind == "stable":\n        extra.extend(port.objects(')
    need(adapter, 'stack.write_text(adapt(stack.read_text()))')
    need(core, 'MODULE_REV = "61c3fac122ccfdc54c4adc70eae93c545918928c"')
    need(read(lib / "wifi/upstream.py"), 'GTS_REV = "61fc5800ab343ad02a863445f16d7fd04456113b"')
    stack = read(args.gts / "package/Gts8WifiStack.cpp",
                 "91f1ffba9a909c95d9863acd692ee0a32c34bd689f3f6d81b9c03334b24404db")
    nw = read(args.module / "src/nw_wifi.c",
              "a138a8cd9ab3fe22b5db0cd010e86e757439ae7be8ac9ec09733e0065ff4d22e")
    rt = read(args.module / "shim/src/lx_rt.c",
              "edb649e378d1c1121435c4aa2c06cc8a61239d278b7d9a3b86040252f852da12")
    # Select only pure functions. No module import, export, or build steps.
    env = {}
    for text, name in ((core, "require"), (core, "adapt_irq_poll"), (adapter, "adapt")):
        node, = [n for n in ast.parse(text).body if isinstance(n, ast.FunctionDef) and n.name == name]
        exec(compile(ast.Module(body=[node], type_ignores=[]), name, "exec"), env)
    need(core, '("shim/src/lx_rt.c", adapt_irq_poll)')
    if not raw_irq:
        rt = env["adapt_irq_poll"](rt)
    adapted = env["adapt"](stack)
    for anchor in ('#include "GaokunAthWorker.inc"', '#include "GaokunAthRun.inc"',
                   "platform = {nowMs, sleepMs, poll,", "sheng_wifi_wake(void) { gaokun_wifi_wake_irq(); }"):
        need(adapted, anchor)
    base = re.search(r"board\.irq_base = (\d+);", adapted).group(1)
    worker = read(native / "GaokunAthWorker.inc")
    need(worker, '#include "GaokunWifiMsi.h"')
    need(read(native / "GaokunAthRun.inc"), "msiWait(wait);")
    # Use the installed handler, the attachment tail and the exact wait/poll paths.
    body = (section(worker, "constexpr uint32_t kMsiAddrLo", "bool cfgValid(")
            + section(worker, "void gaokun_wifi_wake_irq()", "void halt()")
            + section(worker, "void msiIrq(", "int msiAttach()")
            + "int msiAttach() {\n" + worker[worker.index("    if (!gMsi.beginAttach())"):])
    body = re.sub(r'__asm__ volatile\("dsb (?:ld|sy)" ::: "memory"\);', '(void)0;', body)
    # Exact IRQ branches. Timers and work queues are empty in this replay.
    shim = (section(rt, "static struct { int used; unsigned int irq;", " g_irq[64];") + " g_irq[64];\n"
            + section(rt, "static int g_irq_polling", "\n") + "\n"
            + section(rt, "static int is_running(", "\n") + "\n"
            + section(rt, "int lx_request_irq(", "  for (struct list_head *p = g_work.next;")
            + "  (void)now; // no timer queues in this host model\n"
            + section(rt, "  return g_irq_polling && maximum", "volatile uint64_t nw_wifi_where")
            + section(rt, "void lx_irq_raise_all(void) {", "\n") + "\n"
            + section(rt, "int lx_pump(void) {", "  { char here;")
            + section(rt, "  g_depth++;\n  where(4,", "  LIST_HEAD(ready_timers);")
            + "  --g_depth; return ran;\n}\n")
    module = (section(nw, "void nw_wifi_irq_mode(", "int nw_wifi_start(")
              + section(nw, "int nw_wifi_step(void)", "void nw_wifi_stop("))
    stubs = section(read(ROOT / "tests/wifi_worker_idle_host.cpp"),
                    "constexpr unsigned kMsiSpi", "void run() {")
    stubs = (stubs.replace("kMsiSpi = 141, ", "")
             .replace("int platform, board, gClientLock;", "lx_platform platform{poll}; int gClientLock;")
             .replace("unsigned peak, used, count, failures;", "unsigned peak, used, count, failures; uint64_t pa;")
             .replace("void nw_wifi_set_platform(int *) {}", "")
             .replace("int nw_wifi_start(int *, int *)", "int nw_wifi_start(lx_platform *, Board *)"))
    # Declare the memory stub before the extracted attachment code.
    mem = section(stubs, "struct { unsigned peak,", " gMem;") + " gMem;"
    stubs = stubs.replace(mem, "")
    fixture = HERE.joinpath("wifi_msi_dispatch.cpp.in").read_text(encoding="utf-8")
    for key, value in dict(WORKER=mem+"\n"+body, BASE=base, SHIM=shim, MODULE=module, STUBS=stubs).items():
        fixture = fixture.replace("@" + key + "@", value)
    return fixture


def main(args, tmp):
    env = dict(os.environ, TMP=str(tmp), TEMP=str(tmp), TMPDIR=str(tmp))
    flags = ["-O2"] if args.optimized else ["-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]

    def run(label, src, failure=None):
        exe = tmp / (label + ".exe")
        sp.run([args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", *flags,
                "-I", ROOT / NATIVE, src, "-o", exe],
               cwd=tmp, env=env, timeout=60, check=True)
        p = sp.run([exe], cwd=tmp, env=env, timeout=15, stdout=sp.PIPE, stderr=sp.STDOUT,
                   encoding="utf-8", errors="replace")
        print(label, p.stdout.strip(), flush=True)
        if failure:
            if not p.returncode or failure not in p.stdout:
                raise RuntimeError("negative control missed: " + label)
        else:
            p.check_returncode()
        return p.stdout.strip()

    src = tmp / "dispatch.cpp"
    code = build_fixture(args)
    src.write_text(code, encoding="utf-8")
    run("msi_host", ROOT / HOST)
    actual = run("dispatch", src)
    need(actual, "irq=8706 wakes=4 extra=0 steps=7 handlers=3,3,3,2 threaded=3 fallback=1")
    need(actual, "cold completion lag=0 ms visits=2 done=1")
    need(actual, "PASS full table: 32 vectors, held MHI, shared CE, no extra sweep")
    if args.negative:
        anchor = "if (g_irq[i].used && g_irq[i].irq == irq) g_irq[i].pending = 1;"
        need(code, anchor)
        src.write_text(code.replace(anchor, anchor.replace("if (", "if (i != 1 && ")), encoding="utf-8")
        run("missing_second", src, "hits[1] == 1 && threaded == 1")
        # Rebuild with the pristine pinned shim, then try a per-vector broadcast.
        raw = build_fixture(args, raw_irq=True)
        need(raw, anchor)
        src.write_text(raw, encoding="utf-8")
        run("missed_handoff", src, "cold completion delayed")
        broad = anchor.replace("g_irq[i].irq == irq", "(g_irq_polling || g_irq[i].irq == irq)")
        src.write_text(raw.replace(anchor, broad), encoding="utf-8")
        run("broadcast", src, "vector became broadcast")
    print("PASS wifi_msi_dispatch")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--gts", type=Path, required=True)
    p.add_argument("--module", type=Path, required=True)
    p.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    p.add_argument("--negative", action="store_true")
    p.add_argument("--optimized", action="store_true")
    with tempfile.TemporaryDirectory(prefix="dispatch-") as directory:
        main(p.parse_args(), Path(directory))
