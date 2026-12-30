# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline joint replay using the pinned dispatcher and packet queue sources."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
NATIVE = Path("board/gaokun3/native")


def once(source, old, new):
    if source.count(old) != 1:
        raise ValueError("fixture drift: " + old[:60])
    return source.replace(old, new)


def fixture(args, root, dispatch, ath11k, port):
    cut = dispatch.section
    src = dispatch.build_fixture(args)
    # The original replay has empty work queues and no cancelled waits.
    # Keep its pinned IRQ shim, register window, worker and platform stubs.
    head = src[:src.index("unsigned blocks, signals, steps,")]
    head = once(head, "void clear_wait(int, int) { assert(false); }", "void clear_wait(int, int);")
    head = once(head, "int lx_pump(void) {", "void flushWork();\nint lx_pump(void) {")
    head = once(head, "  --g_depth; return ran;", "  flushWork(); --g_depth; return ran;")
    head = once(head, "unsigned lx_next_wait_ms(unsigned maximum) {",
                "bool queuedWork();\nunsigned lx_next_wait_ms(unsigned maximum) {\n  if (queuedWork()) return 0;")
    worker = NATIVE / "GaokunAthWorker.inc"
    if args.repo != root:
        base = (args.repo / worker).read_text(encoding="utf-8")
        other = dispatch.read(root / worker)
        if base.split("void msiWait(")[0] != other.split("void msiWait(")[0]:
            raise ValueError("only a wait-path overlay is supported")
        head = once(head, base[base.index("void msiWait("):], other[other.index("void msiWait("):])
    # Stop exactly between the real controller's publication and wake RMW.
    head = once(head, "void msiIrq(void *) {", "void beforeSignal();\nvoid msiIrq(void *) {")
    anchor = "if (__atomic_exchange_n(&gMsiWake, 1u, __ATOMIC_ACQ_REL) == kMsiWaitArmed)"
    head = once(head, anchor, "beforeSignal();\n            " + anchor)
    net = dispatch.read(args.module / "src/nw_netdev.c",
                        "c88597d6cd088a9043f45e7705f125f324346af920589ba2970572f4a6d177d8")
    main = dispatch.read(args.module / "src/nw_mainline.c",
                         "2b9d6ee7815e2eb748e30af977b3768c9745d47be56989b9273be3c01f0973e2")
    abi = dispatch.read(args.module / "include/nw_abi.h",
                        "6ad818f4ef42428d8d2dd344bf7075864a9204ed4478b8e434e514900732e0dc")
    skb = dispatch.read(args.module / "shim/include/lx_skb.h",
                        "3096af7accb9d268dc2b977d4d478a542a53bd291a95fe6da0fadaab95c922df")
    # Use the same in-memory transformations as the board port. In
    # particular, the adapted TX worker preserves the queue cursor.
    net = ath11k.adapt_netdev(net)
    main = ath11k.mainline_scans(main)
    stack = port.adapt(dispatch.read(args.gts / "package/Gts8WifiStack.cpp"))
    bridge = cut(stack, 'extern "C" void sheng_wifi_wake(void) {',
                 'extern "C" void gaokun_wifi_msi_quiesce(')
    netif = port.adapt_net(dispatch.read(args.gts / "package/Gts8WifiNet.cpp",
                           "c0d609e3df0fcf81b93e897a75f2b6b3b4878cb332d2dccc03cf3f588dda2b98"))
    output = cut(netif, "int mbuf_read(", "void if_event_stub(")
    # nw_mainline.c is C. Provide typed allocators and make the one
    # implicit conversion explicit for the C++ replay.
    packet = (cut(main, "struct tx_packet {", "static u64 scan_ack_pending;")
              + "tx_packet *lx_alloc(size_t, int) { return new tx_packet{}; }\n"
              + "void lx_free(tx_packet *p) { delete p; }\n"
              + cut(main, "static int queue_packet(", "int nw_wifi_tx(")
              + cut(main, "int nw_wifi_tx_packet(", "void nw_mainline_run(")
              + cut(main, "int nw_mainline_pending(void) {", "unsigned nw_rx_backlog")
              + cut(main, "void nw_mainline_poll(void) {", "void nw_mainline_shutdown(")
              + cut(main, "static void transmit_run(", "static int status_result(")
              + cut(main, "static int packet_read(", "static void input_flush("))
    packet = once(packet, "struct sk_buff *packet = context;",
                  "struct sk_buff *packet = static_cast<sk_buff *>(context);")
    parts = dict(HEADER=head, FIRE=cut(src, "void fire(uint32_t bits)", "int handle("),
                 MODULE=cut(src, "void nw_wifi_irq_mode(int delivered)", "} // namespace"),
                 NET=(cut(net, "static void tx_purge(", "void lx_netdev_tx_stats_get(")
                      + cut(net, "int netif_receive_skb(", "struct sk_buff *skb_gso_segment(")
                      + cut(net, "void netif_stop_subqueue(", "int dev_close(")),
                 STATE=cut(abi, "enum { NW_STA_OFF,", "enum { NW_RES_OK"),
                 READER=cut(abi, "typedef int (*nw_packet_reader)", "struct nw_wifi_events {"),
                 RESULTS=cut(skb, "#define NETDEV_TX_OK", "static inline bool netif_carrier_ok"),
                 PACKET=packet, OUTPUT=bridge + output)
    out = (HERE / "wifi_msi_joint.cpp.in").read_text(encoding="utf-8")
    for k, val in parts.items():
        out = once(out, "@" + k + "@", val)
    return out


def run(args, tmp, label, root, text):
    expected = None
    if label == "missing_wake":
        # Keep the sticky exchange but skip the parked thread wake.
        text = once(text, "== kMsiWaitArmed)\n                thread_wakeup",
                    "== 99u)\n                thread_wakeup")
        expected = "missing parked wake"
    elif label == "precheck_only":
        # This incorrect variant passed the original single-threaded replay.
        text = once(text, "__ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) &&\n            !gMsi.hasPending())",
                    "__ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))")
        text = once(text, "if (!__atomic_load_n(&gMsiWake, __ATOMIC_ACQUIRE)) {",
                    "if (!__atomic_load_n(&gMsiWake, __ATOMIC_ACQUIRE) && !gMsi.hasPending()) {")
        expected = "slept across pending registration"
    elif label == "reservation_is_work":
        text = once(text, "!gMsi.hasPending()", "!__atomic_load_n(&gMsi.pending, __ATOMIC_ACQUIRE)")
        expected = "reservation alone blocked idle"
    elif label == "missing_tx_wake":
        text = once(text, "0); sheng_wifi_wake(); return 0;}",
                    "0); (void)&sheng_wifi_wake; return 0;}")
        expected = "missing isolated TX wake"
    elif label == "missing_completion":
        text = once(text, "lx_irq_raise(nw_board->irq_base + bit);",
                    "if (bit != 31) lx_irq_raise(nw_board->irq_base + bit);")
        expected = "stalled TX or RX after completion"
    cpp = tmp / (label + ".cpp")
    exe = cpp.with_suffix(".exe")
    cpp.write_text(text, encoding="utf-8")
    flags = ["-O2"] if args.optimized else ["-O1", "-g", "-fsanitize=address,undefined",
                                           "-fno-sanitize-recover=all"]
    if sys.platform.startswith("linux"):
        flags.append("-pthread")
    env = dict(os.environ, TMP=str(tmp), TEMP=str(tmp), TMPDIR=str(tmp))
    env["PATH"] = str(args.cxx.parent) + os.pathsep + env["PATH"]
    subprocess.run([args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", *flags,
                    "-I", root / NATIVE, "-I", args.repo / NATIVE, cpp, "-o", exe],
                   cwd=tmp, env=env, check=True, timeout=60)
    p = subprocess.run([exe] + (["prior"] if label == "before" else []), cwd=tmp, env=env,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, encoding="utf-8",
                       errors="replace", timeout=20)
    print(label, p.stdout.strip(), flush=True)
    if expected:
        if not p.returncode or expected not in p.stdout:
            raise AssertionError("negative control missed: " + label)
    else:
        p.check_returncode()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("repo", "overlay", "before", "module", "gts", "work", "cxx"):
        parser.add_argument("--" + key, type=lambda s: Path(s).resolve(),
                            required=key not in ("repo", "overlay", "before", "cxx"))
    parser.add_argument("--negative", action="store_true")
    parser.add_argument("--optimized", action="store_true")
    args = parser.parse_args()
    args.repo = args.repo or HERE.parent
    if args.cxx is None:
        compiler = shutil.which(os.getenv("CXX", "clang++"))
        if not compiler:
            parser.error("set CXX or pass --cxx with the compiler path")
        args.cxx = Path(compiler)
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(args.repo / "tests"), str(args.repo / "tools/_lib")]
    import wifi_msi_dispatch as dispatch
    from wifi import ath11k, port

    with tempfile.TemporaryDirectory(dir=args.work, prefix="joint-") as folder:
        tmp = Path(folder)
        if args.before:
            old = fixture(args, args.before, dispatch, ath11k, port)
            run(args, tmp, "before", args.before, old)
        root = args.overlay or args.repo
        code = fixture(args, root, dispatch, ath11k, port)
        run(args, tmp, "candidate", root, code)
        if args.negative:
            for variant in ("missing_wake", "precheck_only", "reservation_is_work",
                            "missing_tx_wake", "missing_completion"):
                run(args, tmp, variant, root, code)
    print("PASS wifi_msi_joint")
