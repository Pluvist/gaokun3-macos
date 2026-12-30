# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay idle-to-park races with the pinned MSI dispatcher and board stop path."""
import argparse
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile

HERE = Path(__file__).resolve().parent


def once(text, key, value):
    if text.count(key) != 1:
        raise ValueError("fixture drift: " + key)
    return text.replace(key, value)


def build(args, dispatch, port, ath11k, tmp):
    read, cut = dispatch.read, dispatch.section
    native = HERE.parent / dispatch.NATIVE
    code = dispatch.build_fixture(args)
    # Interpose after the real atomic load, before its result is returned.
    header = read(native / "GaokunWifiMsi.h")
    load = "static_cast<uint32_t>(__atomic_load_n(&pending, __ATOMIC_ACQUIRE)) != 0"
    header = once(header, "return " + load + ";",
                  "const bool sampled = " + load + "; pendingSample(); return sampled;")
    (tmp / "GaokunWifiMsi.h").write_bytes(("static void pendingSample();\n" + header).encode())
    prefix = code[:code.index("unsigned blocks, signals, steps,")]
    owner = cut(read(native / "GaokunWifiOwner.inc"), "static unsigned gWifiStopping;", "struct WifiBlob")
    ath = cut(read(native / "GaokunAth11k.inc"), 'extern "C" bool gaokun_ath_stopping(void) {',
              'extern "C" void gaokun_ath_report(')
    stack = port.adapt(read(args.gts / "package/Gts8WifiStack.cpp"))
    bridge = cut(stack, 'extern "C" void sheng_wifi_wake(void) {', 'extern "C" void native_wifi_logf')
    probe = read(native / "GaokunWifiProbe.cpp")
    stop = cut(probe, 'extern "C" void gaokun_wifi_stop(void) {', "\n}") + "\n}\n"
    # Weak import resolved in this build. Keep the real store and call order.
    stop = once(stop, "if(gaokun_wifi_msi_quiesce)", "stopWindow(); ")
    prefix = once(prefix, "bool running = true;", owner + """
enum Mode { Live, Cold, Disabled, Failed, Storm };
enum Phase { Idle, InsideReady, Deadline, Budget, PreRegister, Registered, Armed, Sampled, Checked, PreBlock, Parked };
Mode mode;
void inject(Phase);
bool physical = true;
""")
    prefix = once(prefix, "return running;", "return !stopping() && physical;")
    prefix = once(prefix, "bool gaokun_ath_stopping() { return !running; }", ath)
    prefix = once(prefix, "bool gaokun_ath_irq_link() { return true; }",
                  "bool gaokun_ath_irq_link() { return physical; }")
    prefix = once(prefix, "void clear_wait(int, int) { assert(false); }", "void clear_wait(int, int);")
    prefix = once(prefix, "installed = fn;", "if (mode == Failed) return -EIO;\n    installed = fn;")
    prefix = once(prefix, "if (!sim.discover",
                  'if (!strcmp(name,"gaokun-wifi-irq") && mode == Disabled) { *out=0; return true; }\n    if (!sim.discover')
    prefix = once(prefix, "!gMsi.hasPending())",
                  "([] { inject(Armed); bool pending = gMsi.hasPending(); "
                  "inject(Checked); return !pending; }()))")
    loop = read(native / "GaokunAthRun.inc")
    for key, hook in [("constexpr uint64_t kSliceNs", "prime();"),
                      ("auto stage =", "if (afterStep(busy)) return;"),
                      ("if (report || irqWait)", "inject(Deadline);"),
                      ("msiWait(wait);", "inject(Budget);")]:
        loop = once(loop, key, hook + "\n        " + key)
    module = cut(code, "void wmi_stuck()", "void run() {")
    module = once(module, "nw_wifi_control_pending() ? 0 : lx_next_wait_ms(maximum)",
                  "nw_wifi_control_pending() ? 0 : (inject(InsideReady), lx_next_wait_ms(maximum))")
    main = ath11k.mainline_scans(read(args.module / "src/nw_mainline.c",
        "2b9d6ee7815e2eb748e30af977b3768c9745d47be56989b9273be3c01f0973e2"))
    net = port.adapt_net(read(args.gts / "package/Gts8WifiNet.cpp",
        "c0d609e3df0fcf81b93e897a75f2b6b3b4878cb332d2dccc03cf3f588dda2b98"))
    power = cut(main, "void nw_wifi_power(", "int nw_wifi_bss_count(")
    publish = cut(net[net.index('extern "C" int gaokun_wifi_set_power(bool want, bool replay) {'):],
                  "nw_wifi_power(gPower);", "  lck_mtx_unlock(gLock);")
    # Only the successful radio apply path is exercised, through revision commit.
    apply = cut(main, "  bool power_pending,", "      u8 bytes[64]; struct nw_control_builder b;")
    fixture = read(HERE / "wifi_worker_stop.cpp.in")
    reset = "gMsiStopNotified = 0;" if "uint32_t gMsiStopNotified;" in prefix else ""
    for key, value in dict(POWER=power, PUBLISH=publish, APPLY=apply + "    } else assert(false);\n  }",
                           RESET=reset, MODULE=module, RUN=loop).items():
        fixture = once(fixture, "@" + key + "@", value)
    return (prefix + bridge + "\nvoid stopWindow();\n" + stop +
            fixture + "\nstatic void pendingSample() { if (r.registered) inject(Sampled); }\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--module", type=Path, required=True)
    ap.add_argument("--gts", type=Path, required=True)
    ap.add_argument("--negative", action="store_true")
    args = ap.parse_args()
    sys.path.insert(0, str(HERE.parent / "tools/_lib"))
    import wifi_msi_dispatch as dispatch
    from wifi import ath11k, port
    with tempfile.TemporaryDirectory() as tmp:
        code = build(args, dispatch, port, ath11k, Path(tmp))
        src, exe = Path(tmp) / "stop.cpp", Path(tmp) / "stop.exe"

        def run(text, expected=None):
            src.write_bytes(text.encode())
            sp.run([os.getenv("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-O2", "-fno-exceptions", "-fno-rtti", "-I", HERE.parent / dispatch.NATIVE,
                    src, "-o", exe], cwd=tmp, timeout=60, check=True)
            p = sp.run([exe] + (["matrix"] if expected else []), cwd=tmp, timeout=15,
                       capture_output=True, text=True)
            if expected:
                if p.returncode != 3 or expected not in p.stdout:
                    raise AssertionError(p.stdout + p.stderr)
                print("PASS detected", expected.strip())
            else:
                print(p.stdout, p.stderr, sep="", end="", flush=True)
                if p.returncode:
                    raise SystemExit(p.returncode)
        run(code)
        if args.negative:
            run(once(code, "__ATOMIC_ACQ_REL) == kMsiWaitArmed)",
                     "__ATOMIC_ACQ_REL) == 99u)"), "miss mode=live event=irq ")
            run(once(code, "else if (notify)\n        gaokun_wifi_wake_irq();",
                     "else if (notify) (void)0;"), "miss mode=disabled event=stop ")
            run(once(code, "&gMsiStopNotified, 1u,", "&gMsiStopNotified, 0u,"),
                "duplicate stop wake mode=live ")


if __name__ == "__main__":
    main()
