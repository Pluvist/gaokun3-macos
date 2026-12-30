# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay scan cancellation, retries, menu handover and join timeouts on the pinned stack.

Run after fetching the two Git caches, or supply --module and --gts paths.
Only the pinned source files are exported. No hardware or target SDK needed.
"""
import argparse
import os
from pathlib import Path
import subprocess as sp
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "tools/_lib"))
from wifi import ath11k, port
from wifi.upstream import export

FLAGS = ["-O1", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
         "-fno-sanitize-recover=all", "-I.", "-Isrc", "-Iinclude", "-Ipackage"]


def read(path):
    return path.read_text(encoding="utf8")


def replace(source, marker, value):
    if source.count(marker) != 1:
        raise AssertionError("fixture drift: " + marker)
    return source.replace(marker, value)


def cut(source, start, end):
    pos = source.index(start)
    return source[pos:source.index(end, pos)]


def fill(source, fields):
    for key, value in fields.items():
        source = replace(source, "@" + key + "@", value)
    return source


def reconnect(tmp, mod, cfg, net):
    netdev = read(tmp / "src/nw_netdev.c")
    c = fill(read(HERE / "reconnect.c.in"), {
        "NETDEV": cut(netdev, "int dev_open(", "void unregister_netdevice(")
                  + cut(netdev, "int dev_close(", "__be16 eth_type_trans("),
        "CONTROL": cut(cfg, "static struct net_device *primary;", "static struct work_struct ready_work;")
                   + cut(cfg, "static bool radio_enabled", "void nw_cfg80211_observe(")
                   + cut(cfg, "struct net_device *nw_cfg80211_primary(", "static const u8 *span(")
                   + cut(cfg, "static int scan(", "static struct cfg80211_bss *find_bss(")
                   + cut(cfg, "static int native_request(", "static void opened(")
                   + cut(cfg, "static bool scan_pending(void) {", "static void ready(")
                   + cut(cfg, "static void simple_event(", "void nl80211_send_rx_auth("),
        "WORKER": cut(mod, "#define UI_BSS_MAX", "struct tx_packet {")
                  + cut(mod, "static unsigned tx_count,", "static struct work_struct transmit_work;")
                  + cut(mod, "static int status_result(", "static int packet_read(")
                  + cut(mod, "static void clear_connection(", "int nw_mainline_init(")
                  + cut(mod, "int nw_wifi_scan(", "void nw_mainline_rate_update(")
                  + cut(mod, "void nw_mainline_signal_update(", "static int queue_packet(")
                  + cut(mod, "void nw_mainline_run(", "void nw_mainline_poll("),
    })
    # cold_scan also generates this fixture independently of replay().
    native = HERE.parents[1] / "board/gaokun3/native"
    (tmp / "GaokunWifiMsi.h").write_bytes((native / "GaokunWifiMsi.h").read_bytes())
    worker = read(native / "GaokunAthWorker.inc")
    cpp = fill(read(HERE / "lifecycle.cpp.in"), {
        "WAKE": cut(worker, "void gaokun_wifi_wake_irq()", "void msiDisableDbi()")
                + cut(worker, "void msiWait(", "void poll()"),
        "TYPES": cut(net, "enum { kEvPowerChanged", "using channel =")
                 + cut(net, "struct assoc_parameters {", "static_assert(sizeof(scan_result)"),
        "STATE": cut(net, "int gAssocResult =", "// When the channels"),
        "LINK": cut(net, "void refresh_link_quality()", "void post_event(")
                + cut(net, "void post_link(", "// What the address configuration"),
        "START": cut(net, "      // The held results are asked for:", "    case kAssociate:"),
        "POWER": net[net.index('extern "C" int gaokun_wifi_set_power(bool want, bool replay) {'):],
        "SELECT": cut(net, "    case kAssociate: {", "    case kScanCacheClear:"),
    })
    linked(tmp, "reconnect", c, cpp)


def replay(tmp, mod, net, cfg, recovery):
    name = "recovery" if recovery else "ownership"
    check = ("!(failAck|unsolicitedDone|unsolicitedError|priorAck|timedOut|validLost|redundant|zeroID)"
             if recovery else "!(stale|preempted|stolen|duplicate|lost|firstLost|timeoutLost|failedLost|"
             "ackLost|mark|aba|timerSteal|snap|mergeLost)")
    c = fill(read(HERE / "driver.c.in"), {
        "CFG": cut(cfg, 'static struct net_device *primary;', 'static struct work_struct ready_work;')
                + cut(cfg, 'struct net_device *nw_cfg80211_primary(', 'static void snapshot_free('),
        "DECL": cut(mod, '#define UI_BSS_MAX', '/* When each held network')
                + cut(mod, 'struct ui_request {', 'struct tx_packet {')
                + cut(mod, 'static unsigned tx_count,', 'static struct work_struct transmit_work;'),
        "STATUS": cut(mod, 'static int status_result(', 'static void pick_bss('),
        "EVENT": cut(mod, 'static void clear_connection(', 'int nw_mainline_init('),
        "SCAN": cut(mod, 'int nw_wifi_scan(', 'int nw_wifi_connect('),
        "POWER": cut(mod, 'void nw_wifi_disconnect(', 'int nw_wifi_bss_count('),
        "COUNT": cut(mod, 'int nw_wifi_bss_count(', 'void nw_wifi_status_get('),
        "GET": cut(mod, 'void nw_wifi_status_get(', 'void nw_mainline_rate_update('),
        "RUN": cut(mod, 'void nw_mainline_run(', 'void nw_mainline_poll('),
    })
    host = read(HERE / "host.cpp.in")
    if recovery:
        host = host.split("unsigned stale,preempted,", 1)[0] + read(HERE / "recovery.cpp.in")
        c = replace(c, "unsigned sends, spins, power_calls;", "unsigned sends, spins, power_calls, reject_power;")
        c = replace(c, "++power_calls; return 0;", "++power_calls; if (reject_power) { --reject_power; return -ENETDOWN; } return 0;")
        c += "\nvoid seed_serial(u64 seed){ assert(!scan_waiting && !scan_ack_pending); scan_serial=seed; }"
        c += "\nu64 current_id(void){return scan_waiting;}\n"
    cpp = fill(host, {
        "STATE": cut(net, 'unsigned gScanCursor', '// When the channels'),
        "EVENT": cut(net, '// ---- what the module tells us', 'void on_connect_done'),
        "POWER": net[net.index('extern "C" int gaokun_wifi_set_power(bool want, bool replay) {'):],
        "START": cut(net, '      // The held results are asked for:', '    case kAssociate:'),
        "RESULT": cut(net, '  case kScanResult: {', '  case kCurrentNetwork:'),
        "CHECK": "assert(" + check + ");",
        "NAME": name
    })

    linked(tmp, name, c, cpp)
    if not recovery:
        # Keep the adapted request and observer, including the actual menu
        # wake. The existing ownership harness counts calls without blocking.
        native = HERE.parents[1] / "board/gaokun3/native"
        worker = read(native / "GaokunAthWorker.inc")
        stack = port.adapt(read(tmp / "package/Gts8WifiStack.cpp"))
        bridge = cut(stack, 'extern "C" void sheng_wifi_wake(void) {',
                     'extern "C" void gaokun_wifi_msi_quiesce(')
        (tmp / "GaokunWifiMsi.h").write_bytes((native / "GaokunWifiMsi.h").read_bytes())
        prefix = replace(cpp[:cpp.index("void cycle()")], "void sheng_wifi_wake() { ++wakes; }",
                         "void gaokun_wifi_wake_irq();\n" + bridge)
        wake = fill(read(HERE / "wake.cpp.in"), {
            "WAKE": cut(worker, "void gaokun_wifi_wake_irq()", "void msiDisableDbi()")
                    + cut(worker, "void msiWait(", "void poll()"),
        })
        linked(tmp, "wake", replace(c, "bss_count=1;", "bss_count=0;"), prefix + wake)


def linked(tmp, name, c, cpp):
    (tmp / "case.c").write_bytes(c.encode())
    (tmp / "host.cpp").write_bytes(cpp.encode())
    objects = []
    for source in ("case.c", "src/nw_events.c", "src/nw_control_wire.c"):
        obj = Path(source).stem + ".o"
        sp.run([os.getenv("CC", "clang"), "-std=gnu11", *FLAGS, "-c", source, "-o", obj],
               cwd=tmp, check=True)
        objects.append(obj)
    exe = name + ".exe"
    sp.run([os.getenv("CXX", "clang++"), "-std=c++17", *FLAGS, "-fno-exceptions", "-fno-rtti",
            "host.cpp", *objects, "-o", exe], cwd=tmp, check=True)
    sp.run([tmp / exe], cwd=tmp, check=True, timeout=20)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--module", type=Path, default=ath11k.MODULE)
    parser.add_argument("--gts", type=Path, default=port.GTS)
    args = parser.parse_args()
    with TemporaryDirectory() as folder:
        tmp = Path(folder).resolve()
        export(args.module, ath11k.MODULE_REV, tmp, "include", "src", "shim/src/lx_rt.c", "shim/include/lx_skb.h",
               "userspace/nw_supplicant_frontend.c", "userspace/driver_sheng.c")
        export(args.gts, port.GTS_REV, tmp, "package/Gts8WifiNet.cpp", "package/WifiScanPolicy.h",
               "package/Gts8WifiStack.cpp", "package/WifiScan.h", "package/WifiScanResult.h")
        # Test the controller and power policy against the same two Git snapshots.
        # The module adapter edits the export, so exercise the original MSI shim first.
        sp.run([sys.executable, "-B", HERE.parent / "wifi_msi_dispatch.py",
                "--gts", tmp, "--module", tmp], check=True)
        sp.run([sys.executable, "-B", HERE.parent / "wifi_msi_joint.py",
                "--gts", tmp, "--module", tmp, "--work", tmp], check=True)
        sp.run([sys.executable, "-B", HERE.parent / "wifi_resume_host.py",
                "--package", tmp / "package"], check=True)
        sp.run([sys.executable, "-B", HERE / "cold_scan.py",
                "--gts", tmp, "--module", tmp, "--work", tmp], check=True)
        header = read(tmp / "include/nw_abi.h")
        ath11k.adapt_core(tmp)
        updated = read(tmp / "include/nw_abi.h")
        bounds = ("struct nw_wifi_events {", "void nw_wifi_set_events(")
        if cut(header, *bounds) != cut(updated, *bounds):
            raise AssertionError("callback table changed")
        mod = read(tmp / "src/nw_mainline.c")
        scan = tmp / "package/WifiScan.h"
        scan.write_bytes(port.scan_header(read(scan)).encode())
        net = port.adapt_net(port.scan_storage(read(tmp / "package/Gts8WifiNet.cpp")))
        cfg = read(tmp / "src/nw_cfg80211_control.c")
        for recovery in (False, True):
            replay(tmp, mod, net, cfg, recovery)
        reconnect(tmp, mod, cfg, net)
        sp.run([tmp / "reconnect.exe", "overlap"], cwd=tmp, check=True, timeout=20)


if __name__ == "__main__":
    main()
