# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the menu frequency window through the generated worker and cfg80211.

Use --module and --gts pointing to the pinned, unmodified local sources.
"""
import argparse
import os
from pathlib import Path
import subprocess as sp
from tempfile import TemporaryDirectory

import run as fixture

HERE = Path(__file__).resolve().parent


def build(tmp, mod, gts, core):
    read, cut, replace = fixture.read, fixture.cut, fixture.replace
    src, user, pkg = mod / "src", mod / "userspace", gts / "package"
    (tmp / "src").mkdir()
    (tmp / "src/nw_netdev.c").write_bytes(core.adapt_netdev(read(src / "nw_netdev.c")).encode())
    (tmp / "nw_abi.h").write_bytes(core.scan_api(read(mod / "include/nw_abi.h")).encode())
    (tmp / "WifiScan.h").write_bytes(fixture.port.scan_header(read(pkg / "WifiScan.h")).encode())
    net = fixture.port.adapt_net(fixture.port.scan_storage(read(pkg / "Gts8WifiNet.cpp")))
    menu = fixture.fill(read(HERE / "scan_window.cpp.in"), {
        "ABI": cut(net, "struct apple80211req {", "// request types"),
        "COPY": cut(net, "int copy_in(", "int copy_association("),
        "PARSE": cut(net, "      uint32_t ssidLength = 0, scanType = 0,", "      { static unsigned said;"),
    })
    (tmp / "menu.cpp").write_bytes(menu.encode())
    # Reuse the real publication, completion and request handlers from reconnect.
    units = []
    linked = fixture.linked
    try:
        fixture.linked = lambda folder, name, c, cpp: units.append(c)
        fixture.reconnect(tmp, core.mainline_scans(read(src / "nw_mainline.c")),
                          core.adapt_control(read(src / "nw_cfg80211_control.c")), net)
    finally:
        fixture.linked = linked
    [c] = units
    c = replace(c, "static int nw_wifi_control_publish(",
                "static u8 published[384]; static size_t published_size;\nstatic int nw_wifi_control_publish(")
    c = replace(c, "case NW_CONTROL_SCAN_REQUEST: ++scans;",
                "case NW_CONTROL_SCAN_REQUEST: assert(len<=sizeof published);\n"
                "      memcpy(published,bytes,len); published_size=len; ++scans;")
    # Expand only the host's mock radio table and its fixed-size request array.
    c = replace(c, "channel[] = {{2412,0},{5180,0},{5955,0}}", "channel[37]")
    c = replace(c, "channels[3]; } req;", "channels[37]; } req;")
    c = replace(c, "assert(w == &rd.wiphy); return 3;", "assert(w == &rd.wiphy); return ARRAY_SIZE(channel);")
    c = replace(c, "i<3;i++) if (channel[i].center_freq", "i<ARRAY_SIZE(channel);i++) if (channel[i].center_freq")
    shim = read(fixture.HERE / "cold_scan.c.in").split("static void start_scoped_scan(", 1)[0]
    test = fixture.fill(shim + read(HERE / "scan_window.c.in"), {
        "SHENG_SCAN": cut(read(user / "driver_sheng.c"), "static int sheng_scan(",
                          "static struct wpa_scan_results *sheng_scan_results("),
        "FREQUENCIES": cut(read(user / "nw_supplicant_frontend.c"),
                           "    size_t bytes; const u8 *frequencies = nw_control_get(event,", "    break;"),
    })
    c = replace(c, "void lifecycle(void);", "void lifecycle(void) { abort(); }\n" + test)
    c = replace(c, "  nw_wifi_set_events(&ev);", "  nw_wifi_set_events(&ev);\n  if (argc==1) return window_cases();")
    (tmp / "window.c").write_bytes(c.encode())
    flags = ["-O1", "-Wall", "-Wextra", "-Werror", "-I.", f"-I{src}", f"-I{mod / 'include'}"]
    sp.run([os.getenv("CXX", "clang++"), "-std=c++17", *flags, "-fno-exceptions", "-fno-rtti",
            "-c", "menu.cpp", "-o", "menu.o"], cwd=tmp, check=True, timeout=30)
    sp.run([os.getenv("CC", "clang"), "-std=gnu11", *flags, "window.c", "menu.o",
            src / "nw_events.c", src / "nw_control_wire.c", "-o", "window.exe"],
           cwd=tmp, check=True, timeout=30)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--module", type=Path, required=True)
    parser.add_argument("--gts", type=Path, required=True)
    args = parser.parse_args()
    with TemporaryDirectory() as folder:
        tmp = Path(folder).resolve()
        build(tmp, args.module.resolve(), args.gts.resolve(), fixture.ath11k)
        sp.run([tmp / "window.exe"], cwd=tmp, check=True, timeout=20)


if __name__ == "__main__":
    main()
