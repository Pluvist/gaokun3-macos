# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline joint late-rotation, panel-lease and lid resume replay."""
import argparse
import contextlib
import os
import re
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest import mock

HERE = Path(__file__).resolve().parent


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, default=HERE.parent)
    cli.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    cli.add_argument("--ubsan", action="store_true")
    args = cli.parse_args()
    root = args.root.resolve()
    tests = root / "tests"
    sys.path.insert(0, str(tests))
    import ordered_display_host as ordered
    import lid_power_replay as replay
    import test_lid_standby as lid

    drivers = lid.board_drivers
    os.environ["GIT_NO_LAZY_FETCH"] = "1"
    if not (drivers.R35 / ".git").exists():
        cli.error("requires the local pinned Gaokun3-UniXNU checkout")

    def prepare(out):
        name = "GaokunBacklight.cpp"
        (out / name).write_text(drivers.source(name), encoding="utf8", newline="\n")
        subprocess.run(["git", "apply", "--no-index", drivers.ROOT / "patches/r35/backlight.patch"],
                       cwd=out, check=True, timeout=10)

    with tempfile.TemporaryDirectory() as td:
        work = Path(td)
        gpu, bl = work / "gpu", work / "bl"
        gpu.mkdir()
        # Use the original extraction and hardware adapters of both suites.
        with mock.patch.object(ordered, "tempfile") as tmp, mock.patch.object(ordered, "subprocess"):
            tmp.TemporaryDirectory.return_value = contextlib.nullcontext(gpu)
            ordered.run(argparse.Namespace(cxx=args.cxx, baseline=None, sanitize=False))
        with mock.patch.object(drivers, "prepare", prepare):
            fixture = replay.generate(lid, bl, "bl")
        session = (drivers.ROOT / "native/GaokunSession.cpp").read_text(encoding="utf8")
        # Keep the actual SPI entry points, rate state machine, lease release and
        # complete gate retry loop. Omit unrelated journal and boot code.
        rate = (replay.section(session, "GaokunPanelHandoff gPanelHandoff{};",
                               "// Session writer. Rows 0..4") +
                replay.section(session, "static bool gAdoptPanel;", "#endif") +
                replay.section(session, "static bool applyRuntimeRate(",
                               'extern "C" void gaokun_wallpaper_exit('))
        (gpu / "session.inc").write_text(rate, encoding="utf8")
        enable = replay.section(session, "            if(!gRuntimeRate.load() && get(gTouch.ready)",
                                "            if(gAdoptPanel)")
        (gpu / "enable.inc").write_text(enable, encoding="utf8")
        bus = (tests / "ecopanel_host.cpp").read_text(encoding="utf8")
        if bus.count("void testRecovery()") != 1:
            raise RuntimeError("review the timing bus fixture")
        (gpu / "panel_bus.inc").write_text(bus.split("void testRecovery()")[0] + "}\n",
                                            encoding="utf8")
        # Observe both triggers, even on missing DONE. The older fixture's
        # length observation is at 0x048. Read the actual R35 DMA_LEN field.
        driver = bl / "gen/GaokunBacklightTest.cpp"
        if not re.search(r"\bkRegDmaLen\s*=\s*0x04CU;", driver.read_text(encoding="utf8")):
            raise RuntimeError("review the R35 packet length observer")
        # The ordered desktop uses post-fence imports (raw pair 9). The
        # standalone backlight fixture normally exercises pair 4 instead.
        fixture = replay.replace_once(fixture, 'len >= 4) { *(uint32_t *)out = 4U;',
                                      'len >= 4) { *(uint32_t *)out = 9U;')
        length = "h.regs[0x04CU / 4U]"
        fixture = fixture.replace("len = h.regs[0x048U / 4U]", "len = " + length)
        fixture = replay.replace_once(fixture, "static std::vector<DcsEvent> gDcsLog;",
                                      "static std::vector<DcsEvent> gDcsLog, gDcs1;")
        anchor = "if (idx == 0) {\n            ++gDsi0WrCount;"
        fixture = replay.replace_once(fixture, anchor,
            "if (idx == 1) gDcs1.push_back({h.fifo[0], h.fifo[1], " + length + "});\n        " + anchor)
        with driver.open("a", encoding="utf8") as stream:
            stream.write("""
bool panelLockAvailable() {
    if (!gPanelLock || !IOLockTryLock(gPanelLock)) return false;
    IOLockUnlock(gPanelLock);
    return true;
}
""")
        host = (tests / "ordered_display_host.cpp").read_text(encoding="utf8")
        bridge = Path(__file__).with_suffix(".inc").read_text(encoding="utf8")
        display, backlight = bridge.split("// BACKLIGHT HOST\n")
        host = replay.replace_once(host, "unsigned gaokun_runtime_hz(){return hz;}",
                                   'extern "C" unsigned gaokun_runtime_hz();')
        if host.count("int main()") != 1 or fixture.count("int main(") != 1:
            raise RuntimeError("review the host entry points")
        (gpu / "display.cpp").write_text(host.split("int main()")[0] + display, encoding="utf8")
        (bl / "backlight.cpp").write_text(fixture.split("int main(")[0] + backlight, encoding="utf8")
        flags = [args.cxx, "-std=c++17", "-O1", "-pthread"]
        if args.ubsan:
            flags += ["-fsanitize=undefined", "-fsanitize-trap=undefined"]
        def build(*parts):
            subprocess.run([*flags, *parts], cwd=work, check=True, timeout=60)
        build("-Wall", "-Wextra", "-Werror", "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=0", "-DBASELINE=0",
              "-I", gpu, "-I", tests, "-I", drivers.ROOT / "display",
              "-c", gpu / "display.cpp", "-o", work / "display.o")
        build("-Wall", "-Wextra", "-Werror", "-DGK3_MAIN=1", "-DGK3_SPI=1", "-DGK3_NATIVE_TOUCH=1",
              "-I", gpu, "-I", tests, "-x", "c++", "-c", HERE / "panel_lease_rate.inc",
              "-o", work / "rate.o")
        exe = work / ("resume.exe" if os.name == "nt" else "resume")
        build("-I", bl / "stubs", "-I", drivers.ROOT / "native", bl / "backlight.cpp",
              driver, work / "display.o", work / "rate.o", "-o", exe)
        for mode in ("wake", "sleep", "retarget", "reclose", "deadline", "hard-fault",
                     "last-try", "too-late", "peer-timeout", "sleep-on-enable", "before-deadline",
                     "bad-marker"):
            subprocess.run([exe, mode], cwd=work, check=True, timeout=10)


if __name__ == "__main__":
    main()
