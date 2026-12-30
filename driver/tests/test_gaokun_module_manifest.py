# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay physical board source selection without a compiler, SDK, network or device."""
import ast
from collections import Counter
import os
from pathlib import Path
import re
import shutil
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
NATIVE = "board/gaokun3/native/"
LIB = "tools/_lib/"
TEMP_PARENT = None


def read(path):
    return (ROOT / path).read_text(encoding="utf-8")


def native_files():
    root = ROOT / NATIVE
    return {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()}


def isolated(path, name, **env):
    """Use only the selected function. Do not import board configuration or run its setup."""
    node, = [n for n in ast.parse(read(LIB + path)).body
             if isinstance(n, ast.FunctionDef) and n.name == name]
    exec(compile(ast.Module([node], type_ignores=[]), path, "exec"), env)
    return env[name]


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def replay(root, kind):
    src, out = root / NATIVE, root / kind
    out.mkdir()
    package = root / "src/UniXNU-sheng/package"
    package.mkdir(parents=True, exist_ok=True)
    for name in ("SourceRootBinding.cpp", "BootPower.h"):
        (package / name).touch()
    seen, late, abi = {}, {}, {}

    def collect(tree, source, obj, flags):
        require(obj.name not in seen, "duplicate output " + obj.name)
        seen[obj.name] = (source, tuple(flags))
        if obj.name == "GaokunWifiProbe.o":
            obj.write_bytes(b"")  # placeholder for the unrelated probe readback

    def objcopy(tool, section, symbol, obj, result):
        assert Path(tool).stem == "llvm-objcopy"
        assert section == "--remove-section=__DATA,__mod_init_func"
        assert symbol == "--globalize-symbol=__GLOBAL__sub_I_" + seen[obj.name][0].name
        late[result.name] = obj.name

    def export(repo, rev, dest, *names):
        for name in names:
            p = dest / ("include/nw_abi.h" if name == "include" else name)
            p.parent.mkdir(exist_ok=True, parents=True)
            p.touch()

    def simulate(cmd, cwd=None, check=False):
        assert cmd[:2] in (["xcrun", "ar"], ["xcrun", "ld"]) and check
        if cmd[1] == "ar":
            (Path(cwd) / "core.o").touch()

    # Execute the actual Wi-Fi object list. Substitute only external source data and tools.
    identity = lambda text: text
    noop = lambda *a, **kw: None
    empty = lambda *a: []
    wifi = isolated("wifi/port.py", "objects", Path=Path, TemporaryDirectory=TemporaryDirectory,
                    checked_core=lambda: ({"objects": 1}, b""), require=require, export=export,
                    sp=NS(run=simulate, check_output=lambda *a, **kw: "_nw_wifi_start\n"),
                    MODULE=None, MODULE_REV=None, GTS=None, GTS_REV=None,
                    scan_api=identity, scan_header=identity, scan_storage=identity, adapt=identity, adapt_net=identity)
    himax = isolated("native_touch.py", "himax", himax_tracker=noop, X=root,
                     kernel_src_pins=lambda: {"MisaZhu/ewokos.hardwares": "fixture"}, read=lambda *a: "")
    stubs = dict(native_touch=NS(himax=himax, digitizer=noop), board_drivers=NS(prepare=noop),
                 cover_abi=NS(header=noop, verify=noop), platform_a690=NS(QCOM=root),
                 iris=NS(clocks=lambda p: p/"clocks.c", sheng_memory=noop, common=empty, gen1=lambda p: p/"gen1.c"),
                 iris_decode=NS(stage=empty, probes=noop),
                 adsp=NS(sources=lambda p: ([], []), output_service=lambda p: p/"audio.cpp"))
    releases = {}
    # Only constant assignments from the release table are needed.
    for node in ast.parse(read(LIB + "native_releases.py")).body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id in {
                "STABLE", "VARIANTS", "ORDERED_SMP", "USB_SURVEYS"}:
            exec(compile(ast.Module([node], type_ignores=[]), "native_releases.py", "exec"), releases)
    modules = isolated("device.py", "modules", R=root, X=root, SOURCE=src, OUT=out, M=root, LLVM=root,
                       rebuild=NS(release=NS(ACTIVE=True), BUILD="26C62"), os=os, shutil=shutil,
                       VARIANTS=releases["VARIANTS"], USB_SURVEYS=releases["USB_SURVEYS"], require=require,
                       port=NS(objects=wifi), run=objcopy, read=lambda *a: "", compile_readiness=noop,
                       desktop_gpu=NS(accelerator=lambda tree: out/"metal.o"), make_transport=noop,
                       bindings=lambda *args, **kwargs: abi.update(kwargs))
    with patch.dict(os.environ, {"GK3_BUILD_KIND": kind}, clear=True), patch.dict(sys.modules, stubs):
        members = modules(root, out, collect)
    return Counter(p.name for p in members), seen, late, abi


class BoardManifest(unittest.TestCase):
    def test_physical_modules(self):
        files = native_files()
        with TemporaryDirectory(dir=TEMP_PARENT) as tmp:
            root = Path(tmp)
            for kind in ("stable", "spi", "digitizer"):
                with self.subTest(kind=kind):
                    stable, spi = kind == "stable", kind != "digitizer"
                    members, seen, late, abi = replay(root, kind)
                    self.assertFalse([name for name, count in members.items() if count != 1])
                    for obj, (source, flags) in seen.items():
                        if source.is_relative_to(root / NATIVE):
                            self.assertIn(source.relative_to(root / NATIVE).as_posix(), files)
                        self.assertIn("-DGK3_MAIN=" + str(int(stable)), flags)
                        self.assertIn("-DGK3_SPI=" + str(int(spi)), flags)
                        self.assertIn("-DGK3_NATIVE_TOUCH=1", flags)
                        self.assertIn(f"-I{root / NATIVE}/Himax", flags)
                        self.assertIn(f"-I{root / NATIVE}", flags)
                    self.assertEqual(abi["hid"].name, "GaokunTouch.late.o")
                    self.assertEqual(members["GaokunTouch.late.o"], 1)
                    for key, unit in (("slpi_als", "GaokunSlpiAls"), ("hid_sensors", "GaokunHidSensors"),
                                      ("board_hid", "GaokunBoardHid")):
                        self.assertEqual(abi[key].name if abi[key] else None, unit + ".late.o" if stable else None)
                        self.assertEqual(members[unit + ".late.o"], int(stable), unit)
                    for delayed, original in late.items():
                        self.assertEqual(members[delayed], 1, delayed)
                        self.assertNotIn(original, members)
                    for unit in ("GaokunSpi", "HimaxFrame", "hx-algo", "himax_protocol"):
                        self.assertEqual(members[unit + ".o"], int(spi), unit)
                    for unit in ("GaokunSlpi", "GaokunWifiProbe", "GaokunAthCore", "Gts8WifiStack",
                                 "Gts8WifiNet", "GaokunTelemetrySysctl", "GaokunBacklightSysctl"):
                        self.assertEqual(members[unit + ".o"], int(stable), unit)
                    self.assertNotIn("wifi_w2_compile.o", members)

    def test_driver_headers_and_consumers(self):
        files = native_files()
        for source, required in {
            "GaokunSlpi.cpp": ["GaokunSlpiAlsModel.h"],
            "GaokunSlpiAls.cpp": ["GaokunSlpiAlsModel.h", "OriginalHidEventServiceABI.h"],
            "GaokunTouch.cpp": ["GaokunPen.inc", "GaokunTouchStats.h", "Himax/GaokunSpi.h"],
            "GaokunPen.inc": ["GaokunPenProtocol.h", "GaokunPenSolver.h"],
            "Himax/HimaxFrame.c": ["GaokunPenMaster.h"],
            "Himax/GaokunSpi.cpp": ["GaokunTouchIrq.h", "GaokunSpi.h", "GaokunTouchStats.h"],
            "GaokunWifiProbe.cpp": ["GaokunWifiOwner.inc", "GaokunAth11k.inc", "GaokunWifiSmmu.h"],
            "GaokunAthWorker.inc": ["GaokunWifiMsi.h", "GaokunWifiBoot.h"],
        }.items():
            includes = re.findall(r'^\s*#\s*include\s*"([^"]+)"', read(NATIVE + source), re.M)
            for name in required:
                self.assertIn(name, includes, source)
                self.assertTrue(any((d / name).as_posix() in files for d in
                                    (Path(source).parent, Path("."), Path("Himax"))), name)
        for field in ("irqMode", "irqFired", "irqSpurious", "irqStorm", "irqForeignPin"):
            self.assertIn(field, read(NATIVE + "GaokunTouchStats.h"))
            self.assertIn("GaokunTouchStats::" + field, read(NATIVE + "GaokunTouch.cpp"))
            self.assertIn("gTouch." + field, read(NATIVE + "Himax/GaokunSpi.cpp"))
        for symbol in ("geniIrqArmed", "waitForGeniIrq"):
            for file in ("Himax/GaokunSpi.h", "Himax/GaokunSpi.cpp", "GaokunTouch.cpp"):
                self.assertIn(symbol + "(", read(NATIVE + file))
        self.assertIn('PE_parse_boot_argn("gk-touch-irq"', read(NATIVE + "Himax/GaokunSpi.cpp"))
        package = ast.parse(read(LIB + "device_package.py"))
        settings = {node.targets[0].id: node.value for node in package.body
                    if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)}
        self.assertEqual(ast.literal_eval(settings["TOUCH_IRQ"]), "gk-touch-irq")
        self.assertIn("TOUCH_IRQ", [node.id for node in ast.walk(settings["EXPERIMENTS"])
                                    if isinstance(node, ast.Name)])
        self.assertRegex(read(LIB + "device_install.py"), r'TOUCH_IRQ,\s*b"GaokunTouchIrqMode"')
        self.assertIn('"GaokunTouchIrqMode"', read(NATIVE + "GaokunTouch.cpp"))
        for symbol in ("gaokun_pen_report", "gaokun_pen_disconnected"):
            self.assertIn('extern "C" void ' + symbol + "(", read(NATIVE + "GaokunPen.inc"))
            self.assertGreaterEqual(read(NATIVE + "GaokunBoardHid.cpp").count(symbol + "("), 2)
        for symbol in ("gaokun_slpi_als_ready", "gaokun_slpi_als_read_sample"):
            self.assertIn('extern "C" bool ' + symbol + "(", read(NATIVE + "GaokunSlpi.cpp"))
        self.assertIn("gaokun_slpi_als_poll_start();", read(NATIVE + "GaokunSession.cpp"))
        for file in ("device_abi.py", "device_package.py"):
            self.assertIn("__ZTV16GaokunSlpiAlsHid", read(LIB + file))
        for header in ("GaokunAthWorker.inc", "GaokunAthRun.inc"):
            self.assertIn(header, files)
            self.assertIn('#include "' + header + '"', read(LIB + "wifi/port.py"))

    def test_dp_host_manifest(self):
        # DP is exercised by the two host harnesses. No device activation is inferred.
        declared = set()
        for name, groups in (("aux", {"NATIVE_FILES"}), ("bringup", {"SOURCES", "HEADERS"})):
            for node in ast.parse(read("tests/test_gaokun_dp_" + name + ".py")).body:
                if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) in groups:
                    declared.update(n.value for n in ast.walk(node.value) if isinstance(n, ast.Constant)
                                    and isinstance(n.value, str) and n.value.startswith("GaokunDp"))
        self.assertEqual(declared, {p for p in native_files() if re.fullmatch(r"GaokunDp[A-Z]\w*\.(h|cpp)", p)})
        for source in declared:
            if source.endswith(".cpp"):
                self.assertIn('#include "' + source[:-4] + '.h"', read(NATIVE + source))


if __name__ == "__main__":
    unittest.main()
