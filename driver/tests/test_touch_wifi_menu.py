# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline D39 touch/Wi-Fi menu and deployment-plan checks. No install or device I/O."""
from contextlib import ExitStack
import hashlib
import importlib.util
from itertools import product
import json
from pathlib import Path
import sys
import tempfile
import tomllib
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
TOUCH = {"gk-touch-12m": "GaokunTouchSpiHz", "gk-touch-fhop": "GaokunTouchFhopEnabled",
         "gk-touch-irq": "GaokunTouchIrqMode"}
WIFI = "gaokun-wifi-irq"
# M9 without the cover or OSK. Keep its explicit NVMe, touch and early-radio constraints.
M9 = ("gk3=1 gaokun-bl=1 gaokun-ec=1 gaokun-buttons=1 ca-triple-buffer=1 ca-free-wakeup=1 "
      "gaokun-pmap-slice=1 gaokun-wifi=5 gkp=1 gk8=2 gw=1 gaokun-ec-info=1 gk-pair=9 "
      "gkh=8 gkl=1 gk-ubwc-scan=1 gpu-ttbr=2 gaokun-esp-rw=0 gk-dpu-rot=1")
MARKERS = """GaokunTouchTransport|GaokunTouchTimedScans|GK3Touch: SPI fallback to I2C|GaokunBatteryTempValid
MAC27EFI rw=1 journal=protected|NM14 end=|NML armed=|NML ok=|NMC gpu=|NMW n=|NMT n=|NMT lock=
DCVS state=|DCVS retire=|A2B req=|A2O busy=%u unknown=%u split=%u|WSQ on=|uflips=%u uerr=%u|drot=%u
GKPT checkCpSwitch=|WIFI1 end=|WIFI1 bhi=|ATH end=|panelArms=|panelGate=|PMAP batches=|gkcp|gkpf|gaokun_pace
resume=%u overlap=%u hold=%u abort=%u|GK3EPSS: probe=|sampled=%u wb16=%u wc16=%u misc16=%u split16=%u
views=%u kept=%u lost=%u|sync=%u drift=%u paid=%u old=%u seen=%u|guard=%u retry=%u saved=%u
blit=%u test=%u rot=%u quant=%u bad=%u|firstmap=%u| tile=%u|gkfq|GK3C8: mode=|GK3C8: release=|GK3C8: online=
WC budget sharedMiB=""".replace("\n", "|").split("|")


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools/_lib" / (name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def arguments(body):
    tokens = tomllib.loads(body.decode())["entry"][0]["args"].split()
    return tokens, dict(t.partition("=")[::2] for t in tokens)


class TouchWifi(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        ctx = ExitStack()
        cls.addClassCleanup(ctx.close)
        out = Path(ctx.enter_context(tempfile.TemporaryDirectory(dir=ROOT)))
        cls.out = out
        (out / "board").mkdir()
        (out / "board/gaokun3.json").write_text("{}")
        for path in ("D30-Screen.toml", "D30-Screen.sha256", "gaokun3/native/GaokunProfile.def"):
            dest = out / "board" / path
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes((ROOT / "board" / path).read_bytes())
        stubs = dict(paths=NS(ROOT=out, runtime_dir=lambda name: out / name),
                     release_apfs=NS(ACTIVE=True, BETA="26C5035r"), device=NS(OUT=out, LLVM=None),
                     rebuild=NS(OS={}, C=None, U=None, Z=None, adt_board=None, expect_board_soc=None, props=None),
                     desktop_addon=NS(), osk=NS(), stack=NS(read=None), native_releases=load("native_releases"),
                     wifi=NS(services=NS(validate=Mock(), check_installed_services=Mock())),
                     journal=NS(MARK=None, records=None), probe=NS(GUARD="", READ="", ssh=None),
                     device_identity=NS(DIR=out, store=lambda path, data: out / "fixture.adt"))
        ctx.enter_context(patch.dict(sys.modules, stubs))
        sys.modules["d30"] = load("d30")
        cls.p = sys.modules["device_package"] = load("device_package")
        cls.i = load("device_install")
        cls.i._expand_cpu8_adt = lambda data: data
        (out / "fixture.adt").write_bytes(b"fixture")
        cls.i.service_trust = lambda *a: out / "service.fixture"
        (out / "service.fixture").write_bytes(b"fixture")
        cls.root = out / "fixture"
        (cls.root / cls.p.D31).parent.mkdir(parents=True)
        (cls.root / cls.p.MENU).write_bytes(cls.p.menu())
        (cls.root / (cls.p.D31 + ".adt")).write_bytes(b"fixture")
        cls.i.package = lambda **kw: (cls.root, {n: cls.p.digest(cls.root / n)
                                                for n in (cls.p.D31, cls.p.D31 + ".adt", cls.p.MENU)})
        cls.tags = set(MARKERS) | set(cls.p.effective(M9)) | set(TOUCH) | set(TOUCH.values()) | {WIFI}

    def plan(self, flags, omit=None, installed=False):
        # Missing key is replaced by a longer string to catch substring-only checks.
        tags = (self.tags - {omit}) | ({omit + "-old"} if omit in (*TOUCH, WIFI) else set())
        (self.root / self.p.D31).write_bytes(("\0".join(sorted(tags)) + "\0").encode())
        hashes, paths = self.i.deployment(self.p.D31, installed=installed, flags=flags)
        body = paths[self.p.MENU].read_bytes()
        self.assertEqual(hashes[self.p.MENU], hashlib.sha256(body).hexdigest())
        self.assertEqual(body, self.p.menu(flags=flags))
        return body

    def test_cross_product(self):
        daily = (ROOT / "board/gaokun3/configs/rework-daily.args").read_text().strip()
        for base in ("", daily, M9):
            self.assertFalse(set((*TOUCH, WIFI)).intersection(arguments(self.p.menu(flags=base))[1]))
        lengths = []
        for values in product((None, "0", "1"), repeat=3):
            for poll in (False, True):
                added = {k: v for k, v in zip(TOUCH, values) if v is not None}
                if poll:
                    added[WIFI] = "0"
                flags = " ".join([M9, *(f"{k}={v}" for k, v in added.items())])
                with self.subTest(added=added):
                    body = self.plan(flags)
                    tokens, actual = arguments(body)
                    self.assertEqual(len(tokens), len(actual))
                    self.assertEqual(actual, {**arguments(self.p.menu(flags=M9))[1], **added})
                    self.assertEqual(self.p.effective(self.p.compact(self.p.expand(flags))), self.p.effective(flags))
                    lengths.append(len(" ".join(tokens).encode()))
        self.assertEqual(len(lengths), 54)
        self.assertLess(max(lengths), 1024)
        print("D39 plans", len(lengths), "argument bytes", min(lengths), max(lengths))

    def test_touch_capabilities(self):
        for v in ("0", "1"):
            flags = M9 + " " + WIFI + "=0 " + " ".join(k + "=" + v for k in TOUCH)
            for key, marker in TOUCH.items():
                for omitted in (key, marker):
                    with self.subTest(value=v, missing=omitted), self.assertRaisesRegex(ValueError, "selected image lacks " + key):
                        self.plan(flags, omit=omitted)

    def test_poll_capability_and_readback(self):
        flags = M9 + " " + " ".join(k + "=0" for k in TOUCH)
        self.plan(flags, omit=WIFI)
        poll = flags + " " + WIFI + "=0"
        # Reconstruct the recorded historical menu, even if the operator passes new flags.
        with tempfile.TemporaryDirectory(dir=self.out) as work, patch.object(self.i, "OUT", Path(work)):
            marker = Path(work) / "installed"
            marker.write_text(self.p.digest(self.root / self.p.D31) + "\n")
            (Path(work) / "installed-options.json").write_text(json.dumps(
                dict(sha256=marker.read_text().strip(), flags=poll)))
            _, paths = self.i.deployment(self.p.D31, installed=True, flags=M9)
            self.assertEqual(paths[self.p.MENU].read_bytes(), self.p.menu(flags=poll))
            marker.write_text("0" * 64 + "\n")
            with self.assertRaisesRegex(ValueError, "option marker mismatch"):
                self.i.deployment(self.p.D31, installed=True, flags=M9)
        with self.assertRaisesRegex(ValueError, "selected image lacks " + WIFI):
            self.plan(poll, omit=WIFI)

    def test_invalid_combinations(self):
        for key in (*TOUCH, WIFI):
            for flag in (key + "=2", key + "=no", key + "=0 " + key + "=0"):
                with self.subTest(flag=flag), self.assertRaises(ValueError):
                    self.p.options(M9 + " " + flag)
            with self.assertRaises(ValueError):
                self.p.menu("D38", flags=key + "=0")
        for extra in ("gaokun-wifi-irq=1", "gaokun-wifi-irq=0 gaokun-touch-sync=0 gaokun-touch-filter=1",
                      "gaokun-wifi-irq=0 gk-vfw=1"):
            with self.assertRaises(ValueError):
                self.p.options(M9 + " gk-touch-irq=1 gk-touch-12m=1 gk-touch-fhop=1 " + extra)


if __name__ == "__main__":
    unittest.main()
