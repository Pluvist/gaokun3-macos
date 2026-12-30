# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Regression tests for the 26C62 Bluetooth build, with no firmware or compiler."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
import uuid
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
sys.path.insert(0, str(ROOT / "tools"))
import build_kernel

if os.name == "posix":
    # Import the board tools without requiring a private 26C62 layout.
    with tempfile.TemporaryDirectory() as work:
        layout = Path(work) / "layout.json"
        volumes = {key: str(uuid.uuid4()) for key in ("os", "data", "app", "systemos", "container")}
        layout.write_text(json.dumps(dict(volumes, bytes=4096)))
        with patch.dict(os.environ, GK3_OS="26C62", GK3_APFS_LAYOUT=str(layout)):
            import device
            import device_package
            import esp_export
            import kernel_board


class StopBuild(Exception):
    pass


class BluetoothCli(unittest.TestCase):
    def test_optional_build_only_packages_the_checked_slot(self):
        for setting, expected in (("", ["device.py", "device_package.py"]),
                                  ("0", ["device.py", "device_package.py"]),
                                  ("1", ["device.py"])):
            with self.subTest(setting=setting), patch.dict(os.environ, {"GK3_BT_TTY": setting}, clear=True), \
                    patch.object(sys, "argv", ["build_kernel.py", "--skip-wifi"]), \
                    patch.object(build_kernel, "_run_lib") as run:
                build_kernel.main()
                self.assertEqual([c.args[0] for c in run.call_args_list], expected)

    def test_reject_mixed_build_before_fetch(self):
        import contextlib
        import io
        for opt, env in ((["--package-only"], {}), (["--system-keychain"], {}),
                         (["--variant", "spi"], {}), (["--iris-vt"], {}),
                         ([], {"GK3_OS": "other"}), ([], {"GK3_BT_TTY": "yes"})):
            with self.subTest(opt=opt, env=env), \
                    patch.dict(os.environ, {"GK3_BT_TTY": "1", **env}, clear=True), \
                    patch.object(sys, "argv", ["build_kernel.py", *opt]), \
                    patch.object(build_kernel, "_run_lib") as run, \
                    contextlib.redirect_stderr(io.StringIO()) as err:
                with self.assertRaises(SystemExit) as raised:
                    build_kernel.main()
                self.assertEqual(raised.exception.code, 2)
                self.assertIn("GK3_BT_TTY", err.getvalue())
                run.assert_not_called()


@unittest.skipUnless(os.name == "posix", "board build imports POSIX file locking")
class BluetoothBuild(unittest.TestCase):
    def test_verify_linkage_requires_both_directions(self):
        # Derive the mock definitions independently from the actual consumers.
        import re
        native = ROOT / "board/gaokun3/native"
        names = {"_gaokun_session_start"}
        for rel in ("GaokunBtSession.inc", "GaokunBtCore.h", "qbt/src/gk_runtime.c"):
            code = (native / rel).read_text(encoding="utf-8")
            code = re.sub(r"//[^\n]*|/\*.*?\*/", "", code, flags=re.S)
            # Runtime implements gk_runtime_* itself. Only its qbt_* calls
            # cross into another translation unit.
            prefix = "qbt_" if rel.endswith(".c") else "(?:qbt_|gk_runtime_)"
            names.update("_" + n for n in re.findall(
                r"\b" + prefix + r"\w+(?=\s*[(,}\[])", code))
        self.assertTrue({"_qbt_transport_init", "_qbt_transport_receive_for",
                         "_qbt_transport_tx_take_for", "_qbt_step", "_qbt_transmit",
                         "_gk_runtime_attach", "_qbt_set_service"} <= names)

        def nm(symbols, code="T", data="S"):
            return "\n".join("ffff " + (data if n == "_qbt_transport_activity" else code) + " " + n
                             for n in sorted(symbols))

        device._verify_bt_linkage(nm(names), True)
        # llvm-nm reports __TEXT_EXEC,__text as S/s, just like some data sections.
        for code, data in (("S", "S"), ("s", "s"), ("t", "D"), ("T", "b")):
            device._verify_bt_linkage(nm(names, code, data), True)
        for name, record in (("_qbt_step", "ffff D"), ("_qbt_transport_activity", "ffff T"),
                             ("_gk_runtime_attach", "bad-address T"), ("_qbt_transport_init", "ffff A")):
            with self.subTest(name=name, record=record):
                invalid = nm(names - {name}) + f"\n{record} {name}"
                with self.assertRaisesRegex(ValueError, f"linkage missing {name}$"):
                    device._verify_bt_linkage(invalid, True)
        with self.assertRaisesRegex(ValueError, "linkage unexpected _qbt_step$"):
            device._verify_bt_linkage("ffff D _qbt_step", False)
        device._verify_bt_linkage("ffff T _gaokun_session_start", False)
        with self.assertRaisesRegex(ValueError, "WCN6855 transport linkage unexpected"):
            device._verify_bt_linkage(nm(names), False)
        for missing in sorted(names):
            with self.subTest(missing=missing):
                partial = nm(names - {missing}) + f"\nffff T {missing}_backup\n         U {missing}"
                with self.assertRaisesRegex(ValueError, f"WCN6855 transport linkage missing {missing}$"):
                    device._verify_bt_linkage(partial, True)
                if missing != "_gaokun_session_start":
                    with self.assertRaisesRegex(ValueError, f"linkage unexpected {missing}$"):
                        device._verify_bt_linkage(nm({missing}), False)
        absent = {"_qbt_receive", "_gk_runtime_attach", "_qbt_transport_init"}
        with self.assertRaisesRegex(ValueError, "missing " + ", ".join(sorted(absent)) + "$"):
            device._verify_bt_linkage(nm(names - absent), True)

    def test_keychain_marker_and_mixed_variants(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {}, clear=True), \
                patch.object(device, "OUT", Path(directory)):
            out = Path(directory)
            device._promote_candidate("stable", "a" * 64, system_keychain=True)
            os.environ["GK3_BT_TTY"] = "1"
            for kind, keychain in (("stable", True), ("spi", False)):
                with self.assertRaisesRegex(ValueError, "mixed development"):
                    device._promote_candidate(kind, "b" * 64, system_keychain=keychain)
            self.assertEqual([f.name for f in out.iterdir()], ["candidate-system-keychain"])
            self.assertEqual((out / "candidate-system-keychain").read_text().strip(), "a" * 64)

    def test_bluetooth_does_not_promote_default_export(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {}, clear=True):
            out = Path(directory)
            loader = out / "tcblaunch.exe"
            loader.touch()
            args = ["esp_export.py", "--output", str(out / "esp"), "--efi-dir", directory,
                    "--tcblaunch", str(loader)]
            stable, bt = "1" * 64, "2" * 64
            with patch.object(device, "OUT", out), patch.object(device_package, "OUT", out), \
                    patch.object(esp_export.efi_pair, "read_set", return_value=(None,) * 3), \
                    patch.object(device_package, "package", side_effect=StopBuild) as package:
                os.environ["GK3_BT_TTY"] = "1"
                device._promote_candidate("stable", bt)
                self.assertFalse((out / "candidate").exists())
                self.assertEqual((out / "candidate-bt").read_text(), bt + "\n")
                with patch.object(sys, "argv", args), self.assertRaises(FileNotFoundError):
                    esp_export.main()
                package.assert_not_called()
                os.environ["GK3_BT_TTY"] = "0"
                device._promote_candidate("stable", stable)
                device._promote_candidate("spi", "3" * 64)
                os.environ["GK3_BT_TTY"] = "1"
                device._promote_candidate("stable", bt)
                self.assertEqual((out / "candidate-spi").read_text().strip(), "3" * 64)
                self.assertEqual((out / "candidate").read_text(), stable + "\n")
                for extra, expected in (([], stable), (["--package", bt], bt)):
                    with patch.object(sys, "argv", args + extra), self.assertRaises(StopBuild):
                        esp_export.main()
                    package.assert_called_once_with(reference=expected)
                    package.reset_mock()

    def test_clean_profile(self):
        with patch.dict(os.environ, {"GK3_BT_TTY": "1"}, clear=True), patch.object(os, "umask"), \
                patch.object(device, "kernel_src_pins", side_effect=StopBuild) as pins:
            with self.assertRaises(StopBuild):
                device.build()
            self.assertEqual(os.environ["GK3_BT_TTY"], "1")
            os.environ["GK3_OTHER"] = "1"
            with self.assertRaisesRegex(ValueError, "mixed build profile"):
                device.build()
            self.assertEqual(os.environ["GK3_BT_TTY"], "1")
            pins.assert_called_once()

    def test_installed_volume_policy_is_not_a_board_profile(self):
        env = {"GK3_VERIFIED_POLICY": "1", "GK3_BT_TTY": "0", "GK3_OS": "26C62"}
        with patch.dict(os.environ, env, clear=True), patch.object(device, "kernel_src_pins") as pins:
            def confirm_board():
                self.assertEqual(dict(os.environ), {"GK3_OS": "26C62"})
                raise StopBuild
            pins.side_effect = confirm_board
            with self.assertRaises(StopBuild):
                device.configure()
            self.assertEqual(dict(os.environ), env)
            os.environ["GK3_UNRELATED"] = "1"
            with self.assertRaisesRegex(ValueError, "mixed build profile"):
                device.configure()
            pins.assert_called_once()
            self.assertEqual(os.environ["GK3_VERIFIED_POLICY"], "1")

    def test_forward_to_kernel(self):
        for env in ({}, {"GK3_BT_TTY": "1"}, {"GK3_BT_TTY": "0"}, {"GK3_VERIFIED_POLICY": "1"}):
            with self.subTest(env=env), patch.dict(os.environ, env, clear=True), \
                    patch.object(os, "umask"), patch.object(device, "_configure_board") as configure, \
                    patch.object(device.rebuild, "configure", side_effect=StopBuild):
                configure.side_effect = lambda: self.assertNotIn("GK3_BT_TTY", os.environ)
                with self.assertRaises(StopBuild):
                    device.build()
                self.assertEqual(os.environ.get("GK3_BT_TTY"), env.get("GK3_BT_TTY"))
                self.assertEqual(os.environ.get("GK3_VERIFIED_POLICY"), env.get("GK3_VERIFIED_POLICY"))

    def test_compile_records(self):
        record = json.dumps(dict(arguments=["clang", "-target", "arm64e", "unit.c"],
                                 file="unit.c", directory="."))
        for unit, expected in (
            ("qbt_core.c", "bsd/DEVELOPMENT/bsd_init.o.json"),
            ("gk_runtime.c", "bsd/DEVELOPMENT/bsd_init.o.json"),
            ("qbt_tty.c", "bsd/DEVELOPMENT/bsd_init.o.json"),
            ("GaokunBacklightSysctl.c", "bsd/DEVELOPMENT/bsd_init.o.json"),
            ("other.c", "osfmk/DEVELOPMENT/startup.o.json"),
            ("other.cpp", "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json"),
        ):
            with self.subTest(unit=unit), patch.object(Path, "read_text", autospec=True,
                    return_value=record) as read, patch.object(kernel_board, "run") as run:
                kernel_board.kernel_cpp(Path("tree"), Path(unit), Path("out.o"), [])
                self.assertEqual(read.call_args.args[0].relative_to(
                    "tree/build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837").as_posix(), expected)
                self.assertIn("-Werror", run.call_args.args)


if __name__ == "__main__":
    unittest.main()
