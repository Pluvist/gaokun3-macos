# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline public-input checks. No checkouts, build imports, or payloads."""
import argparse
import ast
import contextlib
from hashlib import sha256
import io
from pathlib import Path
import subprocess
import sys
import tomllib
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
REF = None


def read(path):
    if REF is None:
        return (ROOT / path).read_text(encoding="utf-8")
    return subprocess.check_output(
        ["git", "--no-lazy-fetch", "-C", str(ROOT), "cat-file", "blob", REF + ":" + path],
        encoding="utf-8",
    )


def load(path, function, constants=(), **scope):
    # Extract the real function without resolving a builder's local directories.
    tree = ast.parse(read(path), filename=path)
    tree.body = [n for n in tree.body if (
        isinstance(n, ast.FunctionDef) and n.name == function or
        isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in constants for t in n.targets) or
        isinstance(n, ast.AnnAssign) and isinstance(n.target, ast.Name) and n.target.id in constants
    )]
    scope.update(Path=Path, tomllib=tomllib, sha256=sha256)
    exec(compile(tree, path, "exec"), scope)
    return scope


def modules(path):
    call, = [n for n in ast.walk(ast.parse(read(path))) if isinstance(n, ast.Call)
             and any(isinstance(a, ast.Constant) and a.value == "submodule" for a in n.args)]
    argv = [n.value if isinstance(n, ast.Constant) else None for n in call.args]
    if argv[:6] != ["git", "-C", None, "submodule", "update", "--init"] or ast.unparse(call.args[2]) != "U":
        raise ValueError("expected explicit UniXNU submodule initialization")
    return set(argv[argv.index("--") + 1:])


class PublicInputs(unittest.TestCase):
    def setUp(self):
        self.lock = Mock()
        self.lock.read_text.return_value = read("pins/sources.lock.toml")
        self.pins = tomllib.loads(self.lock.read_text())

    def test_default_fetch_scope(self):
        scope = load("tools/fetch.py", "main", ("LOCAL_NAMES",), argparse=argparse,
                     SOURCES_LOCK=self.lock, upstream_root=lambda: Path("mock"), ROOT=Path("mock"))
        output = io.StringIO()
        with patch.object(sys, "argv", ["fetch.py", "--dry-run"]), contextlib.redirect_stdout(output):
            scope["main"]()
        rows = [line.split() for line in output.getvalue().splitlines() if line and not line.startswith("#")]
        expected = []
        for group in ("upstream", "kernel_src"):
            for name, entry in self.pins[group].items():
                alias = name.split("/")[-1]
                if group == "upstream":
                    alias = scope["LOCAL_NAMES"].get(name, alias)
                commit = "HEAD" if name == "TravMurav/slbounce" else entry["commit"]
                expected.append([alias, commit, entry["url"]])
        self.assertCountEqual(rows, expected)
        self.assertNotEqual(self.pins["kernel_src"]["UniXNU/UniXNU"]["commit"],
                            self.pins["upstream"]["UniXNU/UniXNU"]["commit"])

    def test_unixnu_modules(self):
        kits = {"kits/AdrenoFirmware", "kits/ArmSmmu4K", "kits/AdrenoPM4"}
        self.assertEqual(modules("tools/_lib/stack.py"), kits)
        self.assertEqual(modules("tools/_lib/rebuild.py"), kits | {"kits/VerifiedRoot", "drivers/VirtioMmioBlock"})

    def test_gnu_efi_gitlink_mismatch(self):
        sp, source = Mock(), Mock()
        sp.check_output.return_value = "0" * 40
        scope = load("tools/build_adsp_efi.py", "stage", SOURCES_LOCK=self.lock,
                     git=lambda *args: args, archive=Mock(), source=source, efi_pair=Mock(), sp=sp)
        with self.assertRaisesRegex(ValueError, "gnu-efi does not match"):
            scope["stage"](Path("unused"), Path("unused"))
        pin = self.pins["adsp"]["stephan-gh/qebspil"]
        sp.check_output.assert_called_once_with(
            (source.return_value, "rev-parse", pin["commit"] + ":external/gnu-efi"), text=True)
        source.assert_called_once()

    def test_slpi_pin_and_local_input(self):
        dsp = load("tools/build_adsp_efi.py", "read_verified", ("SLPI_FW_BYTES",), SOURCES_LOCK=self.lock)
        fw = self.pins["slpi"]["firmware"]
        # The additive R2 pin has no R1 digest to compare against.
        self.assertEqual(fw["sha256"], "9c1ce6f51fc51b624906966b2ca3865f51b8922df07c22262f831aa923c51cad")
        path = Mock()
        args = (path, "slpi", dsp["SLPI_FW_BYTES"], "SLPI", "--slpi-firmware")
        path.is_file.return_value = False
        with self.assertRaises(SystemExit) as exc:
            dsp["read_verified"](*args)
        self.assertIn(fw["source"], str(exc.exception))
        path.read_bytes.assert_not_called()
        path.is_file.return_value = True
        path.read_bytes.return_value = bytes(dsp["SLPI_FW_BYTES"])
        with self.assertRaisesRegex(ValueError, "unexpected SC8280XP SLPI"):
            dsp["read_verified"](*args)

    def test_sensor_inputs_hash_before_normalization(self):
        pack = load("tools/build_slpi_pack.py", "_read_checked",
                    ("SENSOR_FILES", "RSCS_SHA256", "FIRMWARE_COMMIT", "PACKAGES_COMMIT"))
        self.assertEqual(len({row[0] for row in pack["SENSOR_FILES"]}), 34)
        self.assertEqual(len(pack["SENSOR_FILES"]), 34)
        for key in ("FIRMWARE_COMMIT", "PACKAGES_COMMIT"):
            self.assertRegex(pack[key], r"^[a-f0-9]{40}$")
        for digest in [pack["RSCS_SHA256"], *(row[2] for row in pack["SENSOR_FILES"])]:
            self.assertRegex(digest, r"^[a-f0-9]{64}$")
        checked = pack["_read_checked"]
        path = Mock()
        path.is_file.return_value = False
        with self.assertRaises(FileNotFoundError):
            checked(path, pack["RSCS_SHA256"], normalize_crlf=False)
        path.read_bytes.assert_not_called()
        path.is_file.return_value = True
        path.read_bytes.return_value = b"x\r\n"
        self.assertEqual(checked(path, sha256(b"x\r\n").hexdigest(), normalize_crlf=True), b"x\n")
        with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            checked(path, sha256(b"x\n").hexdigest(), normalize_crlf=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--repo", type=Path, default=ROOT)
    parser.add_argument("--ref")
    args, rest = parser.parse_known_args()
    ROOT, REF = args.repo, args.ref
    unittest.main(argv=[sys.argv[0], *rest])
