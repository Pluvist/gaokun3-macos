#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Check loader pairing before opening a package, firmware or ESP."""
import json
from pathlib import Path
import struct
import subprocess as sp
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import efi_pair


def sample(subsystem):
    # Only the fixed fields used for identifying the three roles.
    b = bytearray(256)
    b[:2] = b"MZ"
    struct.pack_into("<I", b, 60, 64)
    b[64:70] = b"PE\0\0\x64\xaa"
    struct.pack_into("<H", b, 64 + 24, 0x20b)
    struct.pack_into("<H", b, 64 + 92, subsystem)
    return bytes(b) + (efi_pair.DRIVER_TAG if subsystem == 12 else b"")


class EfiPair(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.images = tuple(map(sample, (10, 11, 12)))
        self.paths = tuple(self.root / name for name in efi_pair.NAMES)
        self.receipt = self.root / efi_pair.RECEIPT
        for path, data in zip(self.paths, self.images):
            path.write_bytes(data)
        self.receipt.write_text(json.dumps(efi_pair.receipt(self.images)))

    def test_valid_and_explicit_legacy(self):
        self.assertEqual(efi_pair.read_set(self.paths, paired=True), self.images)
        self.receipt.unlink()
        with self.assertRaises(ValueError):
            efi_pair.read_set(self.paths, paired=False)
        self.paths[2].write_bytes(sample(11))
        self.assertEqual(efi_pair.read_set(self.paths, paired=False)[2], sample(11))
        with self.assertRaises(ValueError):
            efi_pair.read_set(self.paths, paired=True)

    def test_every_member_is_bound(self):
        for path, data in zip(self.paths, self.images):
            path.write_bytes(data + b"wrong build")
            for paired in (True, False):
                with self.subTest(path=path, paired=paired), self.assertRaises(ValueError):
                    efi_pair.read_set(self.paths, paired=paired)
            path.write_bytes(data)

    def test_foreign_revision(self):
        r = json.loads(self.receipt.read_text())
        r["sources"]["LordCasser/DarwinBoot"] = "0" * 40
        self.receipt.write_text(json.dumps(r))
        with self.assertRaises(ValueError):
            efi_pair.read_set(self.paths, paired=True)

    def test_invalid_header(self):
        for n in range(158):
            self.assertFalse(efi_pair.subsystem(self.images[2][:n]))
        with self.assertRaises(ValueError):
            efi_pair.receipt(self.images[::-1])
        with self.assertRaises(ValueError):
            efi_pair.receipt((self.images[0], self.images[1], self.images[2][:256]))

    def test_mismatch_and_mixed_arguments_leave_no_output(self):
        out = self.root / "out"
        self.paths[1].write_bytes(sample(11) + b"other")
        for extra, reason in (([], "do not match"), (["--loader", self.paths[0]], "cannot be mixed")):
            result = sp.run([sys.executable, "-B", ROOT / "tools/esp_export.py", "--output", out,
                             "--efi-dir", self.root, "--tcblaunch", self.paths[0], *extra],
                            capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(reason, result.stderr)
            self.assertFalse(out.exists())


if __name__ == "__main__":
    unittest.main()
