# SPDX-License-Identifier: BSD-2-Clause-Patent
import hashlib
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import gaokun_bt_adt as adt
from gaokun_bt_adt import firmware, insert


def prop(key, value, flag=0):
    return struct.pack("<32sI", key, flag | len(value)) + value + bytes(-len(value) % 4)


def header(name, children):
    return struct.pack("<II", 1, children) + prop(b"name", name + b"\0")


def image(kind, size):
    return bytearray(struct.pack("<I", kind | ((size - 4) << 8))) + bytearray(size - 4)


class BluetoothTree(unittest.TestCase):
    tree = header(b"device-tree", 1) + header(b"chosen", 0)

    def setUp(self):
        # Same synthetic layout as gaokun_bt_uart.cpp. Only replace the
        # expected digests in this test, never the hashing or file checks.
        fw = image(1, 152784)
        fw[14] = 3
        nvm = image(2, 6450)
        struct.pack_into("<HH", nvm, 4, 1, 119)
        struct.pack_into("<HH", nvm, 135, 17, 6)
        struct.pack_into("<HH", nvm, 153, 27, len(nvm) - 165)
        self.values = {"gk-bt-patch": bytes(fw), "gk-bt-config": bytes(nvm)}
        nvm[148], nvm[289] = 7, 9
        self.raw = bytes(nvm)
        pins = patch.multiple(adt, PATCH=hashlib.sha256(fw).hexdigest(),
                              NVM=hashlib.sha256(self.raw).hexdigest(),
                              UART=hashlib.sha256(self.values["gk-bt-config"]).hexdigest())
        pins.start()
        self.addCleanup(pins.stop)

    def test_only_chosen_changes(self):
        root = header(b"device-tree", 2)
        attrs = prop(b"name", b"chosen\0") + prop(b"seed", b"abc", 1 << 31)
        tail = header(b"memory-map", 0) + header(b"cpu", 0)
        tree = root + struct.pack("<II", 2, 1) + attrs + tail
        result = insert(tree, self.values)
        extra = b"".join(prop(k.encode(), v) for k, v in self.values.items())
        self.assertEqual(result, root + struct.pack("<II", 4, 1) + attrs + extra + tail)
        with self.assertRaises(ValueError):
            insert(result, self.values)

    def test_missing_duplicate_and_truncated_nodes(self):
        chosen = header(b"chosen", 0)
        for tree in (b"", header(b"device-tree", 0), header(b"device-tree", 2) + chosen * 2,
                     header(b"device-tree", 1) + chosen[:-1]):
            with self.assertRaises(ValueError):
                insert(tree, self.values)

    def test_reject_unverified_pairs(self):
        fw, config = self.values.values()
        for values in ({}, {"gk-bt-patch": fw}, {"gk-bt-config": config},
                       {**self.values, "extra": b""}, {"gk-bt-config": fw, "gk-bt-patch": config},
                       {**self.values, "gk-bt-patch": fw[:-1]},
                       {**self.values, "gk-bt-config": self.raw}):
            with self.assertRaises(ValueError):
                insert(self.tree, values)
        for index in (1, 6, 135, 137, 148, 155, 289, -1):
            bad = bytearray(config)
            bad[index] ^= 1
            with self.subTest(index=index), self.assertRaises(ValueError):
                insert(self.tree, {**self.values, "gk-bt-config": bytes(bad)})

    def test_malformed_nodes_and_partial_pairs(self):
        parent = header(b"device-tree", 1) + header(b"chosen", 1)
        for child in (bytes(8), header(b"", 0), header(b"a/b", 0), header(b"a\0b", 0),
                      header(b"\xff", 0)):
            with self.assertRaises(ValueError):
                insert(parent + child, self.values)
        with self.assertRaises(ValueError):
            insert(header(b"device-tree", 3) + header(b"chosen", 0) + header(b"cpu", 0)*2,
                   self.values)
        base = header(b"device-tree", 1) + struct.pack("<II", 2, 0) + prop(b"name", b"chosen\0")
        for key in (b"", b"name", b"gk-bt-patch", b"gk-bt-config", b"gk-bt-patch\0x"):
            with self.assertRaises(ValueError):
                insert(base + prop(key, b"x", 1 << 31), self.values)

    def test_input_pair(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            fw = root / "wcnhpbtfw21.tlv"
            nvm = root / "wcnhpnv21g.bin"
            fw.write_bytes(self.values["gk-bt-patch"])
            nvm.write_bytes(self.raw)
            self.assertEqual(firmware(root), self.values)
            self.assertEqual(nvm.read_bytes(), self.raw)
            with patch.object(adt, "UART", adt.NVM), self.assertRaisesRegex(ValueError, "UART"):
                firmware(root)
            for path in (fw, nvm):
                good = path.read_bytes()
                for bad in (good[:-1], good + b"x", bytes(len(good))):
                    path.write_bytes(bad)
                    with self.assertRaisesRegex(ValueError, path.stem):
                        firmware(root)
                path.write_bytes(good)

    def test_exclusive_complete_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            src, dst = root / "tree", root / "output"
            src.write_bytes(self.tree)
            (root / "wcnhpbtfw21.tlv").write_bytes(self.values["gk-bt-patch"])
            (root / "wcnhpnv21g.bin").write_bytes(self.raw)
            with patch.object(sys, "argv", ["adt", str(src), tmp, str(dst)]):
                # Short write the real stream, keeping close/cleanup intact.
                fdopen = adt.os.fdopen

                def short_write(*args):
                    stream = fdopen(*args)
                    write = stream.write
                    stream.write = lambda data: write(data[:5])
                    return stream

                with patch.object(adt.os, "fdopen", short_write), self.assertRaises(OSError):
                    adt.main()
                self.assertFalse(dst.exists())
                adt.main()
                with self.assertRaises(FileExistsError):
                    adt.main()
                self.assertEqual(dst.read_bytes(), insert(self.tree, self.values))


if __name__ == "__main__":
    unittest.main()
