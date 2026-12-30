# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Check A690 and Turnip addon selection without local build products."""

import hashlib
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest import mock

LIB = Path(__file__).resolve().parents[1] / "tools" / "_lib"
# Importing release_apfs normally requires a generated APFS layout.
with mock.patch.object(sys, "path", [str(LIB), *sys.path]), mock.patch.dict(
    sys.modules, release_apfs=mock.Mock()
):
    import desktop_addon as addon

PREFIX = f"GPUBundles/{addon.NAME}/Contents/"
SEED = "Resources/air-cache.nmpack"
DRIVER = "MacOS/NativeAdrenoMetal"
TURNIP = "MacOS/libvulkan_freedreno.dylib"


def archive(entries):
    body = bytearray()
    for path, data, mode in entries:
        name = path.encode() + b"\0"
        # Stored zlib blocks keep the decoy seed path visible in payload bytes.
        packed = zlib.compress(data, level=0)
        body += struct.pack("<IIQQ", len(name), mode, len(data), len(packed))
        for part in (name, packed):
            body += part + bytes(-len(part) % 8)
    return struct.pack("<8sIIQ", b"NGPUADD2", len(entries), 0, 24 + len(body)) + body


class AddonLayouts(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.contents = self.root / addon.NAME / "Contents"
        self.files = {
            "Info.plist": b"plist",
            "_CodeSignature/CodeResources": b"resources",
            "Resources/gpu-build.json": b"{}",
            DRIVER: b"native",
            TURNIP: (PREFIX + SEED).encode() + b"\0",
            SEED: b"pack",
        }
        for name, data in self.files.items():
            path = self.contents / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)

    def validate(self, extra=None):
        files = ["Info.plist", "_CodeSignature/CodeResources", "Resources/gpu-build.json", DRIVER]
        if extra:
            files.append(extra)
        entries = [
            (PREFIX + name, self.files[name], 0o755 if name.startswith("MacOS/") else 0o644)
            for name in files
        ]
        entries.append(("GPUBundles/NativeAdrenoMetal.publish", b"1\n", 0o644))
        entries.append((addon.BOOT_NAME, b"helper", 0o755))
        payload = self.root / "Desktop.gpuaddon"
        payload.write_bytes(archive(entries))
        base = self.root / "Release.trustcache"
        base.write_bytes(struct.pack("<II", 1, 8) + b"base")
        trust = self.root / "Desktop.trustcache"
        hashes = list(addon.CDHASH.values()) if extra == TURNIP else ["ac" * 20]
        hashes.append(addon.BOOT_CD)
        module = struct.pack("<I16sI", 2, bytes(16), len(hashes))
        module += b"".join(bytes.fromhex(h) + b"\2\0\0\0" for h in sorted(hashes))
        trust.write_bytes(struct.pack("<III", 2, 12, 16) + b"base" + module)
        with mock.patch.multiple(
            addon, NM_A690_PLUGIN=self.root, NM_RELEASES=self.root / "releases", PLUGIN=self.root,
            BOOT_SHA=hashlib.sha256(b"helper").hexdigest(),
            _nm_a690_receipt=mock.Mock(return_value={"cdhash": "ac" * 20}),
            release_os=mock.Mock(trustcache=base.read_bytes),
        ):
            addon.validate(payload, trust, base, require_shim=True)

    def test_only_archived_keys_select_seed(self):
        self.validate()
        self.validate(TURNIP)
        self.validate(SEED)
        (self.contents / SEED).write_bytes(b"other")
        with self.assertRaisesRegex(ValueError, "addon roundtrip"):
            self.validate(SEED)
        (self.contents / SEED).unlink()
        self.validate()
        self.validate(TURNIP)
        with self.assertRaises(FileNotFoundError):
            self.validate(SEED)
