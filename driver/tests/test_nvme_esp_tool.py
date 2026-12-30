#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host unit tests for tools/nvme_esp_tool.py and tools/esp_export.py trustcache selection."""

from __future__ import annotations

import hashlib
import json
import pathlib
import struct
import sys
import tempfile
import unittest
from unittest import mock
import uuid
import zlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import esp_export  # noqa: E402
import nvme_esp_tool  # noqa: E402


def _make_fake_esp_dir(base: pathlib.Path, *, bad_log_endian: bool = False) -> pathlib.Path:
    esp = base / "esp"
    payload = "EFI/UniXNU/Payloads/kernel-d31.macho"
    files = [payload + ext for ext in ("", ".vroot", ".trustcache", ".adt", ".gpuaddon")]
    for rel in (*nvme_esp_tool.REQUIRED_ESP_PATHS, *files, *nvme_esp_tool.WIFI_PATHS):
        if rel == "GK3LOG.BIN":
            continue
        p = esp / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(b"TESTPAYLOAD" * 16)
    (esp / nvme_esp_tool.MENU).write_text(
        '[boot]\ndefault = "d31"\n[[entry]]\nid = "d31"\n'
        'path = "Payloads/kernel-d31.macho"\nargs = "-v gaokun-wifi=5 gpu-addon=1"\n'
    )
    part_uuid = nvme_esp_tool.MAC27EFI_PART_GUID
    guid_bytes = part_uuid.bytes if bad_log_endian else part_uuid.bytes_le
    log_hdr = b"GK3LOG01" + struct.pack("<II", 4096, 1024) + guid_bytes
    with (esp / "GK3LOG.BIN").open("wb") as f:
        f.write(log_hdr)
        f.truncate(nvme_esp_tool.GK3LOG_BYTES)
    return esp


def _build_synthetic_nvme(
    path: pathlib.Path,
    esp_img: bytes,
    *,
    store_guid: uuid.UUID,
    container_uuid: uuid.UUID,
    macos_name: str = "macOS",
    store_sectors: int = 16384,
    corrupt_backup_crc: bool = False,
) -> None:
    esp_lba = 2048
    esp_sectors = nvme_esp_tool.TOTAL_SECS
    macos_lba = esp_lba + esp_sectors
    total_sectors = macos_lba + store_sectors + 2048

    entries = bytearray(128 * 128)
    # Partition 1: MAC27EFI
    e1 = bytearray(128)
    e1[0:16] = nvme_esp_tool.MAC27EFI_PART_TYPE.bytes_le
    e1[16:32] = nvme_esp_tool.MAC27EFI_PART_GUID.bytes_le
    struct.pack_into("<QQ", e1, 32, esp_lba, esp_lba + esp_sectors - 1)
    name1 = "MAC27EFI".encode("utf-16le")
    e1[56 : 56 + len(name1)] = name1
    entries[0:128] = e1

    # Partition 2: macOS APFS
    e2 = bytearray(128)
    e2[0:16] = nvme_esp_tool.APFS_PART_TYPE.bytes_le
    e2[16:32] = store_guid.bytes_le
    struct.pack_into("<QQ", e2, 32, macos_lba, macos_lba + store_sectors - 1)
    name2 = macos_name.encode("utf-16le")
    e2[56 : 56 + len(name2)] = name2
    entries[128:256] = e2

    entries_crc = zlib.crc32(entries) & 0xFFFFFFFF

    def make_hdr(cur_lba: int, bak_lba: int, part_lba: int, bad_crc: bool = False) -> bytes:
        hdr = bytearray(512)
        hdr[0:8] = b"EFI PART"
        struct.pack_into("<II", hdr, 8, 0x00010000, 92)
        struct.pack_into(
            "<QQQQ",
            hdr,
            24,
            cur_lba,
            bak_lba,
            34,
            total_sectors - 34,
        )
        hdr[56:72] = uuid.UUID("11111111-2222-3333-4444-555555555555").bytes_le
        struct.pack_into("<QIII", hdr, 72, part_lba, 128, 128, entries_crc)
        crc = zlib.crc32(hdr[:92]) & 0xFFFFFFFF
        if bad_crc:
            crc ^= 0x1
        struct.pack_into("<I", hdr, 16, crc)
        return bytes(hdr)

    primary_hdr = make_hdr(1, total_sectors - 1, 2)
    backup_hdr = make_hdr(total_sectors - 1, 1, total_sectors - 33, bad_crc=corrupt_backup_crc)

    # Minimal valid APFS NXSB superblock (offset 32: magic, 36: block_size, 40: block_count, 72: container UUID)
    nxsb = bytearray(4096)
    nxsb[32:36] = b"NXSB"
    struct.pack_into("<IQ", nxsb, 36, 4096, store_sectors // 8)
    nxsb[72:88] = container_uuid.bytes

    with path.open("wb") as f:
        f.truncate(total_sectors * 512)
        f.seek(512)
        f.write(primary_hdr)
        f.seek(2 * 512)
        f.write(entries)
        f.seek(esp_lba * 512)
        f.write(esp_img)
        f.seek(macos_lba * 512)
        f.write(nxsb)
        f.seek((total_sectors - 33) * 512)
        f.write(entries)
        f.seek((total_sectors - 1) * 512)
        f.write(backup_hdr)


class TestUsbMenu(unittest.TestCase):
    def test_external_loader_and_labels(self):
        import tomllib
        paths = [r"\EFI\UniXNU\unixnu.toml", r"\EFI\UniXNU\GK3USB.CFG"]
        markers = [(x + "\0").encode("utf-16le") for x in paths]
        self.assertFalse(esp_export.efi_pair.usb_loader(markers[0]))
        self.assertTrue(esp_export.efi_pair.usb_loader(markers[1]))
        self.assertNotEqual(esp_export.USB_BLS_ENTRY, esp_export.BLS_ENTRY)
        for mode, label in (("1", "NVMe + USB FALLBACK"), ("2", "USB ONLY")):
            body = (f'[boot]\ntimeout = 5\n[ui]\ntitle = "UniXNU"\n[[entry]]\ntitle = "macOS 27.3 - D39"\n'
                    f'args = "gaokun-usb-store={mode}"\npath = "Payloads/kernel-d31.macho"\n')
            cfg = tomllib.loads(esp_export.trial_menu(body.encode(), mode).decode())
            self.assertIn(label, cfg["ui"]["title"])
            self.assertEqual(cfg["boot"]["timeout"], 0)
            entry, = cfg["entry"]
            self.assertIn(label, entry["title"])
            self.assertEqual(entry["args"], f"gaokun-usb-store={mode}")
            self.assertEqual(entry["path"], "Payloads/kernel-d31.macho")


class TestEspExportTrustcache(unittest.TestCase):
    def test_boot_args_use_candidate_service_trust(self) -> None:
        # No layout, firmware or prebuilt kernel is needed for this routing check.
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            folder = base / "candidate-a"
            folder.mkdir()
            root = base / "package"
            root.mkdir()
            stub = base / "input"
            stub.write_bytes(b"x")
            menu = (
                '[[driver]]\npath = "Drivers/Gaokun3SlBounce.efi"\n'
                '[[driver]]\npath = "Drivers/DarwinBoot.efi"\n'
                '[[entry]]\ntitle = "Gaokun - D39"\npath = "Payloads/kernel-d31.macho"\n'
                'args = "-v keepsyms=1 gaokun-wifi=5"\n'
            ).encode()
            (root / "unixnu.toml").write_bytes(menu)
            (root / "kernel-d31.macho").write_bytes(b"K")
            (root / "WIFI_FW").mkdir()
            (root / "WIFI_FW/GK3JOIN.BIN").write_bytes(b"private")
            (base / "Wifi.trustcache").write_bytes(b"stale")
            pkg = mock.Mock(OUT=base, MENU="unixnu.toml", D31="kernel-d31.macho")
            pkg.package.return_value = root, {}
            pkg.menu.return_value = menu
            opts = {"gaokun-wifi": "5"}
            pkg.effective.return_value = opts
            cache = folder / "Wifi.trustcache"
            dest = base / "export"
            cmd = ["esp_export", "--output", str(dest), "--package", folder.name, "--boot-args", "gk3=1"]
            for option in ("--loader", "--darwinboot", "--slbounce", "--tcblaunch"):
                cmd += [option, str(stub)]
            with mock.patch.dict(sys.modules, {"device_package": pkg}), mock.patch.object(sys, "argv", cmd):
                pkg.service_trust.side_effect = FileNotFoundError(str(cache))
                with self.assertRaises(FileNotFoundError):
                    esp_export.main()
                self.assertFalse(dest.exists())
                pkg.effective.assert_called_once_with("gk3=1")
                pkg.service_trust.assert_called_once_with(folder, opts)
                pkg.service_trust.side_effect = None
                pkg.service_trust.return_value = cache
                cache.write_bytes(b"match")
                with mock.patch.object(esp_export, "wifi_firmware", return_value={"WIFI_FW/amss.bin": b"fw"}) as fw:
                    esp_export.main()
                    fw.assert_called_once_with(["-v", "keepsyms=1", "gaokun-wifi=5"], None)
                self.assertEqual((dest / "WIFI_FW/amss.bin").read_bytes(), b"fw")
                self.assertIn("WIFI_FW/amss.bin", (dest / "SHA256SUMS").read_text())
                self.assertFalse((dest / "WIFI_FW/GK3JOIN.BIN").exists())
                self.assertEqual((dest / "kernel-d31.macho.trustcache").read_bytes(), b"match")

    def test_menu_drives_firmware_inventory(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            source = base / "wcn6855"
            source.mkdir()
            pins = base / "sources.lock.toml"
            lines = ["[wifi_firmware]"]
            images = {}
            for rel in nvme_esp_tool.WIFI_PATHS:
                path = source / pathlib.Path(rel).name
                images[rel] = rel.encode()
                path.write_bytes(images[rel])
                lines.append(f'"{path.name}" = "{hashlib.sha256(images[rel]).hexdigest()}"')
            pins.write_text("\n".join(lines))
            (source / "GK3JOIN.BIN").write_bytes(b"private")
            with mock.patch.object(esp_export, "SOURCES_LOCK", pins):
                for mode in (5, 6):
                    self.assertEqual(esp_export.wifi_firmware([f"gaokun-wifi={mode}"], source), images)
                amss = "WIFI_FW/amss.bin"
                self.assertEqual(esp_export.wifi_firmware(["gaokun-wifi=4"], source), {amss: images[amss]})
                self.assertEqual(esp_export.wifi_firmware([], base / "missing"), {})
                (source / "regdb.bin").write_bytes(b"stale")
                with self.assertRaisesRegex(SystemExit, "unexpected WCN6855"):
                    esp_export.wifi_firmware(["gaokun-wifi=5"], source)
                (source / "regdb.bin").unlink()
                with self.assertRaisesRegex(SystemExit, "missing Wi-Fi"):
                    esp_export.wifi_firmware(["gaokun-wifi=5"], source)


class TestNvmeEspTool(unittest.TestCase):
    def test_multiple_slots_without_wifi(self) -> None:
        nt = nvme_esp_tool
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            esp = _make_fake_esp_dir(base)
            for rel in nt.WIFI_PATHS:
                (esp / rel).unlink()
            (esp / "WIFI_FW").rmdir()
            (esp / nt.MENU).write_text(
                '[boot]\ndefault="rw4"\n' + "# pad\n" * 750 +
                '[[entry]]\nid="rw4"\npath="Payloads/kernel-rw4.macho"\nargs="gpu-addon=1"\n'
                '[[entry]]\nid="rw3"\npath="Payloads/kernel-rw3.macho"\nargs="-v"\n'
            )
            payloads = esp / "EFI/UniXNU/Payloads"
            for file in list(payloads.iterdir()):
                if file.suffix != ".gpuaddon":
                    (payloads / file.name.replace("d31", "rw3")).write_bytes(file.read_bytes())
                file.rename(payloads / file.name.replace("d31", "rw4"))
            img = base / "slots.img"
            nt.build_mac27efi_image(esp, img)
            (payloads / "kernel-rw3.macho.adt").unlink()
            with self.assertRaisesRegex(ValueError, "kernel-rw3.macho.adt"):
                nt.build_mac27efi_image(esp, img)
            nt.verify_esp_stream(img)

    def test_bad_menu(self) -> None:
        for path in ("../boot", "Payloads/kernel-../../slot.macho", "Payloads/x"):
            with self.subTest(path=path), self.assertRaisesRegex(ValueError, "kernel path"):
                nt = nvme_esp_tool
                nt._menu_paths(f'[boot]\ndefault="x"\n[[entry]]\nid="x"\npath="{path}"\n'.encode())
        with self.assertRaisesRegex(ValueError, "default boot entry"):
            nvme_esp_tool._menu_paths(b'[boot]\ndefault="gone"\n[[entry]]\nid="ok"\npath="Payloads/kernel-d31.macho"')


    def test_required_file_chains_and_truncation(self) -> None:
        nt = nvme_esp_tool
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            esp = _make_fake_esp_dir(base)
            (esp / "tcblaunch.exe").write_bytes(b"x" * (nt.CLUSTER_BYTES + 1))
            img = base / "test.img"
            nt.build_mac27efi_image(esp, img)
            with img.open("rb") as f:
                fat = nt._read_at(f, nt.RESERVED_SECS * 512, nt.SECTORS_PER_FAT * 512)
                root = nt._read_fat32_dir(f, 0, fat, nt.ROOT_CLUSTER, set(), "/")
                cluster = root["tcblaunch.exe"][1]
            for to in (0, nt.FAT_EOC, cluster, root["gk3log.bin"][1], nt.MAX_CLUSTER + 1):
                with self.subTest(to=to):
                    with img.open("r+b") as f:
                        for copy in (0, 1):
                            f.seek((nt.RESERVED_SECS + copy * nt.SECTORS_PER_FAT) * 512 + cluster * 4)
                            f.write(struct.pack("<I", to))
                    with self.assertRaisesRegex(ValueError, "FAT"):
                        nt.verify_esp_stream(img)
            with img.open("r+b") as f:
                f.truncate(8 * 1024 * 1024)
            with self.assertRaisesRegex(ValueError, "Short read"):
                nt.verify_esp_stream(img)

    def test_failed_build_preserves_previous_image(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            esp = _make_fake_esp_dir(base)
            (esp / "WIFI_FW" / "amss.bin").unlink()
            img = base / "previous.img"
            img.write_bytes(b"previous")
            with self.assertRaisesRegex(ValueError, "Missing required ESP path"):
                nvme_esp_tool.build_mac27efi_image(esp, img)
            self.assertEqual(img.read_bytes(), b"previous")
            link = base / "alias"
            link.symlink_to(img)
            with self.assertRaisesRegex(ValueError, "regular file"):
                nvme_esp_tool.build_mac27efi_image(esp, link)
            self.assertEqual(img.read_bytes(), b"previous")

    def test_build_and_verify_esp_and_negative_cases(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            esp_dir = _make_fake_esp_dir(base)
            img = base / "mac27efi.img"
            nvme_esp_tool.build_mac27efi_image(esp_dir, img)

            nvme_esp_tool.verify_esp_stream(img, 0)

            # Negative 1: corrupted LBA 6 backup boot sector must fail.
            bad_lba6 = base / "bad_lba6.img"
            nvme_esp_tool.build_mac27efi_image(esp_dir, bad_lba6)
            with bad_lba6.open("r+b") as f:
                f.seek(6 * 512)
                b0 = f.read(1)
                f.seek(6 * 512)
                f.write(bytes([b0[0] ^ 0xFF]))
            with self.assertRaises(ValueError):
                nvme_esp_tool.verify_esp_stream(bad_lba6, 0)

            # Negative 2: mkfs.fat default sectors_per_fat=2044 must fail.
            bad_spf = base / "bad_spf.img"
            nvme_esp_tool.build_mac27efi_image(esp_dir, bad_spf)
            with bad_spf.open("r+b") as f:
                for lba in (0, 6):
                    f.seek(lba * 512 + 36)
                    f.write(struct.pack("<I", 2044))
            with self.assertRaises(ValueError):
                nvme_esp_tool.verify_esp_stream(bad_spf, 0)

            # Negative 3: big-endian GK3LOG.BIN PARTUUID must be rejected at build time.
            bad_esp_dir = _make_fake_esp_dir(base / "be", bad_log_endian=True)
            with self.assertRaises(ValueError):
                nvme_esp_tool.build_mac27efi_image(bad_esp_dir, base / "be.img")

    def test_verify_nvme_positive_and_negative(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            esp_dir = _make_fake_esp_dir(base)
            esp_img_path = base / "mac27efi.img"
            nvme_esp_tool.build_mac27efi_image(esp_dir, esp_img_path)
            # The small test tree occupies only the first 7 MiB. Keep the remainder sparse.
            with esp_img_path.open("rb") as f:
                esp_bytes = f.read(8 * 1024 * 1024)

            store_guid = uuid.UUID("6A0C8280-2730-4C62-9A69-000026C62006")
            container_uuid = uuid.UUID("82E75A12-5A19-45DB-B198-4A3C5799D77B")
            layout = base / "layout.json"
            layout.write_text(
                json.dumps(
                    {
                        "store_guid": str(store_guid).upper(),
                        "container": str(container_uuid).upper(),
                        "bytes": 16384 * 512,
                    }
                )
            )

            disk = base / "nvme.img"
            _build_synthetic_nvme(
                disk, esp_bytes, store_guid=store_guid, container_uuid=container_uuid
            )
            nvme_esp_tool.verify_nvme_disk(disk, layout)

            # Negative 1: wrong GPT partition name ("macos" instead of exact "macOS").
            disk_bad_name = base / "nvme_bad_name.img"
            _build_synthetic_nvme(
                disk_bad_name,
                esp_bytes,
                store_guid=store_guid,
                container_uuid=container_uuid,
                macos_name="macos",
            )
            with self.assertRaises(ValueError):
                nvme_esp_tool.verify_nvme_disk(disk_bad_name, layout)

            # Negative 2: mismatched APFS NXSB container UUID.
            disk_bad_uuid = base / "nvme_bad_uuid.img"
            _build_synthetic_nvme(
                disk_bad_uuid,
                esp_bytes,
                store_guid=store_guid,
                container_uuid=uuid.UUID("00000000-1111-2222-3333-444444444444"),
            )
            with self.assertRaises(ValueError):
                nvme_esp_tool.verify_nvme_disk(disk_bad_uuid, layout)

            # Negative 3: corrupted backup GPT CRC32.
            disk_bad_gpt = base / "nvme_bad_gpt.img"
            _build_synthetic_nvme(
                disk_bad_gpt,
                esp_bytes,
                store_guid=store_guid,
                container_uuid=container_uuid,
                corrupt_backup_crc=True,
            )
            with self.assertRaises(ValueError):
                nvme_esp_tool.verify_nvme_disk(disk_bad_gpt, layout)


if __name__ == "__main__":
    unittest.main()
