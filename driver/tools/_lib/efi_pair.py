# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Bound the BIOS 9.01 runtime driver to its reviewed loader build."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import struct
import tomllib

from paths import SOURCES_LOCK

# Unique 8.3 filename so the loader's fallback filesystem scan cannot
# mistake the internal daily menu for a removable trial configuration.
USB_MENU = "GK3USB.CFG"


def usb_loader(data: bytes) -> bool:
    return ("\\EFI\\UniXNU\\" + USB_MENU + "\0").encode("utf-16le") in data


NAMES = ("UniXNU.efi", "DarwinBoot.efi", "Gaokun3SlBounce.efi")
RECEIPT = "efi-pair.json"
DRIVER_TAG = "GAOKUN3-SLBOUNCE:".encode("utf-16le")


def pins():
    lock = tomllib.loads(SOURCES_LOCK.read_text())
    return {"UniXNU/UniXNU": lock["upstream"]["UniXNU/UniXNU"], **lock["efi"]}


def subsystem(image: bytes) -> int:
    if len(image) < 64 or image[:2] != b"MZ":
        return 0
    nt = struct.unpack_from("<I", image, 60)[0]
    if (nt < 64 or nt + 94 > len(image) or image[nt:nt+6] != b"PE\0\0\x64\xaa"
            or image[nt+24:nt+26] != b"\x0b\x02"):
        return 0
    return struct.unpack_from("<H", image, nt + 92)[0]


def receipt(images):
    if tuple(map(subsystem, images)) != (10, 11, 12) or DRIVER_TAG not in images[2]:
        raise ValueError("expected the ARM64 UniXNU app, DarwinBoot driver and Gaokun3 runtime driver")
    return {
        "sources": {k: v["commit"] for k, v in pins().items()},
        "sha256": {name: hashlib.sha256(data).hexdigest() for name, data in zip(NAMES, images)},
    }


def read_set(paths: tuple[Path, Path, Path], *, paired: bool):
    """Validate the actual bytes to be written. The receipt detects mix-ups, not signatures."""
    images = tuple(path.read_bytes() for path in paths)
    if not all(images):
        raise ValueError("empty EFI input")
    driver = images[2]
    # Explicit legacy boot-service pairs remain usable. The runtime driver
    # needs an EL2-aware DarwinBoot even when individual paths were supplied.
    if paired or subsystem(driver) == 12 or (DRIVER_TAG in driver and "[DB2]".encode("utf-16le") in driver):
        path = paths[1].with_name(RECEIPT)
        if not path.is_file() or json.loads(path.read_text()) != receipt(images):
            raise ValueError("EFI files do not match the pinned EL2 handoff. Run make efi-pair and use --efi-dir .build/efi/pair")
    return images
