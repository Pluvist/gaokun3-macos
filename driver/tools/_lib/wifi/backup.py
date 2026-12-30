"""Read only program resources from the exact, pinned 26C62 internal backup."""
import hashlib
from pathlib import Path
import struct

import osk
from . import services as wifi
from .ath11k import require


KERNEL = "5f5f2d00ee755c7d93036a167046544e17fab3ed0d1535c41e8b98a02f6a827e"


def raw_lz4(block, expected):
    """Decode only the fixed-size, digest-pinned raw service block."""
    i = 0
    result = bytearray()

    def length(n):
        nonlocal i
        if n == 15:
            while True:
                require(i < len(block), "truncated LZ4 length")
                value = block[i]
                i += 1
                n += value
                if value < 255:
                    break
        return n

    while i < len(block):
        tag = block[i]
        i += 1
        literals = length(tag >> 4)
        require(i + literals <= len(block) and len(result) + literals <= expected, "bad literals")
        result.extend(block[i:i + literals])
        i += literals
        if i == len(block):
            break
        require(i + 2 <= len(block), "truncated LZ4 distance")
        distance = struct.unpack_from("<H", block, i)[0]
        i += 2
        size = length(tag & 15) + 4
        require(0 < distance <= len(result) and len(result) + size <= expected, "bad LZ4 match")
        # A match may overlap the end of the decoded buffer.
        for _ in range(size):
            result.append(result[-distance])
    require(len(result) == expected, "short raw service block")
    return bytes(result)


def programs(path: Path):
    require(path.is_file() and not path.is_symlink() and path.stat().st_size == 143638528,
            "unexpected backup path or length")
    k = path.read_bytes()
    require(hashlib.sha256(k).hexdigest() == KERNEL, "unrecognized kernel backup")
    # Offsets apply only to KERNEL. wifiPayload2/3 are public templates,
    # wifiPayload0 and osk0 end at LC_CODE_SIGNATURE, wifiPayload1 is raw LZ4.
    require(wifi.payloads() == {wifi.CONFIG: k[0xee2db8:0xee2dc2], wifi.PLIST: k[0xee2dc2:0xee30a2]},
            "service templates differ from backup")
    require((osk.SOURCE / osk.PLIST).read_bytes() == k[0x1fbb80:0x1fbec0], "keyboard plist drift")
    supplicant = raw_lz4(k[0x58c9bcc:0x593b35b], 763856)
    require(hashlib.sha256(supplicant).digest() == k[0x1fbb60:0x1fbb80], "wifiDigest mismatch")
    files = {wifi.SUPPLICANT: supplicant, wifi.ABSENT: k[0xee30a2:0xef0252],
             osk.EXE: k[0x1fbec0:0x20ec50]}
    require(hashlib.sha256(files[osk.EXE]).hexdigest() == osk.REUSE_SHA256,
            "unexpected 26C62 keyboard")
    for name, (size, identity, digest) in wifi.REUSE_SERVICES.items():
        exe = files[name]
        require(len(exe) == size and hashlib.sha256(exe).hexdigest() == digest
                and osk.image_uuid(exe) == identity, f"wrong 26C62 service {name}")
    return files
