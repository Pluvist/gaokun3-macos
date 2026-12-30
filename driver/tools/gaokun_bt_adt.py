#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build a private WCN6855 ADT for a separate D39 development slot."""
import argparse
import hashlib
import os
from pathlib import Path
import struct
import tempfile

PATCH = "77d8979da5c613c85550549dcef8fb8ec6fe2e5576942855ea03179a11597c1f"
NVM = "75229ef38873a51f711c2a38f3d6adcb80e8105e8e1d5e8570aea94b33441fe0"
UART = "4d15f357b41dc8306d0404dd1a068c668549f1b83d3294934ab2ffb4090779c1"
PATCH_SIZE, NVM_SIZE = 152784, 6450


def check(name, data, size, expected):
    if not isinstance(data, bytes) or len(data) != size or hashlib.sha256(data).hexdigest() != expected:
        raise ValueError(f"incompatible WCN6855 input {name}")


def firmware(directory):
    def checked(name, size, expected):
        with (directory / name).open("rb") as source:
            data = source.read(size + 1)
        check(name, data, size, expected)
        return data

    patch = checked("wcnhpbtfw21.tlv", PATCH_SIZE, PATCH)
    config = bytearray(checked("wcnhpnv21g.bin", NVM_SIZE, NVM))
    # Only for the above board file. Stage the initial 115200 UART profile.
    # The driver rewrites tag 17's baud field on the wire after FC48.
    config[148] = config[289] = 0
    if hashlib.sha256(config).hexdigest() != UART:
        raise ValueError("unexpected UART profile")
    return {"gk-bt-patch": patch, "gk-bt-config": bytes(config)}


def insert(tree, values):
    """Splice properties before /chosen's children, retaining original padding and flags."""
    # Match BtTrialInputs::prepare even for direct callers. The pins cover
    # the complete TLV headers, tag lengths and staged UART profile.
    values = values.copy()
    if values.keys() != {"gk-bt-patch", "gk-bt-config"}:
        raise ValueError("expected a complete Bluetooth property pair")
    check("gk-bt-patch", values["gk-bt-patch"], PATCH_SIZE, PATCH)
    check("gk-bt-config", values["gk-bt-config"], NVM_SIZE, UART)
    chosen = []
    nodes = set()

    def visit(start, path):
        if len(path) > 24 or start + 8 > len(tree):
            raise ValueError("invalid ADT node")
        count, children = struct.unpack_from("<II", tree, start)
        off = start + 8
        attrs = {}
        for _ in range(count):
            if off + 36 > len(tree):
                raise ValueError("truncated ADT property")
            raw, size = struct.unpack_from("<32sI", tree, off)
            size &= 0x7fffffff
            off += 36
            key = raw.rstrip(b"\0").decode("ascii")
            if not key or "\0" in key or key in attrs or size > len(tree) - off:
                raise ValueError("invalid, duplicate or truncated ADT property")
            attrs[key] = tree[off:off + size]
            off += (size + 3) & ~3
        name = attrs.get("name", b"").rstrip(b"\0").decode()
        if not name or "\0" in name or "/" in name:
            raise ValueError("invalid ADT node name")
        path += (name,)
        if path in nodes:
            raise ValueError("duplicate ADT node")
        nodes.add(path)
        if path == ("device-tree", "chosen"):
            if values.keys() & attrs.keys():
                raise ValueError("Bluetooth properties already present")
            chosen.append((start, count, off))
        for _ in range(children):
            off = visit(off, path)
        return off

    if visit(0, ()) != len(tree) or len(chosen) != 1:
        raise ValueError("expected a single /chosen in a complete ADT")
    start, count, end = chosen[0]
    extra = b"".join(struct.pack("<32sI", key.encode(), len(data)) + data +
                     bytes(-len(data) % 4) for key, data in values.items())
    return tree[:start] + struct.pack("<I", count + len(values)) + tree[start + 4:end] + extra + tree[end:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("adt", type=Path)
    parser.add_argument("firmware", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = insert(args.adt.read_bytes(), firmware(args.firmware))
    # Publish only a complete file. rename is exclusive on Windows, while
    # POSIX rename could replace an existing development slot.
    with tempfile.TemporaryDirectory(dir=args.output.parent) as tmp:
        staged = Path(tmp) / "adt"
        with os.fdopen(os.open(staged, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as stream:
            if stream.write(result) != len(result):
                raise OSError("short ADT write")
        if os.name == "nt":
            os.rename(staged, args.output)
        else:
            os.link(staged, args.output)


if __name__ == "__main__":
    main()
