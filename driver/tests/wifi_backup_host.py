"""Offline test and optional program-only export from the exact internal 26C62 backup.

python -B tests/wifi_backup_host.py /absolute/path/to/kernel-d31.macho [--export NEW_DIR]
Build with GK3_OSK_AGENT=NEW_DIR/gaokun-osk and GK3_WIFI_SERVICES=NEW_DIR (absolute).
macOS stage() still performs strict codesign verification, compression and trust checks.
"""
import argparse
import hashlib
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/_lib"))
import osk
from wifi import services as wifi
from wifi.ath11k import require
from wifi.backup import programs, raw_lz4


def code_directory(code):
    """Check existing SHA-256 page slots and read the CDHash without invoking any image."""
    pos = 32
    for _ in range(struct.unpack_from("<I", code, 16)[0]):
        cmd, size = struct.unpack_from("<II", code, pos)
        if cmd == 0x1d:  # LC_CODE_SIGNATURE
            offset, count = struct.unpack_from("<II", code, pos + 8)
            require(offset + count == len(code), "signature bounds")
            magic, _, slots = struct.unpack_from(">3I", code, offset)
            require(magic == 0xfade0cc0, "unexpected signature")
            for n in range(slots):
                slot, rel = struct.unpack_from(">2I", code, offset + 12 + n * 8)
                if slot != 0:
                    continue
                cd = code[offset + rel:]
                magic, length, _, flags, start, _, _, pages, limit, hs, ht, _, pg = struct.unpack_from(">9I4B", cd)
                require((magic, flags, hs, ht, limit) == (0xfade0c02, 2, 32, 2, offset)
                        and pages == (limit + (1 << pg) - 1) >> pg
                        and start + hs * pages <= length <= len(cd), "unexpected CodeDirectory")
                for j in range(pages):
                    page = code[j << pg:min(limit, (j + 1) << pg)]
                    require(hashlib.sha256(page).digest() == cd[start + j * hs:start + (j + 1) * hs],
                            "code page changed")
                return hashlib.sha256(cd[:length]).digest()[:20], pages
        pos += size
    raise ValueError("no CodeDirectory")


def write_programs(folder, files):
    folder.mkdir(mode=0o700)
    for name, data in files.items():
        with (folder / name).open("xb") as stream:
            stream.write(data)


def test_copy(root, files):
    source, out, work = root / "source", root / "out", root / "work"
    write_programs(source, files)
    out.mkdir()
    work.mkdir()
    os.environ["GK3_OSK_AGENT"] = str(source / osk.EXE)
    os.environ["GK3_WIFI_SERVICES"] = str(source)
    osk.prepare_agent(out)
    (out / osk.PLIST).write_bytes((osk.SOURCE / osk.PLIST).read_bytes())
    wifi.reuse_services(out, work)
    require((out / osk.EXE).read_bytes() == files[osk.EXE] and
            all((work / n).read_bytes() == files[n] for n in wifi.REUSE_SERVICES),
            "staged executable bytes differ")
    require(all(hashlib.sha256(files[n]).hexdigest() != pin for n, pin in wifi.SERVICE_SHA256.items()),
            "unexpected match to #15211")
    hashes = []
    for name, code in files.items():
        cd, pages = code_directory(code)
        print(name, len(code), hashlib.sha256(code).hexdigest(), osk.image_uuid(code), cd.hex(), pages)
        if name != osk.EXE:
            hashes.append(cd)
    hashes.sort()
    ident = uuid.uuid5(uuid.NAMESPACE_URL, "org.unixnu.owner:" + b"".join(hashes).hex())
    module = struct.pack("<I16sI", 2, ident.bytes, 2) + b"".join(h + bytes([2, 0, 0, 0]) for h in hashes)
    require(hashlib.sha256(module).hexdigest() == wifi.REUSE_TRUST, "wrong trust module")
    print("Wi-Fi module", ident, wifi.REUSE_TRUST)
    for key, value, reason in (("GK3_PIN_SERVICES", "1", "conflicting"),
                               ("GK3_WIFI_SERVICES", "relative", "invalid Wi-Fi reuse directory"),
                               ("GK3_WIFI_SERVICES", str(out), "invalid Wi-Fi reuse path")):
        old = os.environ.get(key)
        os.environ[key] = value
        try:
            wifi.reuse_services(out, work)
        except SystemExit as exc:
            require(reason in str(exc), f"wrong rejection: {exc}")
        else:
            raise AssertionError(f"unexpected success for {key}={value}")
        finally:
            if old is None:
                os.environ.pop(key)
            else:
                os.environ[key] = old
    # A rejected second program must not leave a partially refreshed pair.
    for n in wifi.REUSE_SERVICES:
        (work / n).unlink()
    (source / wifi.ABSENT).write_bytes(b"?" * len(files[wifi.ABSENT]))
    try:
        wifi.reuse_services(out, work)
    except SystemExit as exc:
        require("unknown 26C62 Wi-Fi executable" in str(exc), "unexpected rejection")
    else:
        raise AssertionError("wrong absentd accepted")
    require(not list(work.iterdir()), "partially published service pair")
    (source / wifi.ABSENT).write_bytes(files[wifi.ABSENT])
    wifi.reuse_services(out, work)
    require(all((work / n).read_bytes() == files[n] for n in wifi.REUSE_SERVICES),
            "recovery changed the programs")
    for block in (b"\xf0", b"\x00\x01", b"\x00\x00\x00", b"\x01"):
        try:
            raw_lz4(block, 4)
        except SystemExit:
            pass
        else:
            raise AssertionError("invalid LZ4 accepted")
    print("PASS byte equality, service identity, malformed blocks and clean retry after failure")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kernel", type=Path)
    parser.add_argument("--export", type=Path, help="write only the three original programs to a new directory")
    args = parser.parse_args()
    files = programs(args.kernel)
    with TemporaryDirectory() as tmp:
        test_copy(Path(tmp).resolve(), files)
    if args.export is not None:
        write_programs(args.export, files)
