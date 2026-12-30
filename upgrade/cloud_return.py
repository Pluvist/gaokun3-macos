#!/usr/bin/env python3
"""Return an exported 26C62 candidate to the pinned local option 5 upgrader.

Use a trusted private build and obtain --revision independently. The manifest
checks integrity and build identity, it is not a signature from the builder.
"""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import tempfile
import zipfile

if __package__:
    from . import prepare_build, stage
else:
    import prepare_build
    import stage


ENTRY = stage.DIR + stage.OLD
DESKTOP = "Desktop.trustcache"
PACKAGE = "package/sha256.json"
MIB = 1 << 20
LIMITS = {ENTRY: 256 * MIB, ENTRY + ".adt": 16 * MIB, ENTRY + ".vroot": 128 * MIB,
          ENTRY + ".gpuaddon": 64 * MIB, ENTRY + ".trustcache": 16 * MIB,
          DESKTOP: 16 * MIB, PACKAGE: 4096, "candidate": 65, "manifest.json": 4096}
MODE = 0o100600 << 16
require = stage.require


def revision_pin(revision):
    require(re.fullmatch("[0-9a-fA-F]{40}", revision), "expected full upstream revision")
    return revision.lower()


def check_source(source, revision):
    git = ["git", "--no-optional-locks", "-C", str(source)]
    head = subprocess.check_output([*git, "rev-parse", "--show-prefix", "HEAD"], text=True)
    require(head.splitlines() == ["", revision], "wrong upstream checkout or revision")
    require(not subprocess.check_output([*git, "status", "--porcelain", "--untracked-files=normal"]),
            "use a clean upstream checkout")


@contextmanager
def workspace(out, *inputs):
    require(not out.exists() and not out.is_symlink(), "use a fresh output path")
    out = out.resolve()
    require(all(not out.is_relative_to(root) for root in inputs), "output must be outside inputs")
    created = []
    try:
        for parent in reversed(out.parents):
            if not parent.exists():
                parent.mkdir()
                created.append(parent)
        with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
            yield Path(tmp), out
    except BaseException:
        for parent in reversed(created):
            try:
                parent.rmdir()  # Only remove empty directories we created.
            except OSError:
                break
        raise


def firmware(esp):
    pins = {k: v for k, v in stage.reference()[1].items() if k.startswith("WIFI_FW/")}
    for name, expected in pins.items():
        path = esp / name
        require(path.resolve() == path and stage.digest(path) == expected, "wrong firmware " + name)
    return pins


def manifest(revision, pins, hashes):
    return json.dumps(dict(revision=revision, firmware=pins, sha256=hashes),
                      sort_keys=True, separators=(",", ":")).encode("ascii")


def check_package(data, hashes):
    # The package menu and pre-expansion ADT can differ from the ESP export.
    allowed = {ENTRY + ext for ext in stage.SIDE} | {"EFI/UniXNU/unixnu.toml"}
    pairs = json.loads(data, object_pairs_hook=list)
    require(isinstance(pairs, list) and pairs and all(isinstance(p, tuple) and p[0] in allowed
            and isinstance(p[1], str) and re.fullmatch("[a-f0-9]{64}", p[1]) for p in pairs)
            and len(dict(pairs)) == len(pairs), "invalid native package")
    key = ENTRY + ".vroot"
    require(dict(pairs).get(key, hashes[key]) == hashes[key], "native volume root mismatch")


def pack(source, esp, out, revision, *, development_bt=False):
    revision = revision_pin(revision)
    source, esp = source.resolve(strict=True), esp.resolve(strict=True)
    native = source / ".build/native"
    pins = firmware(esp)
    require((esp / ENTRY).resolve() == esp / ENTRY, "redirected export")
    stage.payload.verify(esp / ENTRY)
    stage.verify_host(esp / ENTRY)
    hashes = {}
    with workspace(out, source, esp) as (root, out):
        archive = root / "candidate.zip"
        with zipfile.ZipFile(archive, "x", allowZip64=False) as z:
            def add(name, path):
                require(path.resolve() == path and path.is_file()
                        and 0 < path.stat().st_size <= LIMITS[name], "invalid input " + name)
                with path.open("rb") as f:
                    data = f.read(LIMITS[name] + 1)
                require(0 < len(data) <= LIMITS[name], "invalid size " + name)
                if name == PACKAGE:
                    check_package(data, hashes)
                hashes[name] = stage.sha(data)
                write_member(z, name, data)

            for ext in stage.SIDE:
                add(ENTRY + ext, esp / (ENTRY + ext))
            build = hashes[ENTRY]
            baseline = stage.reference()[1]
            require(build != baseline[ENTRY], "refusing to relabel the original kernel as tuned")
            require(hashes[ENTRY + ".vroot"] == baseline[ENTRY + ".vroot"], "volume root policy changed")
            add(DESKTOP, native / build / DESKTOP)
            add(PACKAGE, native / "packages" / build / "sha256.json")
            marker = "candidate-bt" if development_bt else "candidate"
            if development_bt:
                # Keep the lab image out of the daily updater. Its manifest and
                # member names deliberately fail the normal unpack() contract.
                require(stage.payload._read(native / "candidate", 1) != (build + "\n").encode(),
                        "Bluetooth development build aliases the daily slot")
            add("candidate", native / marker)
            stage.verify_desktop(native, stage.OLD, hashes, marker_name=marker)
            require(hashes["candidate"] == stage.sha((build + "\n").encode())
                    and hashes[DESKTOP] == stage.digest(native / build / DESKTOP)
                    and hashes[PACKAGE] == stage.digest(native / "packages" / build / "sha256.json"),
                    "native build changed while packing")
            if development_bt:
                write_member(z, "development-bt-only", (build + "\n").encode())
            write_member(z, "manifest.json", manifest(revision, pins, hashes))
        os.link(archive, out)


def write_member(z, name, data):
    info = zipfile.ZipInfo(name)
    info.create_system, info.external_attr = 3, MODE
    z.writestr(info, data, compress_type=zipfile.ZIP_STORED)


def unpack(archive, root, revision, pins):
    # Bound the central directory before ZipFile allocates entries. Our writer
    # emits a single disk, fixed ASCII names, no ZIP64, comments or extra data.
    require(archive.is_file() and not archive.is_symlink(), "invalid archive path")
    hashes = {}
    with archive.open("rb") as f:
        size = f.seek(0, os.SEEK_END)
        require(42 <= size <= sum(LIMITS.values()) + 4096, "invalid archive size")
        f.seek(-42, os.SEEK_END)
        tail = f.read()
        count = len(LIMITS)
        directory = sum(46 + len(name) for name in LIMITS)
        offset = size - 22 - directory
        require(offset > 0 and tail[:4] != b"PK\x06\x07" and
                tail[20:] == struct.pack("<4s4H2IH", b"PK\x05\x06", 0, 0, count, count,
                                         directory, offset, 0), "invalid ZIP directory")
        with zipfile.ZipFile(f) as z:
            require([i.orig_filename for i in z.infolist()] == list(LIMITS), "unexpected ZIP members")
            pos = 0
            for name, info in zip(LIMITS, z.infolist()):
                require(info.header_offset == pos and info.compress_type == zipfile.ZIP_STORED
                        and info.external_attr == MODE and not (info.flag_bits or info.extra or info.comment)
                        and 0 < info.file_size == info.compress_size <= LIMITS[name], "invalid member " + name)
                f.seek(pos)
                header = info.FileHeader()
                require(f.read(len(header)) == header, "wrong local ZIP header")
                pos += len(header) + info.file_size
                if name == "manifest.json":
                    require(z.read(info) == manifest(revision, pins, hashes), "manifest or revision mismatch")
                    continue
                path = root / name  # name comes only from LIMITS
                path.parent.mkdir(exist_ok=True, parents=True)
                with z.open(info) as src, path.open("xb") as dst:
                    shutil.copyfileobj(src, dst, MIB)
                hashes[name] = stage.digest(path)
            require(pos == offset, "unexpected ZIP data")
    check_package((root / PACKAGE).read_bytes(), hashes)
    return hashes[ENTRY]


def local_stage(source, backup, archive, out, revision, *, previous=None, previous_sha256=None):
    revision = revision_pin(revision)
    source, backup = source.resolve(strict=True), backup.resolve(strict=True)
    check_source(source, revision)
    pins = firmware(backup / "ESP")
    with workspace(out, source, backup) as (root, out):
        esp = root / "ESP"
        build = unpack(archive, esp, revision, pins)
        tree = prepare_build.copy_tree(source, backup, root / "copy") / "g"
        native = tree / ".build/native"
        slot = native / build
        slot.mkdir(parents=True)
        (native / "packages").mkdir()
        (esp / "package").rename(native / "packages" / build)
        (esp / "candidate").rename(native / "candidate")
        (esp / DESKTOP).rename(slot / DESKTOP)
        for suffix, name in (("", "kernel.macho"), (".gpuaddon", "Desktop.gpuaddon"),
                             (".trustcache", "Wifi.trustcache")):
            shutil.copyfile(esp / (ENTRY + suffix), slot / name)
        for name in pins:
            (esp / name).parent.mkdir(exist_ok=True)
            shutil.copyfile(backup / "ESP" / name, esp / name)
        return stage.stage(backup, tree, out, esp, previous=previous, previous_sha256=previous_sha256)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    actions = ap.add_subparsers(dest="action", required=True)
    for action, paths in (("pack", ("esp",)), ("stage", ("backup", "archive"))):
        parser = actions.add_parser(action)
        for name in ("source", "out", *paths):
            parser.add_argument("--" + name, required=True, type=Path)
        parser.add_argument("--revision", required=True, help="independently pinned full upstream commit (40 hex)")
        if action == "pack":
            parser.add_argument("--development-bt", action="store_true")
        if action == "stage":
            parser.add_argument("--previous", type=Path, help="previous validated Delta/tuned directory")
            parser.add_argument("--previous-sha256", help="independent SHA-256 of the previous tuned/SHA256SUMS")
    args = vars(ap.parse_args())
    action = args.pop("action")
    try:
        (pack if action == "pack" else local_stage)(**args)
    except (OSError, ValueError, zipfile.BadZipFile, subprocess.CalledProcessError) as exc:
        ap.error(str(exc))
    print("Validated", args["out"])


if __name__ == "__main__":
    main()
