"""Build and verify the pinned speaker and microphone HALs in a fresh Mac source tree.

The build does not install either device or start a recording. Only the two
signed bundles and their receipts go into the private ZIP.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import plistlib
import re
import struct
import subprocess
import sys
import tempfile
import tomllib
import zipfile


def require(value, message):
    if not value:
        raise ValueError(message)


PAIR = (
    ("audio-hal", "GaokunAudio", "org.gaokun3.audio", 2),
    ("mic-hal", "GaokunMic", "org.gaokun3.microphone", 1),
)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def inspect(folder, spec, pins):
    dirname, name, identifier, channels = spec
    bundle = folder / (name + ".driver")
    binary = bundle / "Contents/MacOS" / name
    receipt = folder / "receipt.json"
    expected = (binary, bundle / "Contents/Info.plist", bundle / "Contents/_CodeSignature/CodeResources")
    for path in (receipt, *expected):
        require(path.is_file() and path.resolve() == path.absolute()
                and 0 < path.stat().st_size < (8 << 20), "invalid input " + path.name)
    require({p for p in bundle.rglob("*") if not p.is_dir() or p.is_symlink()} == set(expected),
            "unexpected contents in " + name)
    image = binary.read_bytes()
    require(len(image) >= 32 and struct.unpack_from("<II", image) == (0xFEEDFACF, 0x0100000C)
            and struct.unpack_from("<I", image, 8)[0] & 0xFFFFFF == 2
            and struct.unpack_from("<I", image, 12)[0] == 8, "expected thin arm64e Mach-O bundle")
    meta = plistlib.loads(expected[1].read_bytes())
    require(meta["CFBundleIdentifier"] == identifier and meta["CFBundleExecutable"] == name,
            "wrong HAL identity")
    record = json.loads(receipt.read_bytes())
    want = dict(sha256=sha(image), upstream=pins["audio_hal"]["commit"], bundle_id=identifier,
                channels=channels, rate=48000, installed=False)
    if channels == 1:
        want["helper"] = pins["audio_mic"]["commit"]
    require(record == want and folder.name == sha(image), "wrong audio receipt")
    return [(dirname + "/receipt.json", receipt), *[(p.relative_to(folder).as_posix(), p)
                                                   for p in expected]]


def package(source, target, revision):
    require(re.fullmatch("[0-9a-f]{40}", revision), "invalid source revision")
    pins = tomllib.loads((source / "pins/sources.lock.toml").read_text())
    members = {}
    for spec in PAIR:
        base = source / ".build" / spec[0]
        folders = list(base.iterdir())
        require(len(folders) == 1 and folders[0].is_dir(), "use fresh HAL output directories")
        for name, path in inspect(folders[0], spec, pins):
            require(name not in members, "duplicate member")
            members[name] = path
    require(not target.exists() and not target.is_symlink(), "use a new ZIP path")
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        archive = Path(tmp) / "audio-hal.zip"
        with zipfile.ZipFile(archive, "x", zipfile.ZIP_DEFLATED) as z:
            for name, path in sorted(members.items()):
                info = zipfile.ZipInfo(name)
                info.create_system = 3
                info.external_attr = (0o100755 if "/MacOS/" in name else 0o100644) << 16
                z.writestr(info, path.read_bytes(), compress_type=zipfile.ZIP_DEFLATED)
            z.writestr("source-revision", revision + "\n")
        with zipfile.ZipFile(archive) as z:
            require(z.testzip() is None and len(z.infolist()) == len(members) + 1, "bad zip")
            for name, path in members.items():
                require(z.read(name) == path.read_bytes(), "file changed during packaging")
                if "/MacOS/" in name:
                    require(z.getinfo(name).external_attr >> 16 & 0o111, "non-executable HAL")
        os.link(archive, target)


def build(source, out, rev):
    require(platform.system() == "Darwin" and platform.machine() == "arm64",
            "Apple Silicon macOS and Xcode are required")
    require(not out.exists() and not out.is_symlink() and not out.is_relative_to(source),
            "use a new output outside the source tree")
    require(not (source / ".build").exists() and not (source / ".build").is_symlink(),
            "use freshly materialized sources")
    env = dict(os.environ, GK3_OS="26C62", PYTHONDONTWRITEBYTECODE="1")
    for key in ("GK3_UPSTREAM_DIR", "GK3_APFS_LAYOUT", "PYTHONHOME", "PYTHONPATH"):
        env.pop(key, None)

    def run(*args):
        subprocess.run(args, cwd=source, env=env, check=True)

    run("xcrun", "--sdk", "macosx", "--show-sdk-version")
    # Do not clone the kernel, signing assets, firmware or disk image for this job.
    pins = tomllib.loads((source / "pins/sources.lock.toml").read_text())
    pin = pins["kernel_src"]["grayawa/Gaokun3-UniXNU"]
    require(pin["url"] == "https://github.com/grayawa/Gaokun3-UniXNU.git"
            and re.fullmatch("[0-9a-f]{40}", pin["commit"]), "unexpected R35 source")
    r35 = source / ".build/src/Gaokun3-UniXNU"
    run("git", "init", "--quiet", str(r35))
    run("git", "-C", str(r35), "fetch", "--no-tags", "--depth=1", pin["url"], pin["commit"])
    for flag in ("--audio-hal", "--audio-mic"):
        run(sys.executable, "-B", "tools/fetch.py", flag)
    for spec in PAIR:
        run(sys.executable, "-B", "tools/build_audio_hal.py", *(["--microphone"] if spec[3] == 1 else []))
        bundle, = (source / ".build" / spec[0]).glob("*/" + spec[1] + ".driver")
        run("codesign", "--verify", "--strict", str(bundle))
    out.mkdir()
    archive = out / "audio-hal.zip"
    package(source, archive, rev)
    (out / "audio-hal.sha256").write_bytes((sha(archive.read_bytes()) + "  audio-hal.zip\n").encode())


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--source", required=True, type=Path)
    cli.add_argument("--out", required=True, type=Path)
    cli.add_argument("--revision", required=True)
    args = cli.parse_args()
    build(args.source.resolve(strict=True), args.out.absolute(), args.revision)
