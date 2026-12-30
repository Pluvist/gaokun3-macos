#!/usr/bin/env python3
"""Prepare the existing 256 GiB Gaokun3 installation for tools/build_kernel.py.

Run on macOS with Python 3.11+, git and cryptography after make fetch in a
trusted gaokun3/macos checkout. First verify the original backup's SHA-256
and place the unmounted, unpacked file at .build/26C62/Shared.raw. Supply the
matching original layout.json and Apple's complete 26C62 restore IPSW.

The upstream unpacker needs compression_tool, aea, HTTPS access to Apple's
FCS service and room for temporary images (allow 40 GiB beyond the inputs).
No account setup, image creation, attachment or kernel build is performed.
Use an exclusive local workspace. A complete verified cache can be reused.
Move a partial cache aside yourself before retrying. Leave GK3_APFS_LAYOUT
unset for the subsequent build, which also reads the default layout path.
"""

from __future__ import annotations

import argparse
from contextlib import chdir
import hashlib
import json
import mmap
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import tomllib


BUILD = "26C62"
STORE_BYTES = 256 << 30
# The GPT partition ID is outside the raw APFS image. Match internal256.yml.
STORE_GUID = "E5044D57-D7B8-4188-98B6-53963C2DA4EF"
ROLES = (("os", "os"), ("systemos", "systemos"), ("app", "appos"))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def regular(path):
    require(not path.is_symlink() and path.is_file(), f"expected a regular non-link file: {path}")
    return path


def read_metadata(path):
    # Catch a misdirected --layout before trying to read a raw image into RAM.
    with regular(path).open("rb") as stream:
        data = stream.read(65537)
    require(len(data) <= 65536, f"oversized metadata: {path.name}")
    return data


def unique_fields(items):
    fields = dict(items)
    require(len(fields) == len(items), "duplicate JSON field")
    return fields


def check_paths(store, cache, target):
    for path in (store.parent, store, cache.parent.parent, cache.parent, cache, target):
        require(not path.is_symlink() and (path == target or not path.exists() or path.is_dir()),
                f"unsafe build path: {path}")
        # On case-sensitive APFS avoid silently creating a second output tree
        # beside an existing one that would alias it on a typical Mac.
        if not path.exists() and path.parent.is_dir():
            require(not any(p.name.casefold() == path.name.casefold() for p in path.parent.iterdir()),
                    f"case conflict with {path}")


def file_version(path):
    st = regular(path).stat()
    return st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns


def load_upstream(source, layout):
    # release_apfs reads the layout at import time. Keep this CLI process on
    # the supplied layout until the byte-for-byte copy can be published.
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(source / "tools"), str(source / "tools/_lib")]
    import make_shared_apfs as maker
    import shared_apfs as shared
    previous = os.environ.get("GK3_APFS_LAYOUT")
    os.environ["GK3_APFS_LAYOUT"] = str(layout)
    try:
        import release_apfs as release
    finally:
        if previous is None:
            os.environ.pop("GK3_APFS_LAYOUT", None)
        else:
            os.environ["GK3_APFS_LAYOUT"] = previous

    require(maker.ROOT == release.R == shared.R == source, "unexpected source checkout")
    pins = tomllib.loads((source / "pins/sources.lock.toml").read_text(encoding="utf-8"))
    require(release.REV == pins["upstream"]["breezeczz/UniXNU-caihong"]["commit"]
            and shared.PIN == pins["upstream"]["yzddmr6/onepluspad-2pro-macos"]["commit"],
            "release source pins disagree")
    regular(release.U / "scripts/unixnu/ipsw.py")
    regular(release.U / "profiles/os/macos-27.3-26C5035r/profile.toml")
    require(release.read("git", "-C", release.U, "rev-parse", "HEAD")
            == pins["kernel_src"]["UniXNU/UniXNU"]["commit"], "run make fetch for pinned UniXNU")
    # grow-data-store imports this fourth OnePlus file in addition to the
    # three scripts whose git objects shared.reader() checks itself.
    packed = "image/packed_ramdisk.py"
    require(shared.read("git", "-C", shared.REF, "hash-object", regular(shared.REF / packed))
            == shared.read("git", "-C", shared.REF, "rev-parse", shared.PIN + ":" + packed),
            "unexpected OnePlus packed_ramdisk.py")
    return maker, release, shared


def inspect_store(raw, layout, shared):
    # Same read-only path used by make_shared_apfs before it publishes an image.
    lib = shared.reader()
    with raw.open("rb") as stream, mmap.mmap(stream.fileno(), 0, access=mmap.ACCESS_READ) as blob:
        image = lib.Image.__new__(lib.Image)
        image.map = blob
        shared.inventory(image, lib, layout)


def check_cache(cache, maker, release, volumes, root):
    def check_digest(path, expected):
        require(maker.sha256_file(regular(path)) == expected, f"SHA-256 mismatch: {path.name}")

    def receipt_for(path):
        receipt = path.with_name(path.name + ".json")
        verified.append(receipt)
        return json.loads(read_metadata(receipt), object_pairs_hook=unique_fields)

    verified = [cache / "kernelcache.decompressed"]
    check_digest(verified[0], release.KC)
    # rebuild.configure triggers another IPSW fetch unless it sees exactly three.
    receipts = {name + ".trustcache.json" for name in release.TRUST}
    require({p.name for p in cache.glob("*.trustcache.json")} == receipts,
            "expected the three 26C62 trustcache receipts")
    for role, key in ROLES:
        spec = volumes[key]
        name = spec["member"]
        dmg = regular(cache / name.removesuffix(".aea"))
        require(dmg.stat().st_size == spec["plaintext_bytes"], f"wrong size: {dmg.name}")
        digest = root[role + "_image_sha256"]
        check_digest(dmg, digest)
        # UniXNU checks both receipts before reusing an extracted Apple image.
        plain = receipt_for(dmg)
        require(Path(plain["member"]).name == name and plain["size"] == spec["plaintext_bytes"]
                and plain["sha256"] == digest, f"bad receipt: {dmg.name}")
        if name.endswith(".aea"):
            origin = receipt_for(cache / name)
            require(origin["member"] == plain["member"] and origin["sha256"] == plain["aea_sha256"],
                    f"bad receipt: {name}")
        tc = regular(cache / (name + ".trustcache"))
        require(0 < tc.stat().st_size <= 16 << 20, f"unexpected trustcache size: {name}")
        payload = maker.parse_im4p_payload(tc.read_bytes())
        require(hashlib.sha256(payload).hexdigest() == release.TRUST[name],
                f"trustcache payload mismatch: {name}")
        record = receipt_for(tc)
        require(record["component"] == tc.name and Path(record["member"]).name == tc.name
                and record["size"] == tc.stat().st_size
                and record["sha256"] == maker.sha256_file(tc), f"bad receipt: {tc.name}")
        verified.extend((dmg, tc))
    return verified


def publish(pairs):
    # Create only missing names, including under concurrent/case-folded collisions.
    # All files have already been checked in a private directory on the same FS.
    created = []
    try:
        for src, dst in pairs:
            os.link(regular(src), dst)
            created.append((src, dst))
    except BaseException:
        for src, dst in reversed(created):
            if dst.exists() and dst.samefile(src):
                dst.unlink()
        raise


def prepare(source, layout, ipsw, *, policy=False):
    source = source.expanduser().resolve(strict=True)
    layout = regular(layout.expanduser().absolute())
    ipsw = regular(ipsw.expanduser().absolute())
    build = source / ".build"
    store = build / BUILD
    target = store / "layout.json"
    cache = build / "gaokun3/ipsw" / BUILD
    check_paths(store, cache, target)
    raw = store / "Shared.raw"
    primary = regular(store / "Installed.vroot") if policy else regular(raw)
    if not policy:
        require(raw.stat().st_size == STORE_BYTES, "expected the original 256 GiB Shared.raw")
    originals = {path: file_version(path) for path in (primary, layout, ipsw)}
    require(os.getenv("GK3_OS", BUILD) == BUILD, "expected GK3_OS=26C62")
    if "GK3_APFS_LAYOUT" in os.environ:
        require(regular(Path(os.environ["GK3_APFS_LAYOUT"])).samefile(layout),
                "conflicting GK3_APFS_LAYOUT")
    data = read_metadata(layout)
    config = json.loads(data, object_pairs_hook=unique_fields)
    require(isinstance(config, dict) and type(config.get("bytes")) is int, "invalid layout")
    existing_layout = target.exists()

    def confirm_inputs():
        # Recheck after long reads, including the no-write cache reuse path.
        check_paths(store, cache, target)
        if policy:
            require(not raw.exists() and not raw.is_symlink(), "conflicting raw store")
        for path, version in originals.items():
            require(file_version(path) == version, f"input changed during preparation: {path}")
        if existing_layout:
            require(read_metadata(target) == data, "existing layout.json differs")
        elif target.exists():
            raise FileExistsError("layout.json appeared during preparation")

    confirm_inputs()

    # Match build_kernel.py's working directory for relative GK3_UPSTREAM_DIR.
    with chdir(source):
        maker, release, shared = load_upstream(source, layout)
    maker.validate_layout_dict(config, expected_bytes=STORE_BYTES, expected_store_guid=STORE_GUID)
    require(release.ACTIVE and release.LAYOUT == config and release.ROOT == store
            and release.IPSW == cache, "release layout or paths disagree")
    locks = tomllib.loads((source / "pins/apple.lock.toml").read_text(encoding="utf-8"))
    archive = locks["ipsw"]
    board = tomllib.loads(release.source("board.toml"))
    volumes = locks["volumes"]
    require(archive["build"] == board["ipsw"]["build"] == release.BUILD == BUILD
            and archive["url"] == board["ipsw"]["url"]
            and locks["kernelcache"]["uncompressed_sha256"]
            == release.KC == board["kernel"]["prelink"]["kernelcache_sha256"]
            and maker.TRUST_PINS == release.TRUST
            and [volumes[k]["member"] for _, k in ROLES] == list(release.TRUST),
            "26C62 source pins disagree")
    require(ipsw.stat().st_size == archive["bytes"]
            and maker.sha256_file(ipsw) == archive["sha256"], "IPSW size or SHA-256 mismatch")
    confirm_inputs()
    if policy:
        shared.installed_records(primary, layout, config)
    else:
        inspect_store(raw, config, shared)

    reuse = cache.is_dir() and any(cache.iterdir())
    if reuse:
        check_cache(cache, maker, release, volumes, board["root"])
        if existing_layout:
            confirm_inputs()
            return
    else:
        for tool in ("/usr/bin/compression_tool", "/usr/bin/aea"):
            require(os.access(tool, os.X_OK), f"missing {tool}")
        maker.load_cryptography_primitives()

    with tempfile.TemporaryDirectory(prefix=".reuse-", dir=build) as tmp:
        stage = Path(tmp)
        pairs = []
        if not reuse:
            extracted = stage / "cache"
            # Use only the upstream IPSW operation, with no local FCS key cache.
            maker.unpack_ipsw_26c62(ipsw, extracted, None)
            verified = check_cache(extracted, maker, release, volumes, board["root"])
            pairs.extend((p, cache / p.name) for p in verified)
        confirm_inputs()
        if not existing_layout:
            copy = stage / "layout.json"
            copy.write_bytes(data)
            pairs.append((copy, target))
        if not reuse:
            require(not cache.exists() or not any(cache.iterdir()), "cache changed during extraction")
            cache.mkdir(parents=True, exist_ok=True)
        publish(pairs)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("source", "layout", "ipsw"):
        ap.add_argument("--" + name, type=Path, required=True)
    ap.add_argument("--installed-policy", action="store_true",
                    help="use only the pinned 26C62 Installed.vroot for this existing installation")
    args = ap.parse_args()
    if sys.platform != "darwin":
        ap.error("macOS is required")
    try:
        prepare(args.source, args.layout, args.ipsw, policy=args.installed_policy)
    except subprocess.CalledProcessError as exc:
        # The upstream aea command line contains private material.
        ap.error(f"upstream command failed with exit status {exc.returncode}")
    except (OSError, ImportError, ValueError, RuntimeError, KeyError, IndexError, TypeError) as exc:
        ap.error(str(exc))
    print("Verified 26C62 kernel inputs and original layout with",
          "Installed.vroot" if args.installed_policy else "Shared.raw")


if __name__ == "__main__":
    main()
