#!/usr/bin/env python3
"""Transfer only authenticated compact inputs and the selected build results.

The random per-build key is provided through an Actions secret for the two
transfer steps alone. Never pass it on a command line or save it in a checkout.
"""
import argparse
import base64
import hashlib
import io
import os
from pathlib import Path
import re
import zipfile

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

INPUTS = ("gaokun-osk", "unixnu-absentd", "unixnu-wpa_supplicant", "Installed.vroot", "layout.json")
REFS = ("GK3USB.CFG", "SHA256SUMS")
RETURNS = {
    "kernel": ("candidate.zip", "candidate-bt.zip"),
    "audio": ("audio-hal.zip", "audio-hal.sha256"),
    "checks": (),
    "tools": ("tools.zip", "tools.sha256"),
}
PRODUCTS = tuple(name for group in RETURNS.values() for name in group)
MAGIC = b"GK3-R2-01"
LIMIT = 512 << 20


def checked_id(value):
    if not re.fullmatch("[0-9a-f]{40}", value):
        raise ValueError("expected full source revision")
    return value


def context(kind, revision):
    if kind != "inputs" and kind not in RETURNS:
        raise ValueError("unexpected build group")
    return MAGIC + b"/" + kind.encode("ascii") + b"/" + checked_id(revision).encode("ascii")


def encode(data, key, kind, revision):
    if len(key) != 32 or not 0 < len(data) <= LIMIT:
        raise ValueError("unexpected transfer size")
    nonce = os.urandom(12)
    return MAGIC + nonce + AESGCM(key).encrypt(nonce, data, context(kind, revision))


def decode(data, key, kind, revision):
    if not data.startswith(MAGIC) or len(data) > LIMIT + 64 or len(key) != 32:
        raise ValueError("unexpected transfer envelope")
    start = len(MAGIC)
    return AESGCM(key).decrypt(data[start:start+12], data[start+12:], context(kind, revision))


def bundle(files):
    stream = io.BytesIO()
    with zipfile.ZipFile(stream, "x", zipfile.ZIP_STORED, allowZip64=False) as z:
        for name, data in sorted(files.items()):
            z.writestr(name, data)
    return stream.getvalue()


def unpack(data, allowed, required):
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        names = set(z.namelist())
        if (not set(required) <= names <= set(allowed) or len(names) != len(z.infolist())
                or any(i.compress_type != zipfile.ZIP_STORED for i in z.infolist())
                or sum(i.file_size for i in z.infolist()) > LIMIT):
            raise ValueError("unexpected transfer members")
        return {name: z.read(name) for name in names}


def seed(folder, key, revision):
    import cloud_inputs
    files = cloud_inputs.verified(folder)
    cloud_inputs.stage.reference()
    for name in REFS:
        files[name] = (cloud_inputs.stage.REFERENCE / name).read_bytes()
    if set(files) != set(INPUTS + REFS):
        raise ValueError("unexpected inputs")
    return encode(bundle(files), key, "inputs", revision)


def install(source, folder, key, revision):
    import cloud_inputs
    if source.stat().st_size > 12 << 20:
        raise ValueError("oversized transfer")
    data = decode(source.read_bytes(), key, "inputs", revision)
    files = unpack(data, INPUTS + REFS, INPUTS + REFS)
    ref = cloud_inputs.stage.REFERENCE
    ref.mkdir(mode=0o700)
    folder.mkdir(mode=0o700)
    for name, body in files.items():
        with ((ref if name in REFS else folder) / name).open("xb") as f:
            f.write(body)
    cloud_inputs.verified(folder)
    print("Verified five compact inputs and the reference manifest.")


def save(folder, log, out, key, revision, kind):
    names = RETURNS[kind]
    files = {}
    for name in names:
        p = folder / name
        if p.exists():
            if p.is_symlink() or not p.is_file() or not 0 < p.stat().st_size <= LIMIT:
                raise ValueError("unexpected product")
            files[name] = p.read_bytes()
    # Logs can contain per-installation paths. Keep them in the sealed return only.
    with log.open("rb") as f:
        f.seek(max(log.stat().st_size - (12 << 20), 0))
        files["build.log"] = f.read()
    files["revision"] = (revision + "\n").encode("ascii")
    payload = encode(bundle(files), key, kind, revision)
    with out.open("xb") as f:
        f.write(payload)
    print("Sealed", kind, "return", len(payload), hashlib.sha256(payload).hexdigest())


def main():
    os.umask(0o077)
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind", choices=("inputs", *RETURNS))
    p.add_argument("revision", type=checked_id)
    p.add_argument("file", type=Path)
    p.add_argument("directory", type=Path)
    p.add_argument("--log", type=Path)
    args = p.parse_args()
    key = base64.b64decode(os.environ.pop("GK3_TRANSFER_KEY"), validate=True)
    if args.kind == "inputs":
        install(args.file, args.directory, key, args.revision)
    else:
        save(args.directory, args.log, args.file, key, args.revision, args.kind)


if __name__ == "__main__":
    main()
