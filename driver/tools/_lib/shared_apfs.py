"""Read a finished, unmounted 26C62 image. Bind the immutable volumes' allocated runs.

Reuse the OnePlus offline APFS reader. The two sealed Apple cryptexes have
additional physical file extent trees and no-header virtual nodes. Never edit
these trees or hash free space, Data blocks, or mutable container checkpoints.
"""

import hashlib
import importlib.util
import json
import mmap
import os
import struct
import sys
import uuid

from d30 import digest, require
from stack import R, U, read

from paths import upstream_repo
REF = upstream_repo("onepluspad-2pro-macos")
PIN = "190aa67ffd3069f0e4b33e0123f2e9b8c246e615"
PAGE = 4096
# GPT unique partition GUID for the original author's p6. Third-party layouts provide
# "store_guid" (PARTUUID of their p6); GkImages::storeGuid is matched against that GPT entry.
LEGACY_STORE_GUID = "bc7f75c9-4409-4704-829e-a929708bf65c"


def store_guid(layout):
    value = layout.get("store_guid")
    if value is None:
        import release_apfs as rel
        legacy = (layout["os"].upper() == rel.LEGACY_SYSTEM.decode().upper()
                  and layout["bytes"] == rel.LEGACY_BYTES)
        require(legacy, "APFS layout must include store_guid (p6 GPT PARTUUID) for a non-author container")
        value = LEGACY_STORE_GUID
    try:
        return str(uuid.UUID(value)).upper()
    except ValueError as exc:
        raise ValueError("APFS layout store_guid is not a UUID") from exc


def reader():
    path = REF / "image/apfs-tools/scripts"
    for name in ("apfs-add-volumes.py", "grow-data-store.py", "data_store.py"):
        target = path / name
        require(
            read("git", "-C", REF, "hash-object", target)
            == read(
                "git", "-C", REF, "rev-parse", PIN + ":" + target.relative_to(REF).as_posix()
            ),
            "unreviewed APFS tool " + name,
        )
    sys.path[:0] = [str(REF / "image"), str(U / "drivers/DarwinBoot/Test")]
    spec = importlib.util.spec_from_file_location(
        "apfstools", path / "apfs-add-volumes.py"
    )
    lib = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lib)
    return lib


def runs(lib, bs, block, sb, sealed, store_blocks):
    u = lib.u64
    require(
        not u(sb, lib.APSB_SNAPSHOTS)
        and u(sb, lib.APSB_FS_FLAGS) & lib.APFS_FS_UNENCRYPTED,
        "unexpected snapshot or encryption",
    )
    for offset, field in lib.APSB_UNSUPPORTED.items():
        require(bool(u(sb, offset)) == (sealed and offset in (1024, 1032)), field)
    om = u(sb, lib.APSB_OMAP)
    omap = lib.object_block(bs.read([om])[om], om, lib.OBJECT_TYPE_OMAP)
    require(not u(omap, 56), "omap snapshot")
    nodes = lib.read_tree(bs, u(omap, 48))
    meta = [block, om]
    for n in nodes:
        if n.level:
            continue
        for _, _, val, _ in n.records:
            flags, size, addr = struct.unpack_from("<IIQ", n.data, val)
            require(
                size == PAGE and (flags == 0 or sealed and flags == 8),
                "unsupported APFS object",
            )
            meta.append(addr)
    ext = lib.read_tree(bs, u(sb, lib.APSB_EXTENTREF))
    nodes += ext + lib.read_tree(bs, u(sb, lib.APSB_SNAP_META))
    if sealed:
        nodes += lib.read_tree(bs, u(sb, 1032))
    spans = [(x, 1) for x in meta + [n.block for n in nodes]]
    for n in ext:
        if n.level:
            continue
        for key, _, val, _ in n.records:
            k = u(n.data, key)
            require(k >> lib.TYPE_SHIFT == lib.APFS_TYPE_EXTENT, "not extent")
            spans.append((k & lib.OBJ_ID_MASK, u(n.data, val) & lib.OBJ_ID_MASK))
    require(
        sum(length for _, length in spans) == u(sb, lib.APSB_ALLOC) + 1,
        "incomplete volume",
    )
    merged = []
    for pos, length in sorted(spans):
        require(
            pos > 0 and length and pos + length <= store_blocks,
            "extent outside store",
        )
        if merged and pos == sum(merged[-1]):
            merged[-1][1] += length
        else:
            require(not merged or pos > sum(merged[-1]), "aliased volume blocks")
            merged.append([pos, length])
    return merged


def inventory(image, lib, layout):
    # A first build has no published layout. Rebuilds may be changing the
    # size and Data group, so use this candidate throughout the walk.
    size = layout["bytes"]
    require(type(size) is int and size > 0 and size % PAGE == 0, "bad store size")
    bs = lib.Blocks(image)
    txn = lib.Transaction(bs)
    require(
        lib.u64(txn.sb, 40) * PAGE == size
        and txn.sb[72:88] == uuid.UUID(layout["container"]).bytes,
        "wrong physical store",
    )
    volumes = txn.volumes()
    require(len(volumes) == 4, "expected System/Data/App/SystemOS")
    areas = {}
    for (idx, _, block, sb), name in zip(
        volumes, ("os", "data", "app", "systemos"), strict=True
    ):
        require(idx == len(areas), "unexpected APFS volume index")
        require(sb[240:256] == uuid.UUID(layout[name]).bytes, "wrong volume " + name)
        require(not lib.u64(sb, 72) and not lib.u64(sb, 80), "reserve or quota")
        if idx < 2:
            role = struct.unpack_from("<H", sb, lib.APSB_ROLE)[0]
            require(
                role == lib.ROLES[("S", "D")[idx]]
                and sb[1008:1024] == uuid.UUID(layout["data"]).bytes,
                "volume group mismatch",
            )
        areas[name] = runs(lib, bs, block, sb, idx >= 2, size // PAGE)
    spans = sorted(pair for part in areas.values() for pair in part)
    require(
        all(p + n <= t for (p, n), (t, _) in zip(spans, spans[1:])),
        "cross-volume alias",
    )
    return areas


def fields(raw):
    return "{" + ",".join(map(str, raw)) + "}"


# Only a replica of this already-installed 26C62 volume set can use the
# offline policy. No caller-controlled digests or mutable APFS blocks.
INSTALLED_LAYOUT = "0e2a6e63fdb792c3c451a752240fd2aefbe882223faa5a642a2c867fd07e9b1a"
INSTALLED_POLICY = "7b10d088b1b028b0b1dd78925e965d5a3992f7b79501c05ebee35823288eb797"
ROLES = ("os", "systemos", "app")


def policy_records(data, store_bytes):
    require(len(data) >= 80 and struct.unpack_from("<8sQQQ", data) ==
            (b"VROOTB01", 1, len(ROLES), len(data)), "invalid policy header")
    pos = 80
    groups = {}
    for index, role in enumerate(ROLES):
        start, size = struct.unpack_from("<QQ", data, 32 + 16 * index)
        require(start == pos and 0 < size <= len(data) - pos and size % 40 == 0,
                "invalid policy group " + role)
        part = data[pos:pos + size]
        pos += size
        blocks = last = 0
        for page, count in struct.iter_unpack("<II32x", part):
            require(0 < count <= 32 and 0 < page and last <= page and (page + count) * PAGE <= store_bytes,
                    "invalid policy extent " + role)
            blocks += count
            last = page + count
        groups[role] = part, blocks
    require(pos == len(data), "trailing policy bytes")
    return groups


def installed_records(policy, metadata, layout):
    for path, limit in ((policy, 10067560), (metadata, 65536)):
        require(path.is_file() and not path.is_symlink() and path.stat().st_size <= limit,
                "invalid installed input " + path.name)
    meta = metadata.read_bytes()
    require(hashlib.sha256(meta).hexdigest() == INSTALLED_LAYOUT and json.loads(meta) == layout,
            "installed layout mismatch")
    data = policy.read_bytes()
    require(hashlib.sha256(data).hexdigest() == INSTALLED_POLICY, "installed policy mismatch")
    return policy_records(data, layout["bytes"])


def full_records(image_path, layout):
    lib = reader()
    require(
        image_path.stat().st_size == layout["bytes"] and not image_path.is_symlink(),
        "store size",
    )
    with (
        image_path.open("rb") as raw,
        mmap.mmap(raw.fileno(), 0, access=mmap.ACCESS_READ) as blob,
    ):
        image = lib.Image.__new__(lib.Image)
        image.map = blob
        areas = inventory(image, lib, layout)
        records = {}
        for name in ROLES:
            data = bytearray()
            for page, count in areas[name]:
                end = page + count
                while page < end:
                    stop = min(page + 32, end)
                    data.extend(struct.pack("<II", page, stop - page))
                    data.extend(
                        hashlib.sha256(blob[page * PAGE : stop * PAGE]).digest()
                    )
                    page = stop
            records[name] = data, sum(n for _, n in areas[name])
    return records


def build(out, cfg):
    import release_apfs as rel
    layout = rel.LAYOUT
    require(layout["bytes"] == rel.SECTORS * 512 and layout["data"] == rel.DATA, "release layout changed")
    guid = store_guid(layout)
    image_path = rel.ROOT / "Shared.raw"
    reuse = os.environ.get("GK3_VERIFIED_POLICY", "0")
    require(reuse in ("0", "1"), "invalid GK3_VERIFIED_POLICY")
    if reuse == "1":
        require(not image_path.exists() and not image_path.is_symlink()
                and rel.ACTIVE and rel.LAYOUT_PATH == rel.ROOT / "layout.json",
                "conflicting installed policy inputs")
        records = installed_records(rel.ROOT / "Installed.vroot", rel.LAYOUT_PATH, layout)
    else:
        records = full_records(image_path, layout)
    header = [
        "#pragma once",
        "namespace GkImages {",
        "struct Image {unsigned index,position,records; const char *uuid; uint8_t digest[48];};",
        f'constexpr const char *dataUuid = "{layout["data"]}";',
        f"constexpr uint64_t storeSectors = {layout['bytes'] // 512}ULL;",
        "constexpr uint8_t storeId[]="
        + fields(uuid.UUID(layout["container"]).bytes)
        + ";",
        "constexpr uint8_t storeGuid[]=" + fields(uuid.UUID(guid).bytes_le) + ";",
        "constexpr Image volumes[]={",
    ]
    payload = bytearray()
    report = []
    for slot, (name, source) in enumerate(
        zip(ROLES, rel.TRUST, strict=True), 6
    ):
        sha = digest(rel.IPSW / source.removesuffix(".aea"))
        uid = layout[name]
        require(
            cfg[name + "_image_sha256"] == sha
            and cfg[name + "_volume_uuid"] == uid,
            "Apple input mismatch " + name,
        )
        start = len(payload)
        part, blocks = records[name]
        payload.extend(part)
        rows = (len(payload) - start) // 40
        stamp = hashlib.sha384(
            b"Gaokun3/26C62/APFS"
            + uuid.UUID(uid).bytes
            + bytes.fromhex(sha)
            + payload[start:]
        ).digest()
        header.append(f'{{{slot},{start},{rows},"{uid}",{fields(stamp)}}},')
        report.append(
            dict(
                role=name,
                slot=slot,
                volume=uid,
                records=rows,
                sha256=sha,
                apfs_blocks=blocks,
            )
        )
    prefix = 80
    envelope = bytearray(
        struct.pack("<8sQQQ", b"VROOTB01", 1, 3, prefix + len(payload))
    )
    pos = prefix
    for item in report:
        size = item["records"] * 40
        envelope.extend(struct.pack("<QQ", pos, size))
        pos += size
    envelope.extend(payload)
    require(pos == len(envelope) and pos < 128 << 20, "invalid policy")
    header += [
        "};",
        f"constexpr unsigned hashBytes={len(payload)}, prefix={prefix};",
        "constexpr uint8_t policyDigest[]="
        + fields(hashlib.sha256(envelope).digest())
        + ";",
        "}",
    ]
    outputs = [
        ("GaokunImages.h", ("\n".join(header) + "\n").encode()),
        ("System.vroot", envelope),
        ("roots.json", json.dumps(report, indent=2).encode()),
    ]
    if reuse == "1":
        require([hashlib.sha256(body).hexdigest() for _, body in outputs] == [
            "318b65921e5ecfa487dce6d2e116d61c6026948067fe0fea0716d37bc89ab66a", INSTALLED_POLICY,
            "6b904f2fcd0eb2bea72d303e9026d41035f98eaa7ac8f33abbf2dda446f2c3a1",
        ], "installed volume bindings changed")
    out.mkdir(exist_ok=True)
    for name, data in outputs:
        tmp = out / (name + ".new")
        tmp.write_bytes(data)
        tmp.replace(out / name)
    print(
        "Shared APFS",
        layout["bytes"],
        "immutable blocks",
        [i["apfs_blocks"] for i in report],
    )
