"""Read-only checks for the Gaokun3 26C62 internal NVMe payload and USB GOP loader."""

import hashlib
import struct
import tomllib
from pathlib import Path
from uuid import UUID


# GK3256/layout.json. The 48 GiB USB trial shares the OS and Data UUIDs.
_OS = b"A1F403C5-3F35-493E-9265-223E2549ECF9"
_STORE = UUID("E5044D57-D7B8-4188-98B6-53963C2DA4EF").bytes_le
_CONTAINER = UUID("82E75A12-5A19-45DB-B198-4A3C5799D77B").bytes
_VOLUMES = (_OS, b"E7B1C4A2-8280-4A01-9D3E-6A0C00160001",
            b"B41D7724-6503-4844-A72F-0E6E1D9D892F", b"974D5122-8CA8-4DB0-A7D3-8CE5D0098826")
_ROOT = (b"<dict><key>IOProviderClass</key><string>IOMedia</string>"
         b"<key>IOPropertyMatch</key><dict><key>UUID</key><string>" + _OS +
         b"</string></dict></dict>\0")
_CHOSEN = "/device-tree/chosen"
_MAP = _CHOSEN + "/memory-map"
_SLOTS = {"TrustCache", "GpuAddon", "RootPolicies"}
_TABLES = {
    "darwinboot-memory-excluded": bytes(128 * 16),
    "darwinboot-memory-outside": bytes(64 * 16),
    "darwinboot-memory-outside-kept": struct.pack("<QQ", 0xC6200000, 0x02400000),
}


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def _parse_adt(data):
    """Adapt rebuild.props, retaining the chosen property span for a byte-preserving splice."""
    nodes = {}
    chosen_span = None

    def visit(start, parent, depth):
        nonlocal chosen_span
        _require(depth <= 24 and start + 8 <= len(data), "invalid ADT node")
        count, children = struct.unpack_from("<II", data, start)
        at = start + 8
        values = {}
        for _ in range(count):
            _require(at + 36 <= len(data), "truncated ADT property")
            raw, size = struct.unpack_from("<32sI", data, at)
            at += 36
            key = raw.rstrip(b"\0").decode("ascii")
            end = at + ((size + 3) & ~3)
            _require(0 < len(key) < 32 and "\0" not in key and key not in values
                     and end <= len(data), "invalid ADT property " + key)
            values[key] = data[at:at + size]
            at = end
        name = values.get("name", b"")
        _require(len(name) > 1 and name.endswith(b"\0") and b"\0" not in name[:-1]
                 and b"/" not in name, "invalid ADT node name")
        path = parent + "/" + name[:-1].decode("ascii")
        _require(path not in nodes, "duplicate ADT node " + path)
        nodes[path] = values
        if path == _CHOSEN:
            chosen_span = (start, at)
        _require(not ({"RAMDisk", "PackedRAMDisk"} & values.keys()), "unexpected ADT ramdisk")
        _require(path == _MAP or not (_SLOTS & values.keys()), "misplaced ADT payload slot")
        for key in values:
            if key.startswith("darwinboot-memory-") or key == "darwinboot-loader-inputs":
                _require(path == _CHOSEN, "misplaced ADT loader table")
                # A misspelled table must not look like an unnormalized internal tree.
                _require(key in _TABLES or key in ("darwinboot-memory-size", "darwinboot-memory-floor",
                                                   "darwinboot-loader-inputs"), "unknown ADT loader table")
        for _ in range(children):
            at = visit(at, path, depth + 1)
        return at

    _require(0 < len(data) <= 16 << 20 and visit(0, "", 0) == len(data), "invalid ADT size")
    _require(chosen_span is not None and _MAP in nodes, "missing ADT chosen or memory-map")
    return nodes, chosen_span


def normalize_adt(data: bytes) -> bytes:
    """Add only the three device_package.usb_memory_adt tables, or verify them in place."""
    nodes, (start, end) = _parse_adt(data)
    chosen = nodes[_CHOSEN]
    compat = nodes["/device-tree"].get("compatible", b"").split(b"\0")
    _require(b"huawei,gaokun3" in compat and b"qcom,sc8280xp" in compat, "wrong ADT board")
    _require(chosen.get("root-matching") == _ROOT and "boot-args" not in chosen
             and chosen.get("boot-uuid") == chosen.get("apfs-preboot-uuid") == _OS + b"\0",
             "wrong ADT IOMedia root or boot UUID")
    _require(chosen.get("darwinboot-memory-size") == struct.pack("<Q", 0x2E0000000),
             "wrong ADT memory window")
    # DarwinBoot AdtNode allows an optional floor and two empty LoaderInputs.h records.
    if "darwinboot-memory-floor" in chosen:
        _require(len(chosen["darwinboot-memory-floor"]) == 8, "invalid ADT memory floor")
    if "darwinboot-loader-inputs" in chosen:
        _require(chosen["darwinboot-loader-inputs"] == bytes(2 * 32), "invalid ADT loader inputs")
    _require(all(nodes[_MAP].get(key) == bytes(16) for key in _SLOTS), "invalid ADT payload slots")
    if _TABLES.keys() & chosen.keys():
        _require(all(chosen.get(key) == value for key, value in _TABLES.items()),
                 "inconsistent loader memory tables or panel reservation")
        return data

    # Insert at the parsed boundary, before any children. Keep seed, padding and order intact.
    extra = b"".join(struct.pack("<32sI", key.encode(), len(value)) + value
                     for key, value in _TABLES.items())
    count = struct.pack("<I", len(chosen) + len(_TABLES))
    result = data[:start] + count + data[start + 4:end] + extra + data[end:]
    expected = {**nodes, _CHOSEN: {**chosen, **_TABLES}}
    _require(_parse_adt(result)[0] == expected, "normalization changed unrelated ADT properties")
    return result


def _trustcache(data):
    # DarwinBoot ValidTrustCaches and bootdiag/prepare.py, with contiguous module offsets.
    _require(len(data) >= 8, "short trustcache")
    count, = struct.unpack_from("<I", data)
    first = 4 + 4 * count
    _require(1 <= count <= 128 and first <= len(data), "invalid trustcache count")
    offsets = (*struct.unpack_from(f"<{count}I", data, 4), len(data))
    _require(offsets[0] == first, "invalid first trustcache offset")
    for start, end in zip(offsets, offsets[1:]):
        _require(first <= start <= end - 24 and start % 4 == 0 and end <= len(data),
                 "invalid trustcache offsets")
        version, entries = struct.unpack_from("<I16xI", data, start)
        _require(version == 2 and entries and end - start == 24 + 24 * entries,
                 "invalid trustcache module")
        previous = b""
        for digest, kind in struct.iter_unpack("<20sB3x", memoryview(data)[start + 24:end]):
            _require(1 <= kind <= 4 and previous < digest, "invalid or unsorted trustcache entry")
            previous = digest
    return tuple(memoryview(data)[start:end] for start, end in zip(offsets, offsets[1:]))


def _gpuaddon(data):
    # Shared APFS variants of desktop_addon._addon_entries, including the boot helper.
    _require(len(data) >= 24, "short GPU addon")
    magic, count, reserved, total = struct.unpack_from("<8sIIQ", data)
    _require((magic, reserved, total) == (b"NGPUADD2", 0, len(data)) and count in (6, 7),
             "invalid GPU addon header")
    prefix = b"GPUBundles/NativeAdrenoMetal.bundle/Contents/"
    required = {prefix + name for name in (b"Info.plist", b"MacOS/NativeAdrenoMetal",
                                           b"Resources/gpu-build.json", b"_CodeSignature/CodeResources")}
    helper = b"bootshim/apfs_boot_util"
    required.update((helper, b"GPUBundles/NativeAdrenoMetal.publish"))
    optional = {prefix + b"Resources/air-cache.nmpack", prefix + b"MacOS/libvulkan_freedreno.dylib"}
    at = 24
    for i in range(count):
        _require(at + 24 <= total, "short GPU addon entry")
        n, mode, size, packed = struct.unpack_from("<IIQQ", data, at)
        at += 24
        _require(1 < n <= 160 and at + n <= total and data[at + n - 1] == 0, "invalid GPU addon name")
        key = data[at:at + n - 1]
        _require(key in required or key in optional, "duplicate or unexpected GPU addon entry")
        _require((key == helper) == (i == count - 1), "missing final APFS boot helper")
        required.discard(key)
        optional.discard(key)
        _require(mode == (0o755 if key == helper or b"/MacOS/" in key else 0o644)
                 and size and packed, "invalid GPU addon entry")
        at += ((n + 7) & ~7) + ((packed + 7) & ~7)
    _require(at == total and not required, "incomplete GPU addon")


def _vroot(data):
    # shared_apfs.build writes three contiguous arrays of (page, count, SHA256).
    _require(len(data) >= 80 and struct.unpack_from("<8sQQQ", data) == (b"VROOTB01", 1, 3, len(data)),
             "invalid vroot header")
    at = 80
    for pos in (32, 48, 64):
        offset, size = struct.unpack_from("<QQ", data, pos)
        _require(offset == at and size and size % 40 == 0 and at + size <= len(data),
                 "invalid vroot record range")
        last = 0
        for page, count in struct.iter_unpack("<II32x", memoryview(data)[at:at + size]):
            _require(page >= last and 1 <= count <= 32 and page + count <= (256 << 30) // 4096,
                     "invalid vroot page range")
            last = page + count
        at += size
    _require(at == len(data), "trailing vroot bytes")


def _read(path, limit_mib):
    _require(path.is_file() and not path.is_symlink(), f"missing or invalid file: {path}")
    size = path.stat().st_size
    _require(0 < size <= limit_mib << 20, f"invalid file size: {path}")
    data = path.read_bytes()
    _require(len(data) == size, f"file size changed: {path}")
    return data


def _check_menu(path, kernel):
    entries = tomllib.loads(_read(path, 1).decode("utf-8")).get("entry")
    _require(isinstance(entries, list) and entries, f"missing NVMe entries in {path}")
    # The touch-keyboard menu also offers the original entry. Check every choice.
    for entry in entries:
        _require(isinstance(entry, dict) and entry.get("type") == "xnu" and "ramdisk" not in entry,
                 f"expected NVMe boot entry in {path}")
        args = entry.get("args")
        _require(isinstance(args, str) and "gaokun-usb-store" not in args and "\0" not in args
                 and not any(s.startswith(("rd=", "rootdev=", "boot-uuid=")) for s in args.split())
                 and [s for s in args.split() if s.partition("=")[0] == "gaokun-nvme"] == ["gaokun-nvme=9"],
                 f"expected internal NVMe only in {path}")
    _require(any(e.get("path") == "Payloads/" + kernel.name for e in entries),
             f"missing entry for {kernel.name} in {path}")


def _prelink(image):
    """Check the collection's file bounds and search only loaded Gaokun3 metadata."""
    _require(len(image) >= 32, "short Mach-O header")
    magic, cpu, subtype, kind, count, size = struct.unpack_from("<6I", image)
    _require((magic, cpu, kind) == (0xFEEDFACF, 0x100000C, 12) and subtype & 0xFFFFFF in (0, 2),
             "expected arm64 Mach-O kernel collection")
    at, end = 32, 32 + size
    _require(end <= len(image) and count <= size // 8, "bad Mach-O command bounds")
    prelink = None
    for _ in range(count):
        _require(at + 8 <= end, "short Mach-O command")
        cmd, length = struct.unpack_from("<II", image, at)
        _require(length >= 8 and length % 8 == 0 and at + length <= end, "bad Mach-O command size")
        if cmd == 0x19:  # LC_SEGMENT_64
            _require(length >= 72, "short Mach-O segment")
            sections, = struct.unpack_from("<I", image, at + 64)
            _require(sections <= (length - 72) // 80, "truncated Mach-O section table")
            name, vm_size, offset, size = struct.unpack_from("<16s8xQQQ", image, at + 8)
            _require(size <= vm_size and offset + size <= len(image), "bad Mach-O segment range")
            if name.rstrip(b"\0") == b"__PRELINK_TEXT":
                _require(prelink is None and offset >= end, "invalid prelink segment")
                prelink = image[offset:offset + size]
        at += length
    _require(at == end and prelink, "invalid kernel collection or missing prelink segment")
    return prelink


def verify(kernel: Path) -> bytes:
    """Validate a kernel and its four sidecars and return the normalized ADT without writing.

    Check adjacent UniXNU menus if present. A standalone payload cannot establish the
    final boot arguments or the identity of a physical disk. Malformed inputs raise ValueError.
    """
    def sidecar(suffix, limit):
        return _read(kernel.with_name(kernel.name + suffix), limit)

    adt = normalize_adt(sidecar(".adt", 16))
    _trustcache(sidecar(".trustcache", 16))
    image = _prelink(_read(kernel, 256))
    for name in ("gaokun-nvme", *_TABLES):
        _require(name.encode() + b"\0" in image, "kernel lacks " + name)
    _require(_STORE in image and _CONTAINER in image and all(uid + b"\0" in image for uid in _VOLUMES),
             "kernel does not match the 256 GiB internal NVMe layout")

    for suffix, limit, validate in ((".gpuaddon", 64, _gpuaddon), (".vroot", 128, _vroot)):
        data = sidecar(suffix, limit)
        validate(data)
        _require(hashlib.sha256(data).digest() in image, f"kernel does not bind {suffix}")
    if kernel.parent.name.lower() == "payloads":
        for name in ("GK3USB.CFG", "unixnu.toml"):
            menu = kernel.parent.parent / name
            if menu.exists():
                _check_menu(menu, kernel)
    return adt
