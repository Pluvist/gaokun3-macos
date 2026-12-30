"""Read-only OSK preflight for two Gaokun3 kernels and their .trustcache files.

Use a known working kernel whose payload matches Data as the first argument.
login-osk.patch in regular gaokun-osk=1 mode only accepts existing files if
both match byte for byte. Its separate repair path knows specific predecessors
and requires the same plist. Preserve the original built payload and its trust
entry on rebuild, or arrange a separately reviewed migration before upgrading.

Requires an arm64e kernel collection with the GaokunData.cpp local symbols.
This checks package compatibility only. It neither reads Data nor verifies
platform signatures, launchd execution, or the boot menu.
"""

import argparse
import hashlib
import mmap
import plistlib
import struct
from pathlib import Path
from xml.parsers.expat import ExpatError


LABEL = "org.gaokun3.osk"
PROGRAM = "/Library/Gaokun3/gaokun-osk"
JOB = {
    "Label": LABEL,
    "ProgramArguments": [PROGRAM],
    "LimitLoadToSessionType": ["LoginWindow", "Aqua"],
    "RunAtLoad": True,
    "KeepAlive": {"SuccessfulExit": False},
    "ThrottleInterval": 10,
}
MAX_ITEM = 128 * 1024
MAX_CACHE = 16 * 1024 * 1024  # Same sidecar limit as upgrade/payload.py.
MH_EXECUTE, MH_FILESET = 2, 12
LC_SYMTAB, LC_SEGMENT_64, LC_FILESET_ENTRY = 2, 0x19, 0x80000035
LC_UUID, LC_CODE_SIGNATURE = 0x1B, 0x1D


def _check(condition, message):
    if not condition:
        raise ValueError(message)


def _one(values, name):
    _check(len(values) == 1, f"missing or duplicate {name}")
    return values[0]


def _commands(data, base, limit, kind):
    """Read a bounded Mach-O header. Kernel collection file offsets are absolute."""
    _check(0 <= base <= limit - 32 and limit <= len(data), "bad Mach-O bounds")
    magic, cpu, subtype, filetype, count, size = struct.unpack_from("<6I", data, base)
    _check((magic, cpu, subtype & 0xFFFFFF, filetype) == (0xFEEDFACF, 0x100000C, 2, kind),
           f"expected arm64e Mach-O type {kind}")
    ptr, end = base + 32, base + 32 + size
    _check(end <= limit and count <= size // 8, "invalid Mach-O command bounds")
    commands = {}
    for _ in range(count):
        _check(ptr + 8 <= end, "truncated Mach-O command")
        op, length = struct.unpack_from("<II", data, ptr)
        _check(length >= 8 and length % 8 == 0 and ptr + length <= end, "bad Mach-O command")
        commands.setdefault(op, []).append(data[ptr:ptr + length])
        ptr += length
    _check(ptr == end, "load commands do not fill sizeofcmds")
    return commands, end


def _segment(commands, name):
    candidates = [s for s in commands.get(LC_SEGMENT_64, []) if s[8:24] == name.ljust(16, b"\0")]
    segment = _one(candidates, name.decode())
    _check(len(segment) >= 72 and len(segment) == 72 + 80 * struct.unpack_from("<I", segment, 64)[0],
           "invalid segment section table")
    address, _, start, size = struct.unpack_from("<4Q", segment, 24)
    return start, start + size, address, segment


def _text(commands, base, header_end, limit):
    start, end, address, segment = _segment(commands, b"__TEXT")
    _check(start == base and header_end <= end <= limit, "bad __TEXT range")
    # nlist_64.n_sect numbers sections across segments, starting at one.
    index = 0
    for prior in commands[LC_SEGMENT_64]:
        if prior is segment:
            break
        _check(len(prior) >= 72, "truncated segment")
        index += struct.unpack_from("<I", prior, 64)[0]
    sections = {}
    previous = header_end
    for ptr in range(72, len(segment), 80):
        index += 1
        name, owner, addr, length, offset = struct.unpack_from("<16s16sQQI", segment, ptr)
        name = name.rstrip(b"\0")
        _check(owner.rstrip(b"\0") == b"__TEXT" and name not in sections
               and previous <= offset <= offset + length <= end
               and addr == address + offset - base, "invalid __TEXT section")
        previous = offset + length
        sections[name] = (offset, previous, addr, index)
    return sections


def _kernel_header(kernel):
    """Bound the com.apple.kernel executable independently of its outer fileset."""
    collection, header_end = _commands(kernel, 0, len(kernel), MH_FILESET)
    entries = []
    members = []
    for cmd in collection.get(LC_FILESET_ENTRY, []):
        _check(len(cmd) >= 32, "short fileset entry")
        addr, base, ident = struct.unpack_from("<QQI", cmd, 8)
        _check(32 <= ident < len(cmd) and b"\0" in cmd[ident:], "bad fileset identifier")
        members.append(base)
        if cmd[ident:].split(b"\0", 1)[0] == b"com.apple.kernel":
            entries.append((addr, base))
    addr, base = _one(entries, "com.apple.kernel")
    first, last, vmaddr, _ = _segment(collection, b"__PRELINK_TEXT")
    _check(header_end <= first <= base < last <= len(kernel) and addr == vmaddr + base - first,
           "kernel outside __PRELINK_TEXT")
    _check(members.count(base) == 1, "ambiguous kernel fileset offset")
    # A second member may follow XNU within __PRELINK_TEXT. Its bytes are not XNU's.
    limit = min([last] + [offset for offset in members if offset > base])
    commands, header_end = _commands(kernel, base, limit, MH_EXECUTE)
    _check(_segment(commands, b"__TEXT")[2] == addr, "kernel fileset address mismatch")
    return collection, last, commands, _text(commands, base, header_end, limit)


def kernel_uuid(kernel):
    """Return the inner LC_UUID used by XNU for kern.uuid."""
    _, _, commands, _ = _kernel_header(kernel)
    entry = _one(commands.get(LC_UUID, []), "kernel LC_UUID")
    _check(len(entry) == 24 and any(entry[8:]), "invalid kernel UUID")
    return entry[8:]


def _payloads(kernel):
    """Resolve the actual osk0/osk1 arrays, ignoring copies in other fileset members."""
    collection, last, commands, sections = _kernel_header(kernel)
    _check(b"__cstring" in sections and b"__const" in sections, "missing kernel sections")
    begin, end, _, _ = sections[b"__cstring"]
    for name in (PROGRAM, f"/Library/LaunchAgents/{LABEL}.plist"):
        marker = ("/System/Volumes/Data" + name).encode() + b"\0"
        _check(kernel.find(marker, begin, end) >= 0, "missing OSK Data path")

    # Only local N_SECT definitions count. The debug records use the same names.
    symtab = _one(commands.get(LC_SYMTAB, []), "kernel LC_SYMTAB")
    _check(len(symtab) == 24, "bad LC_SYMTAB")
    symbols, count, strings, length = struct.unpack_from("<4I", symtab, 8)
    lower, upper, _, _ = _segment(collection, b"__LINKEDIT")
    link, stop, _, _ = _segment(commands, b"__LINKEDIT")
    _check(last <= lower <= link <= symbols <= symbols + count * 16 <= strings
           and strings + length <= stop <= upper <= len(kernel), "bad kernel symbol bounds")
    begin, end, address, index = sections[b"__const"]
    names = (b"__ZN12_GLOBAL__N_14osk0E\0", b"__ZN12_GLOBAL__N_14osk1E\0")
    found = {name: [] for name in names}
    boundaries = {end}
    for ptr in range(symbols, symbols + count * 16, 16):
        key, kind, section, value = struct.unpack_from("<IBB2xQ", kernel, ptr)
        if kind != 0x0E or section != index:
            continue
        pos = begin + value - address
        _check(begin <= pos <= end and key < length, "invalid __const symbol")
        boundaries.add(pos)
        if key + len(names[0]) <= length:
            name = kernel[strings + key:strings + key + len(names[0])]
            if name in found:
                found[name].append(pos)

    def item(name):
        pos = _one(found[name], name.decode())
        _check(pos < end, "empty OSK symbol")
        stop = min(bound for bound in boundaries if bound > pos)
        _check(stop - pos <= MAX_ITEM, "oversize OSK symbol")
        return kernel[pos:stop]

    return item(names[0]), item(names[1])


def _plist(data):
    # Linker alignment may add zeroes. Preserve all XML whitespace.
    raw = data.rstrip(b"\0")
    _check(raw.startswith(b"<?xml"), "invalid OSK plist start")
    try:
        job = plistlib.loads(raw)
    except (plistlib.InvalidFileException, ExpatError, ValueError) as exc:
        raise ValueError("invalid OSK plist") from exc
    # Python dictionary equality alone treats integer 1 as boolean true.
    _check(job == JOB and job["RunAtLoad"] is True
           and job["KeepAlive"]["SuccessfulExit"] is False
           and type(job["ThrottleInterval"]) is int, "unexpected OSK LaunchAgent job")
    return raw


def _agent(image):
    commands, end = _commands(image, 0, len(image), MH_EXECUTE)
    uuid = _one(commands.get(LC_UUID, []), "LC_UUID")
    _check(len(uuid) == 24 and any(uuid[8:]), "invalid OSK UUID")
    signature = _one(commands.get(LC_CODE_SIGNATURE, []), "LC_CODE_SIGNATURE")
    _check(len(signature) == 16, "bad LC_CODE_SIGNATURE")
    offset, length = struct.unpack_from("<II", signature, 8)
    stop = offset + length
    link, limit, _, _ = _segment(commands, b"__LINKEDIT")
    _check(end <= link <= offset and stop == limit <= len(image) and stop < MAX_ITEM
           and not any(image[stop:]), "bad OSK signature bounds")
    sections = _text(commands, 0, end, link)
    _check(b"__cstring" in sections and b"__text" in sections
           and sections[b"__text"][0] < sections[b"__text"][1], "missing OSK text sections")
    begin, end, _, _ = sections[b"__cstring"]
    controls = (b"UAVirtualKeyboardSetEnabled\0", b"kern.bootargs\0", b"UAVirtualKeyboardIsEnabled\0",
                b"GaokunKeyboardReady\0", b"UASwitchControlIsEnabled\0",
                b"gaokun-osk=\0", b"gaokun-osk-lock=\0")
    _check(all(image.find(s, begin, end) >= 0 for s in controls), "missing OSK controls")
    return image[:stop], _cdhash(image[offset:stop], offset)


def _cdhash(signature, code_size):
    """Read the primary SHA-256 CodeDirectory used by the board's trust module."""
    _check(len(signature) >= 12, "truncated OSK SuperBlob")
    magic, total, count = struct.unpack_from(">III", signature)
    table = 12 + 8 * count
    _check(magic == 0xFADE0CC0 and table <= total <= len(signature), "bad OSK SuperBlob")
    directory = None
    for slot, offset in struct.iter_unpack(">II", signature[12:table]):
        _check(table <= offset <= total - 8, "bad OSK blob offset")
        magic, length = struct.unpack_from(">II", signature, offset)
        _check(8 <= length <= total - offset, "bad OSK blob length")
        if slot == 0:
            _check(directory is None and magic == 0xFADE0C02 and length >= 44,
                   "invalid or duplicate OSK CodeDirectory")
            directory = signature[offset:offset + length]
    _check(directory is not None, "missing OSK CodeDirectory")
    hashes, ident, special, slots, limit, width, algorithm = struct.unpack_from(
        ">5I2B", directory, 16
    )
    _check((width, algorithm, limit) == (32, 2, code_size), "unexpected OSK CodeDirectory")
    _check(44 <= ident and ident + len(LABEL) + 1 <= hashes - special * width
           and slots > 0 and hashes + slots * width <= len(directory)
           and directory.startswith(LABEL.encode() + b"\0", ident),
           "invalid OSK CodeDirectory bounds or identifier")
    return hashlib.sha256(directory).digest()[:20]


def _registered(cache, cdhash):
    # The keyboard has its own v2 module. Other modules (e.g. Wi-Fi) may follow.
    _check(len(cache) >= 4, "truncated trustcache")
    count, = struct.unpack_from("<I", cache)
    table = 4 + 4 * count
    _check(1 <= count <= 128 and table + 24 * count <= len(cache), "invalid trustcache table")
    offsets = [*struct.unpack_from(f"<{count}I", cache, 4), len(cache)]
    _check(offsets[0] == table, "bad initial trustcache offset")
    found = False
    for start, end in zip(offsets, offsets[1:]):
        _check(start + 24 <= end <= len(cache), "bad trustcache module offsets")
        version, entries = struct.unpack_from("<I16xI", cache, start)
        _check(version == 2 and entries and end - start == 24 + entries * 24,
               "bad v2 trustcache module")
        for entry in range(start + 24, end, 24):
            if cache.startswith(cdhash, entry):
                _check(not found and entries == 1 and cache[entry + 20:end] == b"\x02\0\0\0",
                       "duplicate or invalid OSK trust entry")
                found = True
    _check(found, "missing OSK trust entry")


def _inspect(path):
    path = Path(path)
    try:
        with (path.open("rb") as stream,
              mmap.mmap(stream.fileno(), 0, access=mmap.ACCESS_READ) as kernel):
            image, job = _payloads(kernel)
            plist = _plist(job)
            agent, cdhash = _agent(image)
        with path.with_name(path.name + ".trustcache").open("rb") as stream:
            cache = stream.read(MAX_CACHE + 1)
        _check(len(cache) <= MAX_CACHE, "oversize trustcache")
        _registered(cache, cdhash)
        return agent, plist, cdhash
    except (OSError, ValueError) as exc:
        raise ValueError(f"{path}: {exc}") from exc


def compare(old_kernel_path, new_kernel_path):
    """Return matching fingerprints, or raise ValueError on an unsafe upgrade."""
    old_agent, old_plist, _ = _inspect(old_kernel_path)
    agent, plist, cdhash = _inspect(new_kernel_path)
    _check(agent == old_agent, "OSK agent changed: gaokun-osk=1 cannot upgrade the installed "
           "agent. Reuse the original built agent and its trust entry or review a migration.")
    _check(plist == old_plist, "OSK plist changed: preserve the original LaunchAgent bytes "
           "even for a repair migration.")
    return {
        "agent_sha256": hashlib.sha256(agent).hexdigest(),
        "plist_sha256": hashlib.sha256(plist).hexdigest(),
        "cdhash": cdhash.hex(),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old_kernel", type=Path)
    parser.add_argument("new_kernel", type=Path)
    args = parser.parse_args()
    try:
        result = compare(args.old_kernel, args.new_kernel)
    except ValueError as error:
        parser.exit(1, f"OSK compatibility failed: {error}\n")
    print("OSK payloads match and both trust entries are present", result)
