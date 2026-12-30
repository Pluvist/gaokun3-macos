# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Bounded seek-only projection of the little-endian UniXNU Apple DT.

Format and privacy model follow tools/camera/board_adt.py.
No extracted bytes, including names and error details, belong in output.
"""
from struct import iter_unpack, unpack

ROOT = (b"device-tree",)
BUS = ROOT + (b"arm-io",)
RESERVED = ROOT + (b"reserved-memory",)
SKIP = {b"chosen", b"options", b"memory-map", b"nvram"}
FIELDS = set(b"""
    compatible status #address-cells #size-cells ranges reg no-map
    phandle AAPL,phandle interrupt-parent interrupts interrupts-extended
    interrupt-names interrupt-controller #interrupt-cells #mbox-cells mboxes
    iommus #iommu-cells #global-interrupts memory-region hwlocks #hwlock-cells
    label qcom,glink-channels qcom,local-pid qcom,remote-pid qcom,smem
    qcom,entry-name qcom,smem-states qcom,smem-state-names #qcom,smem-state-cells
    firmware-name qcom,broken-reset clocks clock-names #clock-cells clock-frequency
    power-domains power-domain-names #power-domain-cells interconnects #interconnect-cells
""".split())
ROOT_FIELDS = {b"compatible", b"#address-cells", b"#size-cells", b"interrupt-parent",
               b"status", b"phandle", b"AAPL,phandle"}


def require(condition):
    if not condition:
        raise ValueError("invalid or unsupported ADT")


def strings(raw):
    if raw is None:
        return ()
    require(raw and raw[0] and raw.endswith(b"\0") and b"\0\0" not in raw)
    return tuple(raw[:-1].split(b"\0"))


def project(stream):
    end = stream.seek(0, 2)
    require(0 < end <= 16 * 1024 * 1024)
    nodes = {}
    remaining = 8192

    def read(pos, size):
        require(pos + size <= end)
        stream.seek(pos)
        data = stream.read(size)
        require(len(data) == size)
        return data

    def visit(pos, parent, depth):
        nonlocal remaining
        remaining -= 1
        require(remaining >= 0 and depth <= 24)
        props, children = unpack("<II", read(pos, 8))
        require(0 < props <= 4096 and children <= remaining)
        pos += 8
        spans = {}
        for _ in range(props):
            key, size = unpack("<32sI", read(pos, 36))
            key = key.rstrip(b"\0")
            require(0 < len(key) < 32 and key.isascii() and b"\0" not in key and key not in spans)
            spans[key] = (pos + 36, size)
            pos += 36 + ((size + 3) & ~3)
            require(pos <= end)
        require(b"name" in spans)
        path = None
        if parent is not None:
            require(1 < spans[b"name"][1] <= 256)
            name, = strings(read(*spans[b"name"]))
            require(name.isascii() and b"/" not in name and name not in (b".", b".."))
            path = parent + (name,)
            require(path not in nodes and (depth or path == ROOT))
            nodes[path] = {}
            if name in SKIP:
                path = None
            else:
                for key in spans.keys() & (FIELDS if depth else ROOT_FIELDS):
                    require(spans[key][1] <= 65536)
                    nodes[path][key] = read(*spans[key])
        for _ in range(children):
            pos = visit(pos, path, depth + 1)
        return pos

    require(visit(0, (), 0) == end)
    # ci/upgrade/test_payload.py uses the extra board-config prefix.
    board = (b"huawei,gaokun3", b"qcom,sc8280xp")
    require(strings(nodes[ROOT].get(b"compatible")) in (board, (b"K114cAP",) + board))
    return nodes


def registers(nodes, path):
    """Return physical spans only under known, unambiguous address translations."""
    parent = path[:-1]
    if parent not in (ROOT, BUS, RESERVED):
        return ()
    for p in (ROOT, parent):
        if any(nodes[p].get(k) != b"\2\0\0\0" for k in (b"#address-cells", b"#size-cells")):
            return ()
    raw = nodes[path].get(b"reg", b"")
    if not raw or len(raw) % 16:
        return ()
    if parent == RESERVED and nodes[parent].get(b"ranges") != b"":
        return ()
    windows = []
    if parent == BUS:
        data = nodes[BUS].get(b"ranges", b"")
        require(len(data) % 24 == 0)
        for start, base, span in iter_unpack("<QQQ", data):
            require(span > 0 and max(start, base) + span <= 1 << 64)
            windows.append((start, base, span))
    result = []
    for addr, size in iter_unpack("<QQ", raw):
        if not size or addr + size > 1 << 64:
            return ()
        if parent == BUS:
            hits = [(a, b, n) for a, b, n in windows if a < addr + size and addr < a + n]
            if len(hits) != 1:
                return ()
            start, base, span = hits[0]
            if not start <= addr or addr + size > start + span:
                return ()
            addr = base + addr - start
        result.append((addr, size))
    return tuple(result)
