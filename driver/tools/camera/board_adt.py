# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Small, seek-only projection of the Apple DT format in ci/upgrade/payload.py.

Keep the parser independent of the upgrade package and its boot policy. Never
read values from chosen/options or emit input strings, including on errors.
"""
from struct import unpack, iter_unpack

ROOT = (b"device-tree",)
BUS = ROOT + (b"arm-io",)
PUBLIC = {b"compatible", b"reg", b"reg-names", b"interrupts", b"interrupt-names",
          b"#address-cells", b"#size-cells", b"ranges", b"#interrupt-cells",
          b"iommus", b"#iommu-cells", b"#global-interrupts", b"status", b"gpios",
          b"phandle", b"AAPL,phandle", b"#gpio-cells", b"leds", b"led-names",
          b"clocks", b"power-domains", b"interconnects", b"required-opps",
          b"assigned-clock-rates", b"clock-frequency", b"vdda-phy-supply", b"vdda-pll-supply",
          b"vdd-csiphy01-0p88-supply", b"vdd-csiphy01-1p2-supply",
          b"vdd-csiphy23-0p88-supply", b"vdd-csiphy23-1p2-supply"}


def require(condition):
    if not condition:
        raise ValueError("invalid or unsupported Apple device tree")


def strings(raw):
    if not raw:
        return ()
    require(raw.endswith(b"\0") and b"\0\0" not in raw and raw[0] != 0)
    return tuple(raw[:-1].split(b"\0"))


def project(stream):
    limit = stream.seek(0, 2)
    require(0 < limit <= 16 << 20)
    nodes = {}
    remaining = 8192

    def read(offset, size):
        require(offset + size <= limit)
        stream.seek(offset)
        data = stream.read(size)
        require(len(data) == size)
        return data

    def visit(at, parent, depth):
        nonlocal remaining
        remaining -= 1
        require(depth <= 24 and remaining >= 0)
        count, children = unpack("<II", read(at, 8))
        at += 8
        require(0 < count <= 4096 and children <= remaining)
        spans = {}
        for _ in range(count):
            raw, size = unpack("<32sI", read(at, 36))
            at += 36
            key = raw.rstrip(b"\0")
            require(0 < len(key) < 32 and key.isascii() and b"\0" not in key and key not in spans)
            spans[key] = (at, size)
            at += (size + 3) & ~3
            require(at <= limit)
        require(b"name" in spans)
        path = None
        if parent is not None:
            require(1 < spans[b"name"][1] <= 256)
            name, = strings(read(*spans[b"name"]))
            require(name.isascii() and b"/" not in name and name not in (b".", b".."))
            path = parent + (name,)
            require(path not in nodes and (depth or path == ROOT))
            if name in (b"chosen", b"options", b"memory-map", b"nvram"):
                nodes[path] = {}
                path = None
            else:
                # Root status and handles also constrain descendant declarations.
                fields = PUBLIC if depth else {b"compatible", b"#address-cells", b"#size-cells",
                                               b"status", b"phandle", b"AAPL,phandle"}
                values = {}
                for key in fields.intersection(spans):
                    require(spans[key][1] <= 65536)
                    values[key] = read(*spans[key])
                nodes[path] = values
        for _ in range(children):
            at = visit(at, path, depth + 1)
        return at

    require(visit(0, (), 0) == limit)
    require({b"huawei,gaokun3", b"qcom,sc8280xp"} <= set(strings(nodes[ROOT].get(b"compatible"))))
    return nodes


def windows(nodes):
    """Only the known 64-bit, little-endian arm-io ranges are translatable."""
    if BUS not in nodes:
        return ()
    if any(nodes[p].get(k) != b"\2\0\0\0" for p in (ROOT, BUS)
           for k in (b"#address-cells", b"#size-cells")):
        return ()
    raw = nodes[BUS].get(b"ranges", b"")
    require(len(raw) % 24 == 0)
    ranges = tuple(iter_unpack("<QQQ", raw))
    for child, base, length in ranges:
        require(length > 0 and max(child, base) + length <= 1 << 64)
    return ranges


def physical(nodes, ranges, path, reg):
    addr, size = reg
    if not size or addr + size > 1 << 64:
        return None
    if path[:-1] == ROOT and all(nodes[ROOT].get(k) == b"\2\0\0\0"
                                for k in (b"#address-cells", b"#size-cells")):
        return addr
    if path[:-1] == BUS:
        hits = [(child, base, length) for child, base, length in ranges
                if child < addr + size and addr < child + length]
        if len(hits) == 1:
            child, base, length = hits[0]
            if child <= addr and addr + size <= child + length:
                return base + addr - child
    return None
