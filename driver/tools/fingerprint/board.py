#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Read-only inventory of an archived Gaokun3 Apple DT and optional recorded observations."""
import argparse
import json
from pathlib import Path
import re
from struct import unpack


BOARD = (b"huawei,gaokun3", b"qcom,sc8280xp")
HIDS = ("FTE7001", "GDIX5125")
# GPIO61 first, GPIO62 second, as in the Gaokun3 Android profileFromStraps().
STRAPS = {"01": "FTE7001", "10": "GDIX5125", "00": None, "11": None}
PRIVATE = {b"chosen", b"options", b"memory-map", b"nvram"}
GENERIC = {b"fingerprint", b"fingerprint-sensor", b"spba"}
UNVERIFIED = {"physical_sensor": "unverified", "driver_binding": "unverified",
              "touch_id": "unverified"}


def require(ok):
    if not ok:
        raise ValueError("invalid input")


def inventory(stream):
    """Seek over unrelated values, including all properties below private nodes."""
    end = stream.seek(0, 2)
    require(0 < end <= 16 << 20)
    remaining = 8192
    seen = set()
    markers = {"enabled": set(), "inactive": set()}

    def read(pos, size):
        require(pos + size <= end)
        stream.seek(pos)
        data = stream.read(size)
        require(len(data) == size)
        return data

    def strings(span):
        require(1 < span[1] <= 65536)
        raw = read(*span)
        require(raw.isascii() and raw.endswith(b"\0") and raw[0] and b"\0\0" not in raw)
        return raw[:-1].split(b"\0")

    def visit(pos, depth, parent, active):
        nonlocal remaining
        remaining -= 1
        require(depth <= 24 and remaining >= 0)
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
            require(spans[b"name"][1] <= 256)
            name, = strings(spans[b"name"])
            require(b"/" not in name and name not in (b".", b".."))
            path = parent + (name,)
            require(path not in seen and (depth or name == b"device-tree"))
            seen.add(path)
            base, sep, unit = name.lower().partition(b"@")
            if base in PRIVATE:
                path = None
            else:
                compat = strings(spans[b"compatible"]) if b"compatible" in spans else []
                if b"status" in spans:
                    status, = strings(spans[b"status"])
                    active = active and status in (b"ok", b"okay")
                if not depth:
                    require(tuple(compat) in (BOARD, (b"K114cAP",) + BOARD))
                else:
                    # Literal labels only. No assumed vendor binding or ACPI evaluation.
                    labels = {item.lower() for item in compat}
                    if not sep or re.fullmatch(rb"[0-9a-f]+(?:,[0-9a-f]+)*", unit):
                        labels.add(base)
                    hits = {hid for hid in HIDS if hid.lower().encode() in labels}
                    if not hits and labels & GENERIC:
                        hits.add("generic")
                    markers["enabled" if active else "inactive"].update(hits)
        for _ in range(children):
            pos = visit(pos, depth + 1, path, active)
        return pos

    require(visit(0, 0, (), True) == end)
    return {key: sorted(values) for key, values in markers.items()}


def audit(stream, spba_hid=None, gpio61_62=None):
    require(spba_hid is None or spba_hid in HIDS)
    require(gpio61_62 is None or gpio61_62 in STRAPS)
    markers = inventory(stream)
    observed = {value for value in (spba_hid, STRAPS.get(gpio61_62)) if value}
    declared = set(markers["enabled"]).intersection(HIDS)
    no_profile = gpio61_62 in ("00", "11")
    if len(observed | declared) > 1 or (no_profile and (observed or declared)):
        state = "conflict"
    elif no_profile:
        state = "no-profile"
    elif observed:
        state = "reported"
    else:
        state = "unknown"
    return {
        "schema": 2, "audit": "complete", "board": "gaokun3", "soc": "sc8280xp",
        "adt_markers": markers,
        "recorded_evidence": {"spba_hid": spba_hid is not None, "gpio61_62": gpio61_62 is not None},
        "variant_evidence": state,
        "variant_hint": next(iter(observed)) if state == "reported" else None,
        **UNVERIFIED,
    }


class Parser(argparse.ArgumentParser):
    def error(self, message):
        # argparse's default diagnostics can contain arbitrary paths and values.
        raise ValueError("invalid arguments")


def main(argv=None):
    parser = Parser(prog="board.py", description=__doc__, allow_abbrev=False)
    parser.add_argument("adt", type=Path, help="archived Apple device tree")
    parser.add_argument("--spba-hid", action="append", default=[],
                        help=r"previously evaluated \_SB.SPBA._HID (FTE7001 or GDIX5125)")
    parser.add_argument("--gpio61-62", action="append", default=[],
                        help="previously recorded GPIO61/62 bits (00, 01, 10 or 11)")
    try:
        args = parser.parse_args(argv)
        require(len(args.spba_hid) <= 1 and len(args.gpio61_62) <= 1)
        require(args.adt.is_file())
        with args.adt.open("rb") as stream:
            result = audit(stream, next(iter(args.spba_hid), None), next(iter(args.gpio61_62), None))
    except (OSError, ValueError):
        print(json.dumps({"schema": 2, "audit": "invalid-unsupported-or-unavailable",
                          "variant_hint": None, **UNVERIFIED}))
        return 2
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
