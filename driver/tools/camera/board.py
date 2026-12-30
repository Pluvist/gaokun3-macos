#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Read-only Gaokun3 physical camera resource inventory. Never authorizes capture."""
import argparse
import json
import sys
from struct import iter_unpack, pack

if __package__:
    from . import board_adt as dt, sc8280xp as ref
else:
    import board_adt as dt
    import sc8280xp as ref


def named(values, kind, key, name, index):
    raw = values.get(key, b"")
    width, fmt = (16, "<QQ") if key == b"reg" else (12, "<III")
    if not raw:
        return "missing"
    if len(raw) % width:
        return "invalid-width"
    if kind == "camss":
        names = dt.strings(values.get(b"reg-names" if key == b"reg" else b"interrupt-names"))
        if len(set(names)) != len(names) or len(names) != len(raw) // width:
            return "invalid-names"
        if name.encode() not in names:
            return "missing"
        index = names.index(name.encode())
    elif len(raw) != width * len(ref.CONTROLLERS[kind][1]):
        return "invalid-count"
    return tuple(iter_unpack(fmt, raw))[index]


def unique_handle(nodes, values):
    keys = (b"phandle", b"AAPL,phandle")
    handles = {values[k] for k in keys if k in values}
    if len(handles) == 1:
        handle, = handles
        if len(handle) == 4 and handle not in (bytes(4), b"\xff" * 4):
            if sum(any(v.get(k) == handle for k in keys) for v in nodes.values()) == 1:
                return handle
    return None


def declared(nodes, path):
    return all(nodes[path[:n]].get(b"status", b"okay\0") in (b"okay\0", b"ok\0")
               for n in range(1, len(path) + 1))


def smmu_fault_list(values):
    fault_irqs = b"".join(pack("<III", 0, spi, 4) for spi in ref.SMMU_SPIS)
    return (values.get(b"#global-interrupts") == pack("<I", 2)
            and values.get(b"interrupts") == fault_irqs)


def apps_candidates(nodes, ranges, compatibles, paths):
    """Adreno shares the first compatible. Never identify APPS by node order."""
    compat, entries = ref.CONTROLLERS["apps_smmu"]
    _, base, size, _ = entries[0]
    possible = []
    for path in paths:
        raw = nodes[path].get(b"reg", b"")
        reg = next(iter_unpack("<QQ", raw)) if len(raw) == 16 else None
        addr = dt.physical(nodes, ranges, path, reg) if reg else None
        if addr is None or (addr < base + size and base < addr + reg[1]):
            possible.append((path, addr, reg))
    if len(possible) != 1:
        return [p for p, _, _ in possible]
    path, addr, reg = possible[0]
    names = compatibles[path]
    if len(paths) == 1 and names == (compat,):
        # Preserve the compact declaration's tuple-only comparison when
        # the complete fault list is present. Its absent reg stays missing.
        if b"reg" not in nodes[path] and smmu_fault_list(nodes[path]):
            return [path]
    elif names != (compat, b"arm,mmu-500"):
        return []
    return [path] if reg is not None and (addr, reg[1]) == (base, size) else []


def differences(nodes, selected, compatibles):
    """Flag incompatible declarations without inferring a version or a fitted sensor."""
    issues = set()
    if any(b"samsung,s5k3l6xx" in names for names in compatibles.values()):
        issues.add("rear:legacy-s5k3l6xx")  # dts/0008 removed it, 0034 uses s5k3l6
    if len(selected["camcc"].get(b"required-opps", b"")) == 4:
        issues.add("camcc:single-required-opp")  # dts/0025 adds the MX vote
    ss = selected["camss"]
    if (b"vdda-phy-supply" in ss or b"vdda-pll-supply" in ss) and not all(
            ss.get(k.encode()) for k in ref.REQUIRED["camss"] if k.startswith("vdd-csiphy")):
        issues.add("camss:missing-paired-phy-supplies")  # dts/0024 keeps old fields too
    for side, connector in ref.CONNECTORS.items():
        active = 0
        for module, (addr, rate) in connector["modules"].items():
            paths = [p for p, names in compatibles.items() if module.encode() in names]
            if len(paths) > 1:
                issues.add(module + ":duplicate")
            for p in paths:
                v = nodes[p]
                active += declared(nodes, p)
                if b"reg" in v and v[b"reg"] != pack("<I", addr):
                    issues.add(module + ":address-or-encoding")
                if any(k in v and v[k] != pack("<I", rate)
                       for k in (b"assigned-clock-rates", b"clock-frequency")):
                    issues.add(module + ":mclk-or-encoding")
        if active > 1:
            issues.add(side + ":multiple-enabled-candidates")
    return sorted(issues)


def inspect_bindings(nodes, selected, compatibles, smmu_enabled):
    smmu, camss, tlmm = (selected[k] for k in ("apps_smmu", "camss", "tlmm"))
    mmu = unique_handle(nodes, smmu) if smmu_enabled else None
    streams = camss.get(b"iommus", b"")
    match = (mmu is not None and smmu.get(b"#iommu-cells") == pack("<I", 2)
             and len(streams) == len(ref.SIDS) * 12
             and set(iter_unpack("<4sII", streams)) == {(mmu, sid, ref.MASK) for sid in ref.SIDS})
    faults = smmu_fault_list(smmu)
    gpio = unique_handle(nodes, tlmm)
    leds = [v for p, v in nodes.items() if p[-1] == b"privacy-led"]
    led = leds[0] if len(leds) == 1 else {}
    pin = (gpio is not None and tlmm.get(b"#gpio-cells") == pack("<I", 2)
           and led.get(b"gpios") == gpio + pack("<II", 34, 0))
    indicator = unique_handle(nodes, led)
    links = {}
    for connector in ref.CONNECTORS.values():
        for module in connector["modules"]:
            paths = [p for p, names in compatibles.items() if module.encode() in names]
            sensors = [nodes[p] for p in paths]
            links[module] = dict(
                nodes=len(sensors), enabled=sum(declared(nodes, p) for p in paths),
                needs_probe=sum(v.get(b"status") == b"fail-needs-probe\0" for v in sensors),
                privacy_reference=bool(
                    indicator and len(sensors) == 1 and sensors[0].get(b"leds") == indicator
                    and sensors[0].get(b"led-names") == b"privacy\0"))
    return dict(apps_smmu=dict(sids=[hex(s) for s in ref.SIDS], mask=hex(ref.MASK),
                               iommus_match=match, global_spis=[64, 65], context_irq_entries=128,
                               level_high_list_match=faults, camera_context_bank=None),
                shared_privacy=dict(gpio=34, active_high=True, tlmm_specifier_match=pin,
                                    sensor_declarations=links))


def audit(stream):
    nodes = dt.project(stream)
    ranges = dt.windows(nodes)
    compatibles = {p: dt.strings(v.get(b"compatible")) for p, v in nodes.items()}
    controllers, selected, resources = {}, {}, {}
    for kind, (compat, entries) in ref.CONTROLLERS.items():
        paths = [p for p, names in compatibles.items() if compat in names]
        if kind == "apps_smmu":
            paths = apps_candidates(nodes, ranges, compatibles, paths)
        elif kind in ("cci1", "cci2"):
            # CCI0..3 share one compatible. A name suffix cannot identify a bus.
            paths = [p for p in paths if len(nodes[p].get(b"reg", b"")) == 16 and
                     dt.physical(nodes, ranges, p, next(iter_unpack("<QQ", nodes[p][b"reg"])))
                     == entries[0][1]]
        path = paths[0] if len(paths) == 1 else None
        values = selected[kind] = nodes.get(path, {})
        status = "ambiguous" if paths else "missing"
        if path:
            status = "declared" if declared(nodes, path) else "disabled-or-unknown"
        controllers[kind] = dict(status=status, ownership="unverified", missing_properties=[
            k for k in ref.REQUIRED[kind] if not values.get(k.encode())])
        for i, (name, base, size, spi) in enumerate(entries):
            reg = named(values, kind, b"reg", name, i)
            if isinstance(reg, tuple):
                actual = dt.physical(nodes, ranges, path, reg)
                reg = ("untranslated" if actual is None else "match" if (actual, reg[1]) ==
                       (base, size) else "mismatch")
            row = resources[name] = dict(controller=kind, pa=hex(base), size=hex(size), reg=reg,
                arm_io_covers=any(b <= base and base + size <= b + n for _, b, n in ranges))
            if spi is not None:
                flags = 4 if kind == "tlmm" else 1
                irq = named(values, kind, b"interrupts", name, i)
                if isinstance(irq, tuple):
                    irq = "match" if irq == (0, spi, flags) else "mismatch"
                row.update(spi=spi, intid=spi + 32, trigger="level-high" if flags == 4 else
                           "rising-edge", irq_tuple=irq)
    # No DT property (even a vendor assertion of ownership) can issue a runtime lease.
    return dict(board="huawei,gaokun3 / qcom,sc8280xp", physical_ready=False,
                capture_authorized=False, evidence_kind="offline-declarations",
                reference_sources=dict(ref.SOURCES),
                reference_differences=differences(nodes, selected, compatibles),
                scope="ADT declarations vs Linux reference only. No live ownership evidence.",
                missing_controllers=[k for k, v in controllers.items() if v["status"] == "missing"],
                controllers=controllers, resources=resources, connectors_reference=ref.CONNECTORS,
                bindings=inspect_bindings(nodes, selected, compatibles,
                                          controllers["apps_smmu"]["status"] == "declared"),
                unverified=["Exclusive APPS SMMU stream/context ownership, DMA isolation and fault IRQ",
                            "GIC route, exclusive INTID registration, error handling and quiescence",
                            "CAMCC, TITAN_TOP/IFE domains, MX/MMCX, shared rails and NoC votes",
                            "CCI pin ownership, fitted module identity and physical CSI links",
                            "Shared GPIO34 indicator interlock, OS authorization and signed backend",
                            "Real capture, frame completion and safe stop on physical macOS"])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("adt", help="raw little-endian Apple device tree (not an FDT or kernel)")
    parser.add_argument("--compact", action="store_true", help="single-line JSON")
    args = parser.parse_args(argv)
    try:
        with open(args.adt, "rb", buffering=0) as stream:
            result = audit(stream)
    except (ValueError, OSError, OverflowError):
        print("Cannot audit input: unreadable, malformed or unsupported Gaokun3 ADT.", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=None if args.compact else 2, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
