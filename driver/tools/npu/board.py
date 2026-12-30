#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline Gaokun3 NSP0 inventory. No firmware, boot or device operations."""
import argparse
import json
from pathlib import Path
from struct import iter_unpack, pack

if __package__:
    from . import adt
else:
    import adt


PAYLOAD = Path("internal256/GK3256/ESP/EFI/UniXNU/Payloads/kernel-d31.macho.adt")
FW = "qcom/sc8280xp/HUAWEI/gaokun3/qccdsp8280.mbn"
CHANNEL = "fastrpcglink-apps-dsp"
# lab/uart/sc8280xp.dtsi and refs/linux-gaokun/dts/sc8280xp-huawei-gaokun3.dts.
# Keep the FastRPC reg distinct from the full IOMMU stream identifier.
APPLICATIONS = tuple((i, 0x3180 + i, 0x0420) for i in range(1, 9))
REGIONS = {
    "nsp0": ((b"qcom,sc8280xp-nsp0-pas",), ((0x1B300000, 0x10000),)),
    "ipcc": ((b"qcom,sc8280xp-ipcc", b"qcom,ipcc"), ((0x408000, 0x1000),)),
    "smmu": ((b"qcom,sc8280xp-smmu-500", b"arm,mmu-500"), ((0x15000000, 0x100000),)),
    "gic": ((b"arm,gic-v3",), ((0x17A00000, 0x10000), (0x17A60000, 0x100000))),
    "smem": ((b"qcom,smem",), ((0x80900000, 0x200000),)),
    "mutex": ((b"qcom,tcsr-mutex",), ((0x01F40000, 0x20000),)),
}
CARVEOUT = ((0x8A100000, 0x1E00000),)
UNRESOLVED_IDS = ("IPCC_CLIENT_CDSP", "RPMH_CXO_CLK", "SC8280XP_NSP",
                  "MASTER_CDSP_PROC", "SLAVE_EBI1")
# Both Gaokun3 Linux 7.4.0-2 DTBs use this named layout. These selectors
# identify a reference declaration only, not the active platform's binding IDs.
LINUX_POWER = {b"nsp": 13, b"cx": 0, b"mxc": 12}
SMP_IRQS = (b"fatal", b"ready", b"handover", b"stop-ack")


def blocked():
    """These decisions cannot be changed by any property in a declaration."""
    return {
        "physical_ready": False, "enable_allowed": False, "ownership": "unverified",
        "usable_sessions": [],
        "unresolved_binding_ids": list(UNRESOLVED_IDS),
        "runtime_evidence": {
            "firmware_identity": "unverified", "firmware_running": "unverified",
            "ready_state": "unverified", "reserved_memory": "unverified",
            "irq_dispatch": "unverified", "clock_power_interconnect": "unverified",
            "smem_glink": "unverified", "isolated_dma": "unverified",
            "ordinary_endpoint": "unverified",
        },
    }


def cells(*values):
    return pack("<" + "I" * len(values), *values)


def string(value):
    return value.encode("ascii") + b"\0"


def expected():
    return {
        "platform": "huawei,gaokun3 / qcom,sc8280xp",
        "regions_pa_size": {k: [[hex(a), hex(n)] for a, n in regs]
                            for k, (_, regs) in REGIONS.items()},
        "nsp0_compatible": "qcom,sc8280xp-nsp0-pas",
        "firmware_name": FW,
        "pil_nsp0_mem_no_map": [hex(v) for v in CARVEOUT[0]],
        "linux_el2_overlay": "qcom,broken-reset; attach only to pre-running NSP0",
        "watchdog": {"spi": 578, "intid": 610, "trigger": "rising"},
        "ipcc": {"spi": 229, "intid": 261, "trigger": "level-high",
                 "client": "IPCC_CLIENT_CDSP", "glink_qmp": 0, "smp2p": 2},
        "smp2p": {"local_pid": 0, "remote_pid": 5, "smem_in": 94, "smem_out": 432,
                  "slave_rising_bits": {"fatal": 0, "ready": 1, "handover": 2, "stop-ack": 3},
                  "master_stop_bit": 0, "smem_hwlock": 3},
        "xo": {"clock": "rpmhcc RPMH_CXO_CLK", "board_input_hz": 38400000},
        "power": "rpmhpd SC8280XP_NSP",
        "interconnect": "nspa_noc MASTER_CDSP_PROC 0 -> mc_virt SLAVE_EBI1 0",
        "glink": {"edge": "nsp0", "remote_pid": 5, "domain": "cdsp", "channel": CHANNEL},
        "ordinary_applications": [{"reg": reg, "apps_smmu_sid": hex(sid), "mask": f"0x{mask:04x}"}
                                  for reg, sid, mask in APPLICATIONS],
    }


class Inventory:
    def __init__(self, nodes):
        self.nodes = nodes
        self.compat = {p: adt.strings(v.get(b"compatible")) for p, v in nodes.items()}
        self.handles = {}
        for p, v in nodes.items():
            for k in (b"phandle", b"AAPL,phandle"):
                if k in v:
                    self.handles.setdefault(v[k], set()).add(p)

    def enabled(self, path):
        return path is not None and all(
            self.nodes[path[:n]].get(b"status", b"okay\0") in (b"okay\0", b"ok\0")
            for n in range(1, len(path) + 1))

    def unique(self, candidates):
        paths = list(candidates)
        return paths[0] if len(paths) == 1 and self.enabled(paths[0]) else None

    def child(self, parent, name):
        if parent is not None:
            path = parent + (name,)
            if path in self.nodes and self.enabled(path):
                return path
        return None

    def handle(self, path):
        values = self.nodes.get(path, {})
        keys = {values[k] for k in (b"phandle", b"AAPL,phandle") if k in values}
        if len(keys) == 1:
            raw, = keys
            if len(raw) == 4 and raw not in (cells(0), cells(0xffffffff)) and self.handles[raw] == {path}:
                return raw
        return None

    def region(self, kind):
        compatible, regs = REGIONS[kind]
        hits = [p for p, names in self.compat.items() if compatible[0] in names]
        if kind == "smmu" and len(hits) > 1:
            # APPS and Adreno share the first compatible. Only discard a
            # provider with one well-formed span provably disjoint from APPS.
            base, size = regs[0]

            def possible(path):
                spans = adt.registers(self.nodes, path)
                if len(spans) != 1:
                    return True
                addr, length = spans[0]
                return addr < base + size and base < addr + length

            hits = [p for p in hits if possible(p)]
        if not hits:
            return None, "missing"
        if len(hits) != 1 or self.compat[hits[0]] != compatible:
            return None, "ambiguous-or-mixed"
        path, = hits
        if not self.enabled(path):
            return None, "disabled"
        if adt.registers(self.nodes, path) != regs:
            return None, "unresolved-or-wrong-reg"
        return path, "match"

    def specifier(self, values, prop, provider, width):
        """Check the provider and width only. Numeric binding IDs remain unresolved."""
        raw = values.get(prop, b"")
        return (len(raw) == 8 and self.handle(provider) == raw[:4]
                and self.nodes[provider].get(width) == cells(1))

    def power_provider(self, values, domain):
        names = adt.strings(values.get(b"power-domain-names"))
        if names == (b"nsp",):
            # The older sc8280xp.dtsi only establishes the provider and width.
            return self.specifier(values, b"power-domains", domain, b"#power-domain-cells")
        raw = values.get(b"power-domains", b"")
        handle = self.handle(domain)
        if (handle is None or self.nodes[domain].get(b"#power-domain-cells") != cells(1)
                or len(names) != len(LINUX_POWER) or set(names) != LINUX_POWER.keys()
                or len(raw) != 8 * len(names)):
            return False
        return all(provider == handle and selector == LINUX_POWER[name]
                   for name, (provider, selector) in zip(names, iter_unpack("<4sI", raw)))

    def context_conflict(self, cb, reg, handle, sid, mask):
        """Reject duplicate session numbers and overlapping sibling stream matches.

        Only compare against the eight ordinary reference tuples. No other
        declaration can add a session or substitute for a missing one.
        """
        for path, data in self.nodes.items():
            if path == cb or path[:-1] != cb[:-1]:
                continue
            if data.get(b"reg") == cells(reg):
                return True
            raw = data.get(b"iommus", b"")
            if not raw or (len(raw) == 12 and raw[:4] != handle):
                continue
            if len(raw) % 12:
                return True
            for provider, other_sid, other_mask in iter_unpack("<4sII", raw):
                if provider != handle:
                    # Only step past an independently resolved two-cell
                    # provider. A later tuple can still alias the APPS SID.
                    other = self.unique(self.handles.get(provider, ()))
                    if (self.handle(other) != provider
                            or self.nodes[other].get(b"#iommu-cells") != cells(2)):
                        return True
                elif not ((sid ^ other_sid) & ~(mask | other_mask)):
                    return True
        return False

    def bindings(self, paths):
        nsp = paths["nsp0"]
        v = self.nodes.get(nsp, {})
        edge = self.child(nsp, b"glink-edge")
        e = self.nodes.get(edge, {})
        rpc = self.child(edge, b"fastrpc")
        r = self.nodes.get(rpc, {})
        checks = {
            "firmware_name": v.get(b"firmware-name") == string(FW),
            "broken_reset_flag": v.get(b"qcom,broken-reset") == b"",
            "glink_edge": e.get(b"label") == b"nsp0\0" and e.get(b"qcom,remote-pid") == cells(5),
            "fastrpc_endpoint": (
                self.compat.get(rpc) == (b"qcom,fastrpc",) and r.get(b"label") == b"cdsp\0"
                and r.get(b"qcom,glink-channels") == string(CHANNEL)
                and r.get(b"#address-cells") == cells(1) and r.get(b"#size-cells") == cells(0)),
        }
        smmu = paths["smmu"]
        handle = self.handle(smmu)
        contexts = []
        for reg, sid, mask in APPLICATIONS:
            cb = self.child(rpc, f"compute-cb@{reg}".encode())
            data = self.nodes.get(cb, {})
            matched = (checks["glink_edge"] and checks["fastrpc_endpoint"] and handle is not None
                       and self.nodes[smmu].get(b"#iommu-cells") == cells(2)
                       and self.compat.get(cb) == (b"qcom,fastrpc-compute-cb",)
                       and data.get(b"reg") == cells(reg)
                       and data.get(b"iommus") == handle + cells(sid, mask)
                       and not self.context_conflict(cb, reg, handle, sid, mask))
            if matched:
                contexts.append(reg)

        def provider(name):
            return self.unique(p for p, names in self.compat.items() if names == (name,))

        rpmh = provider(b"qcom,sc8280xp-rpmh-clk")
        domain = provider(b"qcom,sc8280xp-rpmhpd")
        xo = self.unique(p for p, names in self.compat.items() if names == (b"fixed-clock",)
                         and self.nodes[p].get(b"clock-frequency") == cells(38400000))
        checks["xo_provider_and_input_only"] = (
            v.get(b"clock-names") == b"xo\0" and self.specifier(v, b"clocks", rpmh, b"#clock-cells")
            and self.nodes[rpmh].get(b"clock-names") == b"xo\0" and self.handle(xo) is not None
            and self.nodes[rpmh].get(b"clocks") == self.handle(xo)
            and self.nodes[xo].get(b"#clock-cells") == cells(0))
        checks["nsp_power_provider_only"] = self.power_provider(v, domain)
        nspa = provider(b"qcom,sc8280xp-nspa-noc")
        mc = provider(b"qcom,sc8280xp-mc-virt")
        icc = v.get(b"interconnects", b"")
        checks["interconnect_providers_only"] = (
            len(icc) == 24 and icc[:4] == self.handle(nspa) and icc[12:16] == self.handle(mc)
            and icc[8:12] == icc[20:] == cells(0)
            and self.nodes[nspa].get(b"#interconnect-cells") == cells(2)
            and self.nodes[mc].get(b"#interconnect-cells") == cells(2))
        mem = self.unique(p for p, data in self.nodes.items() if p[:-1] == adt.RESERVED
                          and adt.registers(self.nodes, p) == CARVEOUT and data.get(b"no-map") == b"")
        checks["pil_region"] = (self.handle(mem) is not None
                                and v.get(b"memory-region") == self.handle(mem))
        mutex = self.handle(paths["mutex"])
        smem = self.nodes.get(paths["smem"], {})
        checks["smem_hwlock"] = (mutex is not None and smem.get(b"no-map") == b""
                                 and self.nodes[paths["mutex"]].get(b"#hwlock-cells") == cells(1)
                                 and smem.get(b"hwlocks") == mutex + cells(3))
        checks.update(self.interrupts(paths, v, e))
        return checks, contexts

    @staticmethod
    def named_irqs(values, gic, slave):
        """Split interrupts-extended by provider width, then join by name."""
        names = adt.strings(values.get(b"interrupt-names"))
        raw = values.get(b"interrupts-extended", b"")
        if (not gic or not slave or len(raw) != 16 + 12 * len(SMP_IRQS)
                or len(names) != 1 + len(SMP_IRQS)
                or set(names) != {b"wdog", *SMP_IRQS} or b"interrupts" in values):
            return {}
        widths = {gic: 16, slave: 12}
        result = {}
        for name in names:
            size = widths.get(raw[:4])
            if size is None or len(raw) < size:
                return {}
            result[name], raw = raw[:size], raw[size:]
        return {} if raw else result

    def interrupts(self, paths, v, edge):
        gic = self.handle(paths["gic"])
        ipcc = self.nodes.get(paths["ipcc"], {})
        parent = next((self.nodes[p].get(b"interrupt-parent") for p in
                       (paths["ipcc"], adt.BUS, adt.ROOT) if p in self.nodes
                       and paths["ipcc"] and paths["ipcc"][:len(p)] == p
                       and b"interrupt-parent" in self.nodes[p]), None)
        gic_ok = (gic is not None and self.nodes[paths["gic"]].get(b"#interrupt-cells") == cells(3)
                  and self.nodes[paths["gic"]].get(b"interrupt-controller") == b"")
        smp = self.unique(p for p, names in self.compat.items() if names == (b"qcom,smp2p",)
                          and self.nodes[p].get(b"qcom,remote-pid") == cells(5))
        data = self.nodes.get(smp, {})
        incoming = self.child(smp, b"slave-kernel")
        outgoing = self.child(smp, b"master-kernel")
        slave, master = self.handle(incoming), self.handle(outgoing)
        smp_ok = data.get(b"qcom,local-pid") == cells(0) and data.get(b"qcom,smem") == cells(94, 432)
        slave_ok = (slave is not None and self.nodes[incoming].get(b"#interrupt-cells") == cells(2)
                    and self.nodes[incoming].get(b"interrupt-controller") == b"")
        irqs = self.named_irqs(v, gic if gic_ok else None, slave if slave_ok else None)
        ipcc_handle = self.handle(paths["ipcc"])

        def route(node, signal):
            box = node.get(b"mboxes", b"")
            # AOP and LPASS (QcomScm.h), SLPI (GaokunSlpi.cpp). Excluding
            # known other clients does not establish the missing CDSP ID.
            return (len(box) == 12 and box[:4] == ipcc_handle and box[8:] == cells(signal)
                    and box[4:8] not in (cells(0), cells(3), cells(4), cells(0xffffffff))
                    and node.get(b"interrupts-extended") == box + cells(1)
                    and ipcc.get(b"#mbox-cells") == cells(2)
                    and ipcc.get(b"#interrupt-cells") == cells(3)
                    and ipcc.get(b"interrupt-controller") == b"")

        return {
            "ipcc_irq": (gic_ok and parent == gic and ipcc.get(b"interrupts") == cells(0, 229, 4)
                         and b"interrupts-extended" not in ipcc),
            "watchdog_irq": (gic_ok and irqs.get(b"wdog") == gic + cells(0, 578, 1)),
            "smp2p_ids": smp_ok,
            "smp2p_irqs": (smp_ok and slave_ok
                           and self.nodes[incoming].get(b"qcom,entry-name") == b"slave-kernel\0"
                           and all(irqs.get(name) == slave + cells(i, 1)
                                   for i, name in enumerate(SMP_IRQS))),
            "smp2p_stop": (smp_ok and master is not None and v.get(b"qcom,smem-states") == master + cells(0)
                           and self.nodes[outgoing].get(b"qcom,entry-name") == b"master-kernel\0"
                           and self.nodes[outgoing].get(b"#qcom,smem-state-cells") == cells(1)
                           and v.get(b"qcom,smem-state-names") == b"stop\0"),
            "ipcc_signal_pair_only": (smp_ok and route(data, 2) and route(edge, 0)
                                      and data[b"mboxes"][4:8] == edge[b"mboxes"][4:8]),
        }


def audit(stream):
    tree = Inventory(adt.project(stream))
    paths, states = {}, {}
    for kind in REGIONS:
        paths[kind], states[kind] = tree.region(kind)
    checks, contexts = tree.bindings(paths)
    gaps = [k for k, state in states.items() if state != "match"]
    gaps.extend(k for k, ok in checks.items() if not ok)
    if len(contexts) != len(APPLICATIONS):
        gaps.append("ordinary_application_bindings")
    return {
        "schema": 1, "audit": "complete", **blocked(),
        "linux_reference": expected(),
        "adt": {"regions": states, "checks": checks, "matched_ordinary_reg": contexts, "gaps": gaps},
        "xnu_source_review": {
            "board_dts": "GICv3 declared; no NSP0 or CDSP FastRPC declaration found",
            "ipcc": "GaokunQcomBus dispatches SPI 229; native GaokunAdsp also has a direct attach path",
            "fastrpc": "GaokunSlpi uses the same channel for SLPI SID 0x0521 only",
            "smmu": "GaokunUsbXhci shared identity bank is not CDSP isolation evidence",
        },
        "required_evidence": [
            "Confirm pre-running NSP0 firmware identity, reserved memory and live ready state under this boot flow.",
            "Verify CDSP IPCC client and RPMh/ICC specifiers against matching binding headers; PID is not a client ID.",
            "Establish shared IRQ dispatch, clock, power, interconnect, SMEM and GLINK ownership in the active kernel.",
            "Confirm isolated ordinary SID and mask ownership, DMA lifetime and teardown before any FastRPC use.",
            "Require an independently verified ordinary CDSP endpoint and recovery policy. No reset or load here.",
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("adt", type=Path, nargs="?", default=PAYLOAD, help="original Apple DT")
    parser.add_argument("--compact", action="store_true", help="emit one JSON line")
    args = parser.parse_args()
    try:
        with args.adt.open("rb") as stream:
            result = audit(stream)
    except (OSError, ValueError):
        print(json.dumps({"audit": "invalid-or-unavailable", **blocked()}))
        return 2
    print(json.dumps(result, indent=None if args.compact else 2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
