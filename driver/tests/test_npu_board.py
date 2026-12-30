# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Synthetic little-endian trees only. No payload or hardware dependency."""
import io
import json
from pathlib import Path
from struct import pack
import sys
import unittest
from unittest.mock import patch
from contextlib import redirect_stdout

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.npu import board


def words(*nums):
    return pack("<" + "I" * len(nums), *nums)


def reg(*nums):
    return pack("<" + "Q" * len(nums), *nums)


def strings(*names):
    return b"".join(s.encode() + b"\0" for s in names)


def node(name, props=None, children=None):
    return {"name": name, "props": props or {}, "children": children or []}


def encode(tree):
    pairs = [("name", strings(tree["name"])), *tree["props"].items()]
    raw = bytearray(words(len(pairs), len(tree["children"])))
    for key, value in pairs:
        raw += pack("<32sI", key.encode(), len(value)) + value + bytes(-len(value) % 4)
    return bytes(raw) + b"".join(map(encode, tree["children"]))


def fixture():
    """Full structural match with arbitrary test-only IDs for unresolved selectors."""
    cells = {"#address-cells": words(2), "#size-cells": words(2)}
    root = node("device-tree", {**cells, "interrupt-parent": words(1),
                                "compatible": strings("huawei,gaokun3", "qcom,sc8280xp")})
    def add(parent, name, **props):
        item = node(name, props)
        parent["children"].append(item)
        return item

    bus = add(root, "arm-io", **cells, ranges=reg(0, 0x17000000, 0x1000000))
    add(bus, "intc", compatible=strings("arm,gic-v3"), phandle=words(1),
        reg=reg(0xa00000, 0x10000, 0xa60000, 0x100000),
        **{"#interrupt-cells": words(3), "interrupt-controller": b""})
    add(root, "ipcc", compatible=strings("qcom,sc8280xp-ipcc", "qcom,ipcc"),
        phandle=words(2), reg=reg(0x408000, 0x1000), interrupts=words(0, 229, 4),
        **{"#interrupt-cells": words(3), "#mbox-cells": words(2), "interrupt-controller": b""})
    add(root, "smmu", compatible=strings("qcom,sc8280xp-smmu-500", "arm,mmu-500"),
        reg=reg(0x15000000, 0x100000), **{"AAPL,phandle": words(3), "#iommu-cells": words(2)})
    add(root, "mutex", compatible=strings("qcom,tcsr-mutex"), phandle=words(4),
        reg=reg(0x1f40000, 0x20000), **{"#hwlock-cells": words(1)})
    reserved = add(root, "reserved-memory", **cells, ranges=b"")
    add(reserved, "pil", phandle=words(5), reg=reg(0x8a100000, 0x1e00000), **{"no-map": b""})
    add(reserved, "smem", compatible=strings("qcom,smem"), reg=reg(0x80900000, 0x200000),
        hwlocks=words(4, 3), **{"no-map": b""})
    add(root, "xo-board", compatible=strings("fixed-clock"), phandle=words(6),
        **{"#clock-cells": words(0), "clock-frequency": words(38400000)})
    add(root, "rpmhcc", compatible=strings("qcom,sc8280xp-rpmh-clk"), phandle=words(7),
        clocks=words(6), **{"clock-names": strings("xo"), "#clock-cells": words(1)})
    add(root, "rpmhpd", compatible=strings("qcom,sc8280xp-rpmhpd"), phandle=words(8),
        **{"#power-domain-cells": words(1)})
    add(root, "nspa", compatible=strings("qcom,sc8280xp-nspa-noc"), phandle=words(11),
        **{"#interconnect-cells": words(2)})
    add(root, "mc", compatible=strings("qcom,sc8280xp-mc-virt"), phandle=words(12),
        **{"#interconnect-cells": words(2)})
    smp = add(root, "smp2p", compatible=strings("qcom,smp2p"), mboxes=words(2, 91, 2),
              **{"qcom,local-pid": words(0), "qcom,remote-pid": words(5), "qcom,smem": words(94, 432),
                 "interrupts-extended": words(2, 91, 2, 1)})
    add(smp, "slave-kernel", phandle=words(9), **{"qcom,entry-name": strings("slave-kernel"),
        "#interrupt-cells": words(2), "interrupt-controller": b""})
    add(smp, "master-kernel", phandle=words(10), **{"qcom,entry-name": strings("master-kernel"),
        "#qcom,smem-state-cells": words(1)})
    nsp = add(root, "remoteproc", compatible=strings("qcom,sc8280xp-nsp0-pas"),
              reg=reg(0x1b300000, 0x10000), clocks=words(7, 92), interconnects=words(11, 93, 0, 12, 95, 0),
              **{"firmware-name": strings("qcom/sc8280xp/HUAWEI/gaokun3/qccdsp8280.mbn"),
                 "qcom,broken-reset": b"", "memory-region": words(5), "clock-names": strings("xo"),
                 "power-domains": words(8, 94), "power-domain-names": strings("nsp"),
                 "interrupt-names": strings("wdog", "fatal", "ready", "handover", "stop-ack"),
                 "interrupts-extended": words(1, 0, 578, 1, 9, 0, 1, 9, 1, 1, 9, 2, 1, 9, 3, 1),
                 "qcom,smem-states": words(10, 0), "qcom,smem-state-names": strings("stop")})
    edge = add(nsp, "glink-edge", label=strings("nsp0"), mboxes=words(2, 91, 0),
               **{"qcom,remote-pid": words(5), "interrupts-extended": words(2, 91, 0, 1)})
    rpc = add(edge, "fastrpc", compatible=strings("qcom,fastrpc"), label=strings("cdsp"),
              **{"qcom,glink-channels": strings("fastrpcglink-apps-dsp"),
                 "#address-cells": words(1), "#size-cells": words(0)})
    for i in range(1, 9):
        add(rpc, f"compute-cb@{i}", compatible=strings("qcom,fastrpc-compute-cb"),
            reg=words(i), iommus=words(3, 0x3180 + i, 0x420))
    return root


def find(tree, name):
    if tree["name"] == name:
        return tree
    for child in tree["children"]:
        result = find(child, name)
        if result:
            return result


def inspect(tree):
    result = board.audit(io.BytesIO(encode(tree)))
    assert result["physical_ready"] is False and result["ownership"] == "unverified"
    return result["adt"]


class InventoryTests(unittest.TestCase):
    def test_ordinary_match_never_grants_ownership(self):
        result = inspect(fixture())
        self.assertEqual(result["matched_ordinary_reg"], list(range(1, 9)))
        self.assertEqual(result["gaps"], [])

    def test_missing_all(self):
        tree = fixture()
        tree["children"] = []
        tree["props"]["compatible"] = b"K114cAP\0" + tree["props"]["compatible"]
        result = inspect(tree)
        self.assertEqual(set(result["regions"].values()), {"missing"})
        self.assertFalse(any(result["checks"].values()))
        self.assertFalse(result["matched_ordinary_reg"])

    def test_other_or_mixed_platform(self):
        for ids in [("qcom,x1e80100",), ("huawei,gaokun3", "qcom,sc8280xp", "qcom,x1e80100"),
                    ("huawei,gaokun3",), ("qcom,x1e80100", "huawei,gaokun3", "qcom,sc8280xp")]:
            with self.subTest(ids=ids), self.assertRaises(ValueError):
                tree = fixture()
                tree["props"]["compatible"] = strings(*ids)
                inspect(tree)

    def test_wrong_controller_domain_pid_or_provider(self):
        for name, key, value in [
            ("remoteproc", "compatible", strings("qcom,sc8280xp-nsp1-pas")),
            ("remoteproc", "compatible", strings("qcom,x1e80100-cdsp-pas", "qcom,sc8280xp-nsp0-pas")),
            ("remoteproc", "reg", reg(0x21300000, 0x10000)),
            ("glink-edge", "qcom,remote-pid", words(2)),
            ("fastrpc", "label", strings("slpi")),
            ("remoteproc", "status", strings("disabled")),
            ("smmu", "#iommu-cells", words(1)),
            ("smmu", "phandle", words(7)),
            ("ipcc", "phandle", words(3)),
        ]:
            with self.subTest(name=name, key=key):
                tree = fixture()
                find(tree, name)["props"][key] = value
                self.assertEqual(inspect(tree)["matched_ordinary_reg"], [])

    def test_wrong_context_and_mask_and_duplicate(self):
        for key, value in [("iommus", words(3, 0x521, 0x420)), ("iommus", words(3, 0x3184, 0)),
                           ("reg", words(0)), ("iommus", words(2, 0x3184, 0x420))]:
            tree = fixture()
            find(tree, "compute-cb@4")["props"][key] = value
            self.assertEqual(inspect(tree)["matched_ordinary_reg"], [1, 2, 3, 5, 6, 7, 8])
        tree = fixture()
        find(tree, "fastrpc")["children"].append(node("other", {"reg": words(4)}))
        self.assertNotIn(4, inspect(tree)["matched_ordinary_reg"])

    def test_irq_clock_memory_and_firmware_mismatch(self):
        for name, prop, data, check in [
            ("ipcc", "interrupts", words(0, 261, 4), "ipcc_irq"),
            ("ipcc", "interrupts", words(0, 229, 1), "ipcc_irq"),
            ("remoteproc", "interrupts-extended", words(1, 0, 610, 1), "watchdog_irq"),
            ("remoteproc", "interrupt-names", strings("wdog", "ready", "fatal"), "smp2p_irqs"),
            ("remoteproc", "firmware-name", strings("other"), "firmware_name"),
            ("xo-board", "clock-frequency", words(19200000), "xo_provider_and_input_only"),
            ("nspa", "compatible", strings("qcom,sc8280xp-nspb-noc"), "interconnect_providers_only"),
            ("pil", "reg", reg(0x8c600000, 0x1e00000), "pil_region"),
            ("smp2p", "qcom,smem", words(443, 429), "smp2p_ids"),
            ("glink-edge", "mboxes", words(2, 92, 0), "ipcc_signal_pair_only"),
        ]:
            with self.subTest(name=name, prop=prop):
                tree = fixture()
                find(tree, name)["props"][prop] = data
                self.assertFalse(inspect(tree)["checks"][check])

    def test_ambiguous_ranges_and_nodes(self):
        tree = fixture()
        find(tree, "arm-io")["props"]["ranges"] += reg(0xa00001, 0x4000, 4)
        self.assertNotEqual(inspect(tree)["regions"]["gic"], "match")
        tree = fixture()
        tree["children"].append(node("other", dict(find(tree, "remoteproc")["props"])))
        self.assertEqual(inspect(tree)["regions"]["nsp0"], "ambiguous-or-mixed")

    def test_no_private_reads_or_echo(self):
        secret = b"DO-NOT-EMIT"
        class Guard(io.BytesIO):
            def read(self, n=-1):
                data = super().read(n)
                if secret in data:
                    raise AssertionError("private value read")
                return data
        tree = fixture()
        tree["props"]["serial-number"] = secret
        for name in ["chosen", "nvram", "options", "memory-map"]:
            tree["children"].append(node(name, {"reg": secret}, [node("child", {"compatible": secret})]))
        result = board.audit(Guard(encode(tree)))
        self.assertNotIn(secret.decode(), json.dumps(result))
        find(tree, "remoteproc")["props"]["firmware-name"] = secret
        self.assertNotIn(secret.decode(), json.dumps(board.audit(io.BytesIO(encode(tree)))))

    def test_truncated_oversize_and_duplicate_keys(self):
        small = encode(node("device-tree", {"compatible": strings("huawei,gaokun3", "qcom,sc8280xp")}))
        for end in range(len(small)):
            with self.assertRaises(ValueError):
                board.audit(io.BytesIO(small[:end]))
        for data in (small + b"\0", words(4097, 0), words(1, 8192),
                     small.replace(b"compatible", b"name" + bytes(6))):
            with self.assertRaises(ValueError):
                board.audit(io.BytesIO(data))

    def test_cli_sanitizes_unavailable_and_wrong_input(self):
        for error in (OSError("DO-NOT-EMIT"), ValueError("DO-NOT-EMIT")):
            output = io.StringIO()
            with patch.object(Path, "open", side_effect=error), patch.object(sys, "argv", ["board.py"]), \
                    redirect_stdout(output):
                self.assertEqual(board.main(), 2)
            self.assertFalse(json.loads(output.getvalue())["physical_ready"])
            self.assertNotIn("DO-NOT-EMIT", output.getvalue())


if __name__ == "__main__":
    unittest.main()
