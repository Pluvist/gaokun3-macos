# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Synthetic declarations only. No firmware, reference checkout or hardware."""
import io
import unittest

from test_npu_board import board, encode, find, fixture, node, reg, strings, words


def dual():
    tree = fixture()
    tree["children"].insert(0, node("other", {
        "compatible": strings("qcom,sc8280xp-smmu-500", "qcom,adreno-smmu",
                              "qcom,smmu-500", "arm,mmu-500"),
        "reg": reg(0x3da0000, 0x20000), "phandle": words(33), "#iommu-cells": words(2)}))
    return tree


class Providers(unittest.TestCase):
    def audit(self, tree):
        result = board.audit(io.BytesIO(encode(tree)))
        self.assertIs(result["enable_allowed"], False)
        self.assertIs(result["physical_ready"], False)
        self.assertEqual(result["usable_sessions"], [])
        self.assertEqual(result["ownership"], "unverified")
        self.assertIn("SC8280XP_NSP", result["unresolved_binding_ids"])
        return result["adt"]

    def test_dual_smmu_disjoint_and_wrong_consumer(self):
        tree = dual()
        self.assertEqual(self.audit(tree)["gaps"], [])
        find(tree, "other")["props"]["compatible"] = find(tree, "smmu")["props"]["compatible"]
        tree["children"].reverse()
        self.assertEqual(self.audit(tree)["matched_ordinary_reg"], list(range(1, 9)))
        find(tree, "compute-cb@2")["props"]["iommus"] = words(33, 0x3182, 0x420)
        self.assertEqual(self.audit(tree)["matched_ordinary_reg"], [1, 3, 4, 5, 6, 7, 8])

    def test_ambiguous_or_wrong_provider(self):
        for name, prop, value in (
                ("other", "reg", reg(0x15000000, 0x100000)), ("other", "reg", reg(0x14ffffff, 2)),
                ("other", "reg", reg(0x3da0000, 0x20000, 0x4000000, 0x1000)),
                ("other", "reg", b""), ("smmu", "reg", reg(0x15000000, 0x1000)),
                ("smmu", "reg", reg(0x15001000, 0x100000)), ("smmu", "phandle", words(33)),
                ("other", "phandle", words(3)), ("other", "AAPL,phandle", words(3)),
                ("device-tree", "phandle", words(3)), ("smmu", "status", strings("disabled"))):
            with self.subTest(name=name, prop=prop, value=value):
                tree = dual()
                find(tree, name)["props"][prop] = value
                self.assertEqual(self.audit(tree)["matched_ordinary_reg"], [])

    def test_mixed_sibling_alias_after_gpu(self):
        tree = dual()
        gpu, alias = words(33, 0x3181, 0), words(3, 0x3181 ^ 0x20, 0)
        extra = node("other-consumer")
        find(tree, "fastrpc")["children"].append(extra)
        for raw in (gpu + alias, alias + gpu):
            extra["props"]["iommus"] = raw
            self.assertEqual(self.audit(tree)["matched_ordinary_reg"], list(range(2, 9)))
        find(tree, "other")["props"]["#iommu-cells"] = words(1)
        self.assertEqual(self.audit(tree)["matched_ordinary_reg"], [])

    def test_named_domains_and_interrupts(self):
        tree = dual()
        v = find(tree, "remoteproc")["props"]
        v["power-domain-names"] = strings("cx", "mxc", "nsp")
        v["power-domains"] = words(8, 0, 8, 12, 8, 13)
        raw = v["interrupts-extended"]
        v["interrupt-names"] = strings("fatal", "ready", "handover", "stop-ack", "wdog")
        v["interrupts-extended"] = raw[16:] + raw[:16]
        self.assertEqual(self.audit(tree)["gaps"], [])
        for key, bad, check in (
                ("power-domains", words(8, 12, 8, 0, 8, 13), "nsp_power_provider_only"),
                ("power-domains", words(8, 0, 33, 12, 8, 13), "nsp_power_provider_only"),
                ("power-domain-names", strings("cx", "cx", "nsp"), "nsp_power_provider_only"),
                ("interrupt-names", strings("ready", "fatal", "handover", "stop-ack", "wdog"), "smp2p_irqs"),
                ("interrupts-extended", v["interrupts-extended"] + words(0), "watchdog_irq")):
            with self.subTest(key=key, bad=bad):
                old, v[key] = v[key], bad
                self.assertFalse(self.audit(tree)["checks"][check])
                v[key] = old
