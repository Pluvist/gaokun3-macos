# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Synthetic APPS and Adreno SMMUs. No reference checkout or camera access."""
from struct import pack
import unittest

from test_camera_board import ROOT, WIDTHS, cells, check, node


class Providers(unittest.TestCase):
    def setUp(self):
        self.apps = {"compatible": b"qcom,sc8280xp-smmu-500\0arm,mmu-500\0",
                     "reg": pack("<QQ", 0x15000000, 0x100000),
                     "phandle": cells(7), "#iommu-cells": cells(2)}
        self.gpu = {"compatible": b"qcom,sc8280xp-smmu-500\0qcom,adreno-smmu\0qcom,smmu-500\0arm,mmu-500\0",
                    "reg": pack("<QQ", 0x3da0000, 0x20000),
                    "phandle": cells(8), "#iommu-cells": cells(2)}

    def matches(self, providers, handle=7, **root):
        ss = node("camss", {"compatible": b"qcom,sc8280xp-camss\0",
                            "iommus": b"".join(cells(handle, base + offset, 0x4e0)
                                               for base in (0x2000, 0x2400)
                                               for offset in range(0, 0x100, 0x20))})
        result = check(node("device-tree", {**ROOT, **root}, [ss, *providers]))
        self.assertIs(result["capture_authorized"], False)
        self.assertIs(result["physical_ready"], False)
        smmu = result["bindings"]["apps_smmu"]
        self.assertIsNone(smmu["camera_context_bank"])
        return smmu["iommus_match"]

    def test_same_compatible_and_wrong_reference(self):
        a, g = node("a", self.apps), node("g", self.gpu)
        self.assertTrue(self.matches([g, a]))
        self.assertFalse(self.matches([a, g], 8))
        self.assertFalse(self.matches([g], 8))
        self.gpu["compatible"] = self.apps["compatible"]
        self.assertTrue(self.matches([a, node("g", self.gpu)]))
        self.assertFalse(self.matches([a, g], **{"AAPL,phandle": cells(7)}))

    def test_ambiguous_or_wrong_provider(self):
        for which, key, bad in (
                ("gpu", "reg", self.apps["reg"]), ("gpu", "reg", pack("<QQ", 0x14ffffff, 2)),
                ("gpu", "reg", b""), ("gpu", "phandle", cells(7)), ("gpu", "AAPL,phandle", cells(7)),
                ("apps", "reg", pack("<QQ", 0x15000000, 0x1000)), ("apps", "reg", self.gpu["reg"]),
                ("apps", "compatible", self.gpu["compatible"]), ("apps", "AAPL,phandle", cells(8)),
                ("apps", "#iommu-cells", cells(1)), ("apps", "status", b"disabled\0")):
            with self.subTest(which=which, key=key, bad=bad):
                props = {"gpu": self.gpu.copy(), "apps": self.apps.copy()}
                props[which][key] = bad
                self.assertFalse(self.matches([node(k, v) for k, v in props.items()]))

    def test_partial_window_overlap_and_duplicate_alias(self):
        self.apps["reg"] = pack("<QQ", 0, 0x100000)
        self.apps["AAPL,phandle"] = cells(7)
        windows = pack("<QQQ", 0, 0x15000000, 0x100000)
        for extra in (b"", pack("<QQQ", 1, 0x9000, 4)):
            bus = node("arm-io", dict(WIDTHS, ranges=windows + extra), [node("a", self.apps)])
            self.assertEqual(self.matches([bus, node("g", self.gpu)]), not extra)
