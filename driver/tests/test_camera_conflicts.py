# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Declarations can disagree or match exactly. Neither grants ownership."""
from struct import pack
import unittest

from test_camera_board import board, cells, check, node, tree


def sensor(name, chip, addr, rate, status=b"okay\0"):
    return node(name, {"compatible": chip.encode() + b"\0", "reg": cells(addr),
                       "assigned-clock-rates": cells(rate), "status": status,
                       "leds": cells(73), "led-names": b"privacy\0"})


def inventory():
    # Satisfy every static check, including all named blocks, SIDs and fault IRQs.
    # Fake ownership flags deliberately resemble platform assertions. They must
    # remain inert. Supply/clock phandles here only satisfy the presence check.
    result = []
    for kind, (compat, blocks) in board.ref.CONTROLLERS.items():
        props = {k: cells(1) for k in board.ref.REQUIRED[kind]}
        props.update({"compatible": compat + b"\0", "owner": b"camera\0",
                      "capture-authorized": cells(1), "physical-ready": cells(1),
                      "reg": b"".join(pack("<QQ", a, n) for _, a, n, _ in blocks)})
        if kind == "gic":
            props["#interrupt-cells"] = cells(3)
        if kind == "camcc":
            props["required-opps"] = cells(1, 2)
        if kind == "tlmm":
            props.update({"#gpio-cells": cells(2), "phandle": cells(72)})
        if kind == "apps_smmu":
            props.update({"#iommu-cells": cells(2), "phandle": cells(71),
                          "#global-interrupts": cells(2), "camera-context-bank": cells(3),
                          "interrupts": b"".join(cells(0, n, 4) for n in board.ref.SMMU_SPIS)})
        if kind == "camss":
            props.update({"reg-names": b"".join(n.encode() + b"\0" for n, *_ in blocks),
                          "interrupt-names": b"".join(n.encode() + b"\0" for n, *_ in blocks[::-1]),
                          "iommus": b"".join(cells(71, s, 0x4e0) for s in board.ref.SIDS),
                          "vdda-phy-supply": cells(1), "vdda-pll-supply": cells(2)})
        if blocks[0][-1] is not None:
            props["interrupts"] = b"".join(cells(0, spi, 4 if kind == "tlmm" else 1)
                                          for *_, spi in blocks[::-1])
        result.append(node(kind, props))
    result.append(node("privacy-led", dict(gpios=cells(72, 34, 0), phandle=cells(73))))
    for connector in board.ref.CONNECTORS.values():
        for i, (chip, (addr, rate)) in enumerate(connector["modules"].items()):
            result.append(sensor(chip, chip, addr, rate, b"fail-needs-probe\0" if i else b"okay\0"))
    return tree(*result)


class Conflict(unittest.TestCase):
    def assert_inventory_only(self, report):
        self.assertIs(report["physical_ready"], False)
        self.assertIs(report["capture_authorized"], False)
        self.assertEqual(report["evidence_kind"], "offline-declarations")
        self.assertTrue(report["unverified"])
        self.assertIsNone(report["bindings"]["apps_smmu"]["camera_context_bank"])
        for item in report["controllers"].values():
            self.assertEqual(item["ownership"], "unverified")

    def test_every_static_check_matches_but_no_ownership(self):
        report = check(inventory())
        self.assertFalse(report["missing_controllers"])
        self.assertEqual(report["reference_differences"], [])
        for item in report["controllers"].values():
            self.assertFalse(item["missing_properties"])
            self.assertEqual(item["status"], "declared")
        self.assertEqual(len(report["resources"]), 27)
        for item in report["resources"].values():
            self.assertEqual(item["reg"], "match")
            if "spi" in item:
                self.assertEqual(item["irq_tuple"], "match")
        smmu = report["bindings"]["apps_smmu"]
        self.assertTrue(smmu["iommus_match"] and smmu["level_high_list_match"])
        privacy = report["bindings"]["shared_privacy"]
        self.assertTrue(privacy["tlmm_specifier_match"])
        self.assertTrue(all(v["privacy_reference"] for v in privacy["sensor_declarations"].values()))
        self.assert_inventory_only(report)

    def test_old_bindings_and_conflicting_overlay(self):
        old = node("legacy", {"compatible": b"samsung,s5k3l6xx\0", "reg": cells(0x10)})
        cc = node("clock", {"compatible": b"qcom,sc8280xp-camcc\0", "required-opps": cells(1)})
        ss = node("ss", {"compatible": b"qcom,sc8280xp-camss\0", "vdda-phy-supply": cells(1)})
        wrong = sensor("current", "ovti,ov13b10", 0x10, 24000000)
        report = check(tree(old, cc, ss, wrong))
        self.assertEqual(set(report["reference_differences"]), {
            "rear:legacy-s5k3l6xx", "camcc:single-required-opp",
            "camss:missing-paired-phy-supplies", "ovti,ov13b10:address-or-encoding",
            "ovti,ov13b10:mclk-or-encoding"})
        links = report["bindings"]["shared_privacy"]["sensor_declarations"]
        self.assertEqual(links["samsung,s5k3l6"]["nodes"], 0)
        self.assert_inventory_only(report)

    def test_alternatives_are_not_fitted_modules(self):
        for side, connector in board.ref.CONNECTORS.items():
            for status in (b"fail-needs-probe\0", b"disabled\0", b"okay\0"):
                candidates = [sensor(chip, chip, a, r, status)
                              for chip, (a, r) in connector["modules"].items()]
                report = check(tree(*candidates))
                expected = [side + ":multiple-enabled-candidates"] if status == b"okay\0" else []
                self.assertEqual(report["reference_differences"], expected)
                for chip in connector["modules"]:
                    link = report["bindings"]["shared_privacy"]["sensor_declarations"][chip]
                    self.assertEqual(link["enabled"], int(status == b"okay\0"))
                    self.assertEqual(link["needs_probe"], int(status == b"fail-needs-probe\0"))
                self.assert_inventory_only(report)
                parent = node("cci", {"status": b"disabled\0"}, candidates)
                self.assertEqual(check(tree(parent))["reference_differences"], [])

    def test_conflicting_irq_and_mask_are_independent(self):
        data = inventory()
        altered = data.replace(cells(0, 465, 1), cells(0, 467, 1))
        altered = altered.replace(cells(71, 0x2000, 0x4e0), cells(71, 0x2000, 0x400))
        result = check(altered)
        self.assertEqual(result["resources"]["vfe0"]["irq_tuple"], "mismatch")
        self.assertEqual(result["resources"]["vfe0"]["reg"], "match")
        self.assertFalse(result["bindings"]["apps_smmu"]["iommus_match"])
        self.assertTrue(result["bindings"]["apps_smmu"]["level_high_list_match"])
        self.assert_inventory_only(result)


if __name__ == "__main__":
    unittest.main()
