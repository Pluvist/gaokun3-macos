# SPDX-License-Identifier: BSD-2-Clause-Patent
import io
import json
from pathlib import Path
from struct import pack
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "camera"))
import board


def cells(*args):
    return pack("<%dI" % len(args), *args)


def prop(key, data):
    return pack("<32sI", key.encode(), len(data)) + data + bytes(-len(data) % 4)


def node(name, props=None, children=()):
    fields = [prop("name", name.encode() + b"\0")]
    fields.extend(prop(k, v) for k, v in (props or {}).items())
    return cells(len(fields), len(children)) + b"".join(fields) + b"".join(children)


WIDTHS = {"#address-cells": cells(2), "#size-cells": cells(2)}
ROOT = dict(WIDTHS, compatible=b"huawei,gaokun3\0qcom,sc8280xp\0")


def tree(*children):
    return node("device-tree", ROOT, children)


def check(raw):
    return board.audit(io.BytesIO(raw))


class Inventory(unittest.TestCase):
    def test_minimal_and_ranges(self):
        gic = node("intc", {"compatible": b"arm,gic-v3\0", "#interrupt-cells": cells(3),
                            "reg": pack("<4Q", 0xa00000, 0x10000, 0xa60000, 0x100000)})
        bus = node("arm-io", dict(WIDTHS, ranges=pack("<3Q", 0, 0x17000000, 0x1000000)), [gic])
        report = check(tree(bus))
        self.assertEqual(set(report["missing_controllers"]),
                         {"camss", "camcc", "tlmm", "apps_smmu", "cci1", "cci2"})
        self.assertFalse(report["physical_ready"])
        rows = report["resources"]
        self.assertEqual((rows["gicd"]["reg"], rows["gicr"]["reg"]), ("match", "match"))
        self.assertFalse(rows["camcc"]["arm_io_covers"])
        self.assertEqual((rows["cci2"]["intid"], rows["vfe0"]["intid"]), (683, 497))
        self.assertEqual(check(tree(node("arm-io", WIDTHS, [gic])))["resources"]["gicd"]["reg"],
                         "untranslated")

    def test_camss_independent_order_and_disabled(self):
        props = {"compatible": b"qcom,sc8280xp-camss\0", "status": b"disabled\0",
                 "reg": pack("<4Q", 0xacaf000, 0x4000, 0xac5c000, 0x2000),
                 "reg-names": b"vfe0\0csiphy3\0", "interrupt-names": b"csiphy3\0vfe0\0",
                 "interrupts": cells(0, 448, 1, 0, 465, 1)}
        result = check(tree(node("a", props)))
        self.assertEqual(result["controllers"]["camss"]["status"], "disabled-or-unknown")
        self.assertEqual(result["resources"]["csiphy3"]["irq_tuple"], "match")
        self.assertEqual(result["resources"]["vfe0"]["reg"], "match")
        self.assertEqual(result["resources"]["csid0"]["reg"], "missing")
        props["interrupts"] = cells(0, 448, 1, 0, 497, 1)
        props["reg-names"] = b"vfe0\0vfe0\0"
        row = check(tree(node("a", props)))["resources"]["vfe0"]
        self.assertEqual((row["irq_tuple"], row["reg"]), ("mismatch", "invalid-names"))
        self.assertFalse(result["physical_ready"])

    def test_cci_requires_physical_address(self):
        props = dict(compatible=b"qcom,sc8280xp-cci\0", reg=pack("<QQ", 0xac4c000, 0x1000),
                     interrupts=cells(0, 651, 4))
        a = node("cci1", props)
        result = check(tree(a))
        self.assertIn("cci1", result["missing_controllers"])
        self.assertEqual(result["resources"]["cci2"]["irq_tuple"], "mismatch")
        both = check(tree(a, node("other", props)))
        self.assertEqual(both["controllers"]["cci2"]["status"], "ambiguous")

    def test_smmu_and_privacy_are_declarations_only(self):
        s = node("mmu", {"compatible": b"qcom,sc8280xp-smmu-500\0", "phandle": cells(7),
                         "#iommu-cells": cells(2), "#global-interrupts": cells(2),
                         "interrupts": b"".join(cells(0, n, 4) for n in board.ref.SMMU_SPIS)})
        c = node("ss", dict(compatible=b"qcom,sc8280xp-camss\0",
                            iommus=b"".join(cells(7, sid, 0x4e0) for sid in range(0x2000, 0x2500, 0x20)
                                             if not sid & 0x300)))
        t = node("tlmm", {"compatible": b"qcom,sc8280xp-tlmm\0", "phandle": cells(8),
                          "#gpio-cells": cells(2)})
        led = node("privacy-led", dict(phandle=cells(9), gpios=cells(8, 34, 0)))
        sensor = node("camera", {"compatible": b"hynix,hi846\0", "leds": cells(9),
                                 "led-names": b"privacy\0"})
        report = check(tree(s, c, t, led, sensor))
        binding = report["bindings"]
        self.assertTrue(binding["apps_smmu"]["iommus_match"])
        self.assertTrue(binding["apps_smmu"]["level_high_list_match"])
        self.assertIsNone(binding["apps_smmu"]["camera_context_bank"])
        privacy = binding["shared_privacy"]
        self.assertTrue(privacy["tlmm_specifier_match"])
        self.assertTrue(privacy["sensor_declarations"]["hynix,hi846"]["privacy_reference"])
        self.assertFalse(report["physical_ready"])
        bad = check(tree(s, c, t, led.replace(cells(8, 34, 0), cells(8, 93, 0)),
                         node("alias", dict(phandle=cells(7)))))["bindings"]
        self.assertFalse(bad["shared_privacy"]["tlmm_specifier_match"])
        self.assertFalse(bad["apps_smmu"]["iommus_match"])

    def test_reject_malformed(self):
        good = tree(node("a"))
        deep = node("x")
        for _ in range(24):
            deep = node("x", children=[deep])
        cases = [good[:n] for n in range(len(good))]
        cases += [good + b"\0", tree(node("a"), node("a")), tree(deep), cells(0xffffffff, 0),
                  tree(node("arm-io", dict(WIDTHS, ranges=bytes(23)))),
                  tree(node("x", {"name": b"y\0"})), good.replace(b"gaokun3", b"unknown"),
                  tree(node("x/y")), tree(node("x", dict(compatible=b"unterminated"))),
                  cells(1, 0) + pack("<32sI", b"name", 0xffffffff)]
        for index, data in enumerate(cases):
            with self.subTest(index=index), self.assertRaises(ValueError):
                check(data)

    def test_no_private_value_read_or_output(self):
        secret = b"TEST_PRIVATE_VALUE"

        class Guard(io.BytesIO):
            def read(self, size=-1):
                data = super().read(size)
                if secret in data:
                    raise AssertionError("accessed private data")
                return data

        chosen = node("chosen", {"boot-args": secret, "compatible": secret},
                      [node("memory-map", {"reg": secret})])
        data = tree(chosen, node("test", {"unknown": secret}))
        result = board.audit(Guard(data))
        self.assertNotIn(secret.decode(), json.dumps(result))
        self.assertEqual(result, check(tree()))
        for raw, expected in ((data, 0), (data[:-1], 2)):
            out, err = io.StringIO(), io.StringIO()
            with patch("builtins.open", return_value=Guard(raw)), redirect_stdout(out), redirect_stderr(err):
                self.assertEqual(board.main(["--compact", "example.adt"]), expected)
            self.assertNotIn(secret.decode(), out.getvalue() + err.getvalue())
            if expected:
                self.assertEqual(out.getvalue(), "")
            else:
                self.assertEqual(json.loads(out.getvalue()), result)


if __name__ == "__main__":
    unittest.main()
