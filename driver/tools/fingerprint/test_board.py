# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run with python3 -I -B tools/fingerprint/test_board.py. Synthetic inputs only."""
from contextlib import redirect_stderr, redirect_stdout
from io import BytesIO, StringIO
import json
from pathlib import Path
from struct import pack
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.fingerprint import board


COMPAT = b"huawei,gaokun3\0qcom,sc8280xp\0"


def node(name, *children, props=()):
    fields = [(b"name", name + b"\0"), *props]
    return (pack("<II", len(fields), len(children)) +
            b"".join(pack("<32sI", key, len(data)) + data + bytes(-len(data) % 4)
                     for key, data in fields) + b"".join(children))


def tree(*children, compat=COMPAT):
    return node(b"device-tree", *children, props=[(b"compatible", compat)])


class InventoryTests(unittest.TestCase):
    def inspect(self, data, hid=None, straps=None):
        result = board.audit(BytesIO(data), hid, straps)
        self.assertEqual(result["schema"], 2)
        self.assertEqual(result["recorded_evidence"],
                         {"spba_hid": hid is not None, "gpio61_62": straps is not None})
        for key in ("physical_sensor", "driver_binding", "touch_id"):
            self.assertEqual(result[key], "unverified")
        return result

    def test_exact_boards_and_no_hardware_inference(self):
        for compat in (COMPAT, b"K114cAP\0" + COMPAT):
            result = self.inspect(tree(compat=compat))
            self.assertEqual(result["board"], "gaokun3")
            self.assertEqual(result["soc"], "sc8280xp")
            self.assertEqual(result["variant_evidence"], "unknown")
            self.assertIsNone(result["variant_hint"])

    def test_wrong_board_even_with_external_hint(self):
        for compat in (b"qcom,sc8280xp\0", b"huawei,gaokun3\0", COMPAT[:-1],
                       b"other\0" + COMPAT, COMPAT + b"other\0", COMPAT.replace(b"3", b"2")):
            with self.assertRaises(ValueError):
                self.inspect(tree(compat=compat), "FTE7001", "01")
        for name in (b"chosen", b"options", b"not-root"):
            with self.assertRaises(ValueError):
                self.inspect(node(name, props=[(b"compatible", COMPAT)]))

    def test_recorded_observations_only(self):
        for bits, hid in (("01", "FTE7001"), ("10", "GDIX5125")):
            for observed in ((hid, None), (None, bits), (hid, bits)):
                result = self.inspect(tree(), *observed)
                self.assertEqual(result["variant_evidence"], "reported")
                self.assertEqual(result["variant_hint"], hid)
        for bits in ("00", "11"):
            result = self.inspect(tree(), straps=bits)
            self.assertEqual(result["variant_evidence"], "no-profile")
            self.assertIsNone(result["variant_hint"])

    def test_ambiguous_or_conflicting_observations(self):
        for data, hid, bits in ((tree(), "FTE7001", "10"), (tree(), "GDIX5125", "00"),
                                (tree(node(b"FTE7001")), None, "11"),
                                (tree(node(b"FTE7001")), "GDIX5125", None),
                                (tree(node(b"FTE7001"), node(b"GDIX5125")), None, None)):
            result = self.inspect(data, hid, bits)
            self.assertEqual(result["variant_evidence"], "conflict")
            self.assertIsNone(result["variant_hint"])

    def test_declarations_cannot_select_a_variant_or_prove_binding(self):
        sensor = node(b"fingerprint@0", props=[(b"compatible", b"FTE7001\0"),
                                               (b"status", b"okay\0"), (b"driver-bound", b"yes\0")])
        result = self.inspect(tree(sensor, node(b"SPBA")))
        self.assertEqual(result["adt_markers"]["enabled"], ["FTE7001", "generic"])
        self.assertIsNone(result["variant_hint"])
        self.assertFalse(result["recorded_evidence"]["spba_hid"])

    def test_inactive_ancestor_and_reserved_node(self):
        disabled = node(b"bus", node(b"GDIX5125@0"), props=[(b"status", b"disabled\0")])
        reserved = node(b"fingerprint", props=[(b"status", b"reserved\0")])
        result = self.inspect(tree(disabled, reserved), "FTE7001")
        self.assertEqual(result["adt_markers"]["inactive"], ["GDIX5125", "generic"])
        self.assertEqual(result["adt_markers"]["enabled"], [])
        self.assertEqual(result["variant_hint"], "FTE7001")

    def test_child_okay_cannot_override_disabled_ancestor(self):
        sensor = node(b"gdix5125@0,1", props=[(b"status", b"okay\0")])
        for status in (b"disabled", b"reserved", b"fail", b"okay-extra"):
            bus = node(b"bus", node(b"sub", sensor), props=[(b"status", status + b"\0")])
            result = self.inspect(tree(bus, node(b"FTE7001@A")))
            self.assertEqual(result["adt_markers"], {"enabled": ["FTE7001"], "inactive": ["GDIX5125"]})
            self.assertEqual(result["variant_evidence"], "unknown")
            self.assertIsNone(result["variant_hint"])

    def test_compatible_lists_are_individual_labels_only(self):
        def marked(raw, name=b"bus"):
            return node(name, props=[(b"compatible", raw)])

        for raw in (b"other\0FTE7001\0", b"fte7001\0other\0", b"FTE7001\0FTE7001\0"):
            result = self.inspect(tree(marked(raw), node(b"FTE7001@0")))
            self.assertEqual(result["adt_markers"]["enabled"], ["FTE7001"])
            self.assertIsNone(result["variant_hint"])
        for device in (marked(b"FTE7001\0GDIX5125\0"), marked(b"GDIX5125\0", b"FTE7001")):
            result = self.inspect(tree(device), "FTE7001", "01")
            self.assertEqual(result["variant_evidence"], "conflict")
            self.assertIsNone(result["variant_hint"])
        for raw in (b"FTE\0" + b"7001\0", b"GDIX\0" + b"5125\0", b"spi\0xFTE7001\0GDIX5125-x\0"):
            self.assertEqual(self.inspect(tree(marked(raw)))["adt_markers"]["enabled"], [])
        for raw in (b"\0FTE7001\0", b"FTE7001\0\0GDIX5125\0", b"FTE7001\0other"):
            with self.assertRaises(ValueError):
                self.inspect(tree(marked(raw)))

    def test_no_substrings_or_unrelated_properties(self):
        other = node(b"fingerprint-test", props=[(b"compatible", b"GDIX5125-extra\0"),
                                                (b"_HID", b"GDIX5125\0"), (b"label", b"FTE7001\0")])
        result = self.inspect(tree(other, node(b"touchscreen"), node(b"spi@0"), node(b"gpio61")))
        self.assertEqual(result["adt_markers"], {"enabled": [], "inactive": []})
        self.assertIsNone(result["variant_hint"])

    def test_no_prefix_suffix_or_invalid_unit_address_matches(self):
        for label in (b"FTE7001", b"GDIX5125", b"SPBA", b"fingerprint", b"fingerprint-sensor"):
            for lookalike in (b"x" + label, label + b"-test", b"vendor," + label, label + b"@",
                              label + b"@0@1", label + b"@0-extra", label + b"@foo", label + b" "):
                result = self.inspect(tree(node(lookalike, props=[(b"compatible", lookalike + b"\0")])))
                self.assertEqual(result["adt_markers"], {"enabled": [], "inactive": []})
                self.assertIsNone(result["variant_hint"])

    def test_gpio_properties_and_driver_strings_are_not_observations(self):
        props = [(b"gpio61", pack("<I", 0)), (b"gpio62", pack("<I", 1)), (b"gpio61-62", b"01\0"),
                 (b"gpios", pack("<4I", 61, 62, 181, 185)), (b"gpio-line-names", b"FTE7001\0GDIX5125\0"),
                 (b"interrupts", pack("<I", 181)), (b"reset-gpios", pack("<I", 185)),
                 (b"IOClass", b"FTE7001\0"), (b"driver-bound", b"GDIX5125\0"),
                 (b"_HID", b"FTE7001\0"), (b"touch-id", b"true\0")]
        result = self.inspect(tree(node(b"tlmm", node(b"gpio61"), node(b"gpio62"), props=props)))
        self.assertEqual(result["adt_markers"], {"enabled": [], "inactive": []})
        self.assertFalse(any(result["recorded_evidence"].values()))
        self.assertEqual(result["variant_evidence"], "unknown")
        self.assertIsNone(result["variant_hint"])

    def test_private_fields_are_never_read(self):
        class Guard(BytesIO):
            def read(self, size=-1):
                data = super().read(size)
                if b"PRIVATE" in data:
                    raise AssertionError("private value read")
                return data

        private = node(b"PRIVATE", node(b"FTE7001"), props=[(b"compatible", b"PRIVATE\0")])
        data = tree(*(node(name, private) for name in (b"chosen", b"options", b"nvram", b"memory-map")),
                    node(b"cpu", props=[(b"serial", b"PRIVATE")]))
        result = board.audit(Guard(data))
        self.assertEqual(result["adt_markers"], {"enabled": [], "inactive": []})
        self.assertNotIn("PRIVATE", json.dumps(result))

    def test_output_contains_only_categories_and_presence(self):
        data = tree(node(b"PRIVATE-NAME", props=[(b"serial-number", b"PRIVATE-SERIAL\0"),
                                                (b"system-id", b"PRIVATE-UUID\0"),
                                                (b"compatible", b"PRIVATE-PATH\0GDIX5125\0")]))
        result = self.inspect(data, "GDIX5125", "10")
        self.assertEqual(result, {
            "schema": 2, "audit": "complete", "board": "gaokun3", "soc": "sc8280xp",
            "adt_markers": {"enabled": ["GDIX5125"], "inactive": []},
            "recorded_evidence": {"spba_hid": True, "gpio61_62": True},
            "variant_hint": "GDIX5125", "variant_evidence": "reported",
            "physical_sensor": "unverified", "driver_binding": "unverified", "touch_id": "unverified",
        })
        self.assertNotIn("PRIVATE", json.dumps(result))
        self.assertNotIn('"10"', json.dumps(result))

    def test_reject_malformed_trees_and_observations(self):
        deep = node(b"leaf")
        for _ in range(24):
            deep = node(b"bus", deep)
        for data in (b"", b"\xd0\x0d\xfe\xed" + bytes(40), tree()[:-1], tree() + b"\0",
                     tree(node(b"dup"), node(b"dup")), tree(node(b"a/b")), tree(deep),
                     tree(node(b"x", props=[(b"name", b"dup\0")])), pack("<II", 4097, 0),
                     pack("<II", 1, 8192), tree(node(b"x", props=[(b"status", b"okay")])),
                     tree(node(b"x", props=[(b"compatible", b"a\0\0b\0")]))):
            with self.assertRaises(ValueError):
                self.inspect(data)
        for hid, bits in (("FTE7001-extra", None), (None, "1"), (None, "01 ")):
            with self.assertRaises(ValueError):
                self.inspect(tree(), hid, bits)

    def test_cli_opens_only_input_read_only_and_redacts_failures(self):
        for data, code in ((tree(), 0), (b"PRIVATE", 2), (OSError("PRIVATE"), 2)):
            out, err = StringIO(), StringIO()
            with patch.object(Path, "is_file", return_value=True), patch.object(Path, "open") as opened:
                if isinstance(data, OSError):
                    opened.side_effect = data
                else:
                    opened.return_value = BytesIO(data)
                with redirect_stdout(out), redirect_stderr(err):
                    self.assertEqual(board.main(["PRIVATE.adt", "--gpio61-62", "10"]), code)
                opened.assert_called_once_with("rb")
            self.assertEqual(err.getvalue(), "")
            self.assertNotIn("PRIVATE", out.getvalue())
            result = json.loads(out.getvalue())
            self.assertEqual(result["driver_binding"], "unverified")
            self.assertEqual(result["variant_hint"], None if code else "GDIX5125")

    def test_argument_errors_never_echo_paths_or_take_the_last_observation(self):
        for args in (["--PRIVATE"], ["PRIVATE-EXTRA"], ["--spba-hid"], ["--gpio61-62=PRIVATE"],
                     ["--spba-hid", "FTE7001", "--spba-hid", "GDIX5125"],
                     ["--gpio61-62", "01", "--gpio61-62", "10"]):
            out, err = StringIO(), StringIO()
            with patch.object(Path, "is_file", return_value=True), patch.object(Path, "open", return_value=BytesIO(tree())):
                with redirect_stdout(out), redirect_stderr(err):
                    self.assertEqual(board.main(["PRIVATE.adt", *args]), 2)
            self.assertNotIn("PRIVATE", out.getvalue())
            self.assertEqual(err.getvalue(), "")
            self.assertIsNone(json.loads(out.getvalue())["variant_hint"])


if __name__ == "__main__":
    unittest.main()
