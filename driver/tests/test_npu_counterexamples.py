# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Adversarial declaration fixtures. No payload access, files or device I/O."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import sys
import unittest
from unittest.mock import patch

if __package__:
    from .test_npu_board import board, encode, find, fixture, node, reg, strings, words
else:
    from test_npu_board import board, encode, find, fixture, node, reg, strings, words


class HandoffTests(unittest.TestCase):
    def check_blocked(self, result):
        self.assertIs(result["physical_ready"], False)
        self.assertIs(result["enable_allowed"], False)
        self.assertEqual(result["usable_sessions"], [])
        self.assertEqual(result["ownership"], "unverified")
        self.assertEqual(set(result["runtime_evidence"].values()), {"unverified"})
        self.assertEqual(set(result["unresolved_binding_ids"]),
                         {"IPCC_CLIENT_CDSP", "RPMH_CXO_CLK", "SC8280XP_NSP",
                          "MASTER_CDSP_PROC", "SLAVE_EBI1"})

    def inspect(self, tree):
        result = board.audit(io.BytesIO(encode(tree)))
        self.check_blocked(result)
        return result["adt"]

    def cli(self, data, status):
        out, err = io.StringIO(), io.StringIO()
        with patch.object(board, "PAYLOAD") as fake, patch.object(sys, "argv", ["board.py", "--compact"]), \
                redirect_stdout(out), redirect_stderr(err):
            fake.open.return_value = io.BytesIO(data)
            self.assertEqual(board.main(), status)
            fake.open.assert_called_once_with("rb")
        self.assertEqual(err.getvalue(), "")
        self.assertNotIn("SYNTHETIC-PRIVATE", out.getvalue())
        result = json.loads(out.getvalue())
        self.check_blocked(result)
        return result

    def test_adsp_same_channel_and_copied_banks(self):
        tree = fixture()
        find(tree, "remoteproc")["props"].update({
            "compatible": strings("qcom,sc8280xp-adsp-pas"), "reg": reg(0x03000000, 0x10000),
            "firmware-name": strings("qcom/sc8280xp/HUAWEI/gaokun3/qcadsp8280.mbn")})
        find(tree, "glink-edge")["props"].update({"label": strings("lpass"), "qcom,remote-pid": words(2)})
        find(tree, "fastrpc")["props"]["label"] = strings("adsp")
        result = self.inspect(tree)
        self.assertEqual(result["regions"]["nsp0"], "missing")
        self.assertFalse(result["checks"]["firmware_name"])
        self.assertFalse(result["matched_ordinary_reg"])
        # Any single substituted selector also invalidates the matching link.
        for name, key, value in (("glink-edge", "label", strings("lpass")),
                                 ("fastrpc", "label", strings("adsp"))):
            tree = fixture()
            find(tree, name)["props"][key] = value
            self.assertFalse(self.inspect(tree)["matched_ordinary_reg"])

    def test_other_ipcc_clients_even_with_consistent_mailboxes(self):
        for client in (0, 3, 4, 0xffffffff):
            tree = fixture()
            for name, signal in (("smp2p", 2), ("glink-edge", 0)):
                props = find(tree, name)["props"]
                props["mboxes"] = words(2, client, signal)
                props["interrupts-extended"] = words(2, client, signal, 1)
            self.assertFalse(self.inspect(tree)["checks"]["ipcc_signal_pair_only"])

    def test_alien_or_mixed_platform_does_not_pass_by_address(self):
        for name, foreign in (("remoteproc", "qcom,x1e80100-cdsp-pas"),
                              ("smmu", "qcom,x1e80100-smmu-500")):
            tree = fixture()
            props = find(tree, name)["props"]
            props["compatible"] += strings(foreign)
            self.assertFalse(self.inspect(tree)["matched_ordinary_reg"])
        tree = fixture()
        tree["props"]["compatible"] += strings("qcom,x1e80100")
        self.assertEqual(self.cli(encode(tree), 2)["audit"], "invalid-or-unavailable")

    def test_wrong_firmware_even_with_correct_controller(self):
        for name in ("qcom/sc8280xp/HUAWEI/gaokun3/qcadsp8280.mbn", "qccdsp8280.mbn",
                     "qcom/x1e80100/other/qccdsp8280.mbn", board.FW + ".bak", board.FW + "\0other"):
            tree = fixture()
            find(tree, "remoteproc")["props"]["firmware-name"] = strings(name)
            result = self.inspect(tree)
            self.assertEqual(result["regions"]["nsp0"], "match")
            self.assertIn("firmware_name", result["gaps"])

    def test_out_of_scope_contexts_cannot_replace_ordinary_ones(self):
        tree = fixture()
        siblings = find(tree, "fastrpc")["children"]
        # Keep a plausible ordinary IOMMU tuple but replace its node and reg.
        for i, child in enumerate(siblings, 1):
            child["name"] = f"compute-cb@{i + 8:x}"
            child["props"]["reg"] = words(i + 8)
        result = self.inspect(tree)
        self.assertEqual(result["matched_ordinary_reg"], [])
        self.assertIn("ordinary_application_bindings", result["gaps"])
        # A reserved child with an ordinary reg is not an alternate name.
        siblings[0]["props"]["reg"] = words(1)
        self.assertFalse(self.inspect(tree)["matched_ordinary_reg"])

    def test_reserved_alias_cannot_make_a_session_available(self):
        tree = fixture()
        siblings = find(tree, "fastrpc")["children"]
        # Synthetic collision on a don't-care bit in the ordinary 0x0420 mask.
        siblings.append(node("compute-cb@9", {"reg": words(9), "iommus": words(3, 0x3181 ^ 0x20, 0)}))
        result = self.inspect(tree)
        self.assertEqual(result["matched_ordinary_reg"], list(range(2, 9)))
        siblings[-1]["props"]["iommus"] = words(3, 0x3181)
        self.assertFalse(self.inspect(tree)["matched_ordinary_reg"])

    def test_full_declaration_cannot_self_authorize(self):
        tree = fixture()
        ordinary = self.cli(encode(tree), 0)
        self.assertEqual(ordinary["adt"]["gaps"], [])
        self.assertEqual(ordinary["adt"]["matched_ordinary_reg"], list(range(1, 9)))
        # Arbitrary private metadata, untrusted status claims and unknown
        # properties must neither affect results nor appear on either stream.
        for item in (tree, find(tree, "remoteproc"), find(tree, "compute-cb@1")):
            item["props"].update({"physical_ready": words(1), "ownership": strings("verified"),
                                  "enable_allowed": words(1), "usable_sessions": words(8),
                                  "firmware-running": words(1), "unknown": strings("SYNTHETIC-PRIVATE")})
        tree["children"].append(node("SYNTHETIC-PRIVATE", {"serial-number": strings("SYNTHETIC-PRIVATE")}))
        self.assertEqual(self.cli(encode(tree), 0), ordinary)

    def test_unknown_selector_numbers_are_never_verified(self):
        tree = fixture()
        baseline = self.inspect(tree)
        nsp = find(tree, "remoteproc")["props"]
        nsp.update({"clocks": words(7, 123), "power-domains": words(8, 456),
                    "interconnects": words(11, 678, 0, 12, 910, 0)})
        self.assertEqual(self.inspect(tree), baseline)
        for key in ("clocks", "power-domains", "interconnects"):
            nsp.pop(key)
        result = self.inspect(tree)
        for key in ("xo_provider_and_input_only", "nsp_power_provider_only", "interconnect_providers_only"):
            self.assertIn(key, result["gaps"])

    def test_sanitized_cli_for_malformed_or_disagreeing_fields(self):
        tree = fixture()
        props = find(tree, "remoteproc")["props"]
        props["firmware-name"] = strings("SYNTHETIC-PRIVATE")
        self.assertIn("firmware_name", self.cli(encode(tree), 0)["adt"]["gaps"])
        props["interrupt-names"] = b"SYNTHETIC-PRIVATE"
        self.assertEqual(self.cli(encode(tree), 2)["audit"], "invalid-or-unavailable")
        tree = fixture()
        tree["props"]["compatible"] = strings("SYNTHETIC-PRIVATE")
        self.assertEqual(self.cli(encode(tree), 2)["audit"], "invalid-or-unavailable")


if __name__ == "__main__":
    unittest.main()
