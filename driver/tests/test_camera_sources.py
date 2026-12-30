# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Optional independent cross-check against the local public DTS snapshot."""
from hashlib import sha1, sha256
from pathlib import Path
import re
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "tools" / "camera"))
import sc8280xp as ref

DTS = HERE.parent / "lab" / "uart" / "sc8280xp.dtsi"
PATCHES = HERE.parent / "refs" / "linux-patches"
LEGACY = PATCHES.parent / "linux-gaokun" / "dts" / "sc8280xp-huawei-gaokun3-camera.dtsi"


def camera_revision(patches):
    """Check only the public camera DTS hunks in memory, including Git blob IDs."""
    lines = []
    previous = "000000000000"
    for diff in patches:
        header, *hunks = re.split(r"(?m)^@@ -\d+(?:,\d+)? \+\d+(?:,\d+)? @@.*\n", diff)
        old, new = re.search(r"(?m)^index (\w+)\.\.(\w+)", header).groups()
        if old != previous or not hunks:
            raise ValueError("discontinuous source revision")
        offsets = re.findall(r"(?m)^@@ -(\d+)(?:,\d+)? \+", diff)
        for start, hunk in reversed(list(zip(offsets, hunks))):
            at = max(0, int(start) - 1)
            before, after = [], []
            for row in hunk.splitlines(keepends=True):
                if not row.startswith((" ", "+", "-")) or row.startswith("-- \n"):
                    break
                if row[0] != "+":
                    before.append(row[1:])
                if row[0] != "-":
                    after.append(row[1:])
            if lines[at:at + len(before)] != before:
                raise ValueError("source context mismatch")
            lines[at:at + len(before)] = after
        blob = "".join(lines).encode()
        previous = sha1(b"blob %d\0" % len(blob) + blob).hexdigest()[:12]
        if previous != new:
            raise ValueError("source content mismatch")
    if previous != "ab2002fd9d85":
        raise ValueError("unexpected final camera revision")
    return "".join(lines)


@unittest.skipUnless((PATCHES / "series").is_file() and LEGACY.is_file(), "optional reference trees missing")
class Revisions(unittest.TestCase):
    def test_board_series_and_stale_revisions(self):
        legacy = LEGACY.read_text(encoding="utf8")
        self.assertEqual(sha256(legacy.encode()).hexdigest(),
                         "69694b2625b317b0e1ba35dc5c6e8f44b84b6ced34a64fff0cb5e718f1caa058")
        self.assertIn('"samsung,s5k3l6xx"', legacy)
        self.assertIn("gpio93", legacy)
        diffs = []
        for entry in (PATCHES / "series").read_text(encoding="utf8").splitlines():
            if not re.fullmatch(r"patches/dts/[\w.-]+\.patch", entry):
                continue
            data = (PATCHES / entry).read_text(encoding="utf8")
            for diff in data.split("diff --git ")[1:]:
                if diff.splitlines()[0].endswith("/sc8280xp-huawei-gaokun3-camera.dtsi"):
                    diffs.append(diff)
        self.assertEqual(len(diffs), 10)
        for bad in (diffs[:-1], diffs[:1] + diffs[2:], diffs[::-1],
                    diffs[:-1] + [diffs[-1].replace("24000000", "19200000")]):
            with self.assertRaises(ValueError):
                camera_revision(bad)
        current = camera_revision(diffs)
        self.assertNotIn("s5k3l6xx", current)
        self.assertNotIn("gpios = <&tlmm 93 ", current)
        self.assertIn("gpios = <&tlmm 34 GPIO_ACTIVE_HIGH>", current)
        for connector in ref.CONNECTORS.values():
            for chip, (addr, rate) in connector["modules"].items():
                body = current.split('compatible = "' + chip + '";', 1)[1].split("port {", 1)[0]
                self.assertIn('status = "fail-needs-probe";', body)
                self.assertIn("reg = <0x%x>;" % addr, body)
                self.assertIn("assigned-clock-rates = <%d>;" % rate, body)
                self.assertIn("leds = <&privacy_led>;", body)
                self.assertIn("reset-gpios = <&tlmm %d GPIO_ACTIVE_LOW>;" % connector["reset_low"], body)


@unittest.skipUnless(DTS.is_file(), "optional lab/uart/sc8280xp.dtsi not available")
class Source(unittest.TestCase):
    def test_public_snapshot(self):
        data = DTS.read_bytes()
        self.assertEqual(sha256(data).hexdigest(), ref.SOURCES["soc_dtsi_sha256"])
        self.assertEqual(sha256(data).hexdigest(),
                         "ee4a5f06e0864731ca258920cd679c83aa5ae84fd8dc3cf6006d8895063e812d")
        source = data.decode("utf8")
        for kind, (compat, entries) in ref.CONTROLLERS.items():
            label = "intc" if kind == "gic" else kind
            body = re.search(r"(?m)^\s*" + label + r": .+? \{", source)
            block = source[body.end():].split("};", 1)[0]
            self.assertIn('"' + compat.decode() + '"', block)
            reg = block.split("reg =", 1)[1].split(";", 1)[0]
            pairs = [(int(a, 16), int(b, 16)) for a, b in re.findall(
                r"<(?:0|0x0)\s+(0x\w+)\s+(?:0|0x0)\s+(0x\w+)>", reg)]
            irqs = re.findall(r"GIC_SPI (\d+) IRQ_TYPE_(\w+)", block)
            if kind == "camss":
                def names(key):
                    return re.findall(r'"(\w+)"', block.split(key + " =", 1)[1].split(";", 1)[0])
                by_name = dict(zip(names("interrupt-names"), irqs))
                self.assertEqual(names("reg-names"), [row[0] for row in entries])
                self.assertEqual(len(by_name), len(entries))
                irqs = [by_name[row[0]] for row in entries]
                streams = re.findall(r"<&apps_smmu (0x\w+) (0x\w+)>", block)
                self.assertEqual([(int(s, 16), int(m, 16)) for s, m in streams],
                                 [(s, ref.MASK) for s in ref.SIDS])
            self.assertEqual(pairs, [(a, b) for _, a, b, _ in entries], kind)
            if kind == "apps_smmu":
                self.assertEqual(irqs, [(str(spi), "LEVEL_HIGH") for spi in ref.SMMU_SPIS])
            else:
                trigger = "LEVEL_HIGH" if kind == "tlmm" else "EDGE_RISING"
                self.assertEqual(irqs, [(str(spi), trigger) for *_, spi in entries if spi is not None])


if __name__ == "__main__":
    unittest.main()
