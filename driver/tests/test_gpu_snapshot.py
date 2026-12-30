#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Bound the actual sysctl strings with every optional field enabled."""
import ast
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SYSCTL = (ROOT / "board/gaokun3/native/GaokunBacklightSysctl.c").read_text()


class SnapshotTest(unittest.TestCase):
    def test_counter_budgets(self):
        for key, file in (("pace", "GaokunDesktop.cpp"), ("cadence", "GaokunDesktop.cpp"),
                          ("dcvs", "GaokunDcvs.inc")):
            with self.subTest(snapshot=key):
                driver = (ROOT / "gpu/native" / file).read_text()
                handler = SYSCTL.split(f"static int gaokun_{key}_sysctl ", 1)[1].split("\n}", 1)[0]
                self.assertIn("gaokun_snapshot_out(", handler)
                self.assertNotIn("EAGAIN", handler)
                capacity = int(re.search(r"char text\[(\d+)\]", handler)[1])
                reader = driver.split(f"int gaokun_{key}_read(char *text,", 1)[1].split("\n}", 1)[0]
                parts = re.findall(r'snprintf\([^,]+,[^,]+,\s*((?:"[^"]+"\s*)+),', reader)
                self.assertTrue(parts)
                self.assertEqual(len(parts), reader.count("snprintf("))
                fmt = "".join(ast.literal_eval("(" + p + ")") for p in parts)
                digits = {"%u": 10, "%x": 8, "%llu": 20}
                longest = re.sub(r"%(?:llu|u|x)", lambda m: "9" * digits[m[0]], fmt)
                self.assertNotIn("%", longest, "review the width of the new format specifier")
                self.assertGreaterEqual(capacity, len(longest.encode()) + 1)

    def test_agx_accelerator_publishes_ioclass_and_iogpu_userclient_abi(self):
        desktop = (ROOT / "gpu/native/GaokunDesktop.cpp").read_text()
        self.assertIn('!acc->setProperty("IOClass","AGXAccelerator")', desktop)
        self.assertIn('OSKextLoadKextWithIdentifier("com.apple.iokit.IOGPUFamily")', desktop)
        self.assertIn('ucBase->getClassSize()!=304 || native_adreno_userclient_base_size()!=304', desktop)
        # Preserve PR #73 zero-fabrication rule: never synthesize unmeasured Apple-only keys.
        self.assertNotIn("Renderer Utilization %", desktop)
        self.assertNotIn("Tiler Utilization %", desktop)
        self.assertNotIn("gpu-core-count", desktop)

        abi = (ROOT / "tools/_lib/device_abi.py").read_text()
        self.assertIn("__ZN21IOGPUDeviceUserClient10gMetaClassE", abi)
        self.assertIn("__ZN21IOGPUDeviceUserClientC2EPK11OSMetaClass", abi)
        self.assertIn("__ZN21IOGPUDeviceUserClientD2Ev", abi)

    def test_gpu_perf_stats_window_averaging_under_asan(self):
        """Verify GaokunGpuPerfStats.h integrates all valid hardware XOCLK_0 readings
        across each 500 ms publish window (burst-then-idle [40,35,30,0] -> 26%,
        non-zero floor [0,0,0,1] -> 1%, idle [0,0,0,0] -> 0%, invalid expiry)."""
        with tempfile.TemporaryDirectory() as td:
            exe = Path(td) / "gaokun_gpu_perf_stats_host"
            subprocess.run(
                [
                    "clang++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    str(ROOT / "tests/gaokun_gpu_perf_stats_host.cpp"),
                    "-o", str(exe),
                ],
                check=True,
            )
            out = subprocess.check_output([str(exe)], text=True)
            self.assertIn("PASS gaokun_gpu_perf_stats_host", out)


if __name__ == "__main__":
    unittest.main()
