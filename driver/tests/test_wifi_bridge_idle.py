# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the probe gate and the mode-5 worker without a radio or the Linux tree."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


HERE = Path(__file__).resolve().parent
NATIVE = HERE.parent / "board/gaokun3/native"


class WifiBridgeIdle(unittest.TestCase):
    def test_gate_and_wake_recovery(self):
        probe = (NATIVE / "GaokunWifiProbe.cpp").read_text(encoding="utf-8")
        worker = (NATIVE / "GaokunAthWorker.inc").read_text(encoding="utf-8")
        start = probe.index('extern "C" void gaokun_wifi_w1_probe(void) {')
        end = probe.index("    const char *expected = nullptr;", start)

        def function(signature):
            begin = worker.index(signature)
            return worker[begin:worker.index("\n}", begin) + 2]

        source = (HERE / "wifi_bridge_idle.cpp.in").read_text(encoding="utf-8")
        source = source.replace("@PROBE@", probe[start:end] + "    admitted = true;\n}")
        source = source.replace("@WAKE@", worker[
            worker.index("void gaokun_wifi_wake_irq()"):worker.index("void msiDisableDbi()")])
        source = source.replace("@WAIT@", function("void msiWait("))
        source = source.replace("@POLL@", function("void poll()"))
        with tempfile.TemporaryDirectory() as tmp:
            cpp = Path(tmp) / "wifi_bridge_idle.cpp"
            exe = cpp.with_suffix(".exe")
            cpp.write_text(source, encoding="utf-8")
            subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17",
                            "-O1", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                            "-fno-sanitize-recover=all", "-I", NATIVE, cpp, "-o", exe], check=True)
            subprocess.run([exe], check=True, timeout=15)


if __name__ == "__main__":
    unittest.main()
