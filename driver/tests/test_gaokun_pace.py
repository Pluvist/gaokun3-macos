# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Check the maximum wire size of the actual per-panel telemetry format."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class Pace(unittest.TestCase):
    def test_full_width_overlapping_groups(self):
        sysctl = (ROOT / "board/gaokun3/native/GaokunBacklightSysctl.c").read_text(encoding="utf8")
        handler = sysctl.split("static int gaokun_pace_sysctl ", 1)[1].split("SYSCTL_PROC(", 1)[0]
        capacity = int(re.search(r"char text\[(\d+)\];", handler).group(1))
        cpp = (ROOT / "gpu/native/GaokunDesktop.cpp").read_text(encoding="utf8")
        body = cpp.split("int gaokun_pace_read(char *text,size_t capacity) {", 1)[1].split('extern "C"', 1)[0]
        formats = re.findall(r'"([^"\n]+)"', body)
        sample = "".join(formats).replace("%llu", str(2**64 - 1)).replace("%u", str(2**32 - 1))
        sample = sample.replace("%x", "ffffffff")
        self.assertNotIn("%", sample)
        fields = [part.split("=")[0] for part in sample.split()]
        self.assertTrue({"rtmo", "rfree", "rarm", "rlate", "rstop", "posts", "uflips"}.issubset(fields))
        self.assertEqual(len(fields), len(set(fields)))
        self.assertLessEqual(len(sample.encode("ascii")) + 1, capacity)


if __name__ == "__main__":
    unittest.main()
