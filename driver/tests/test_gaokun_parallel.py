# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the actual pool with host primitives, one fresh process per startup outcome."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


TESTS = Path(__file__).resolve().parent
BOARD = TESTS.parent / "board" / "gaokun3"


class ParallelReplay(unittest.TestCase):
    def test_worker_schedules(self):
        source = (BOARD / "native/GaokunParallel.cpp").read_text(encoding="utf-8")
        # The fixture supplies the kernel API and includes the real policy header.
        source = "\n".join(line for line in source.splitlines() if not line.startswith("#include "))
        barrier = '__asm__ volatile("dsb sy" ::: "memory");'
        self.assertEqual(source.count(barrier), 1)
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory)
            (work / "pool.inc").write_text(source.replace(barrier, "hostBarrier();"), encoding="utf-8")
            exe = work / ("replay.exe" if os.name == "nt" else "replay")
            subprocess.run(["clang++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                            "-pthread", "-I", work, TESTS / "gaokun_parallel_replay.cpp",
                            "-o", exe], check=True, timeout=90)
            for started in range(4):
                with self.subTest(started=started):
                    subprocess.run([exe, str(started)], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
