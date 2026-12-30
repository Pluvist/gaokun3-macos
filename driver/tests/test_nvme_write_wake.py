#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the NVMe write worker and the independent session journal."""
import ast
import subprocess
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
NATIVE = HERE.parent / "board/gaokun3/native"
FIXTURE = HERE / "test_nvme_block_props.py"


def stubs():
    # Importing the properties test would require a generated APFS layout.
    for node in ast.parse(FIXTURE.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) == "STUBS":
            return ast.literal_eval(node.value)
    raise AssertionError("missing NVMe IOKit stubs")


class TestNvmeWriteWake(unittest.TestCase):
    def test_write_wake(self):
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            for rel, body in stubs().items():
                if rel == "IOKit/IOLocks.h":
                    body = "// Event-specific waits are defined by the host test.\n"
                elif rel == "GaokunImages.h":
                    body += "namespace GkImages { constexpr uint8_t storeGuid[16]={1}, storeId[16]={2}; }\n"
                elif rel == "IOKit/storage/IOBlockStorageDevice.h":
                    self.assertIn("current_thread() { return nullptr; }", body)
                    body = body.replace("current_thread() { return nullptr; }",
                                        "current_thread() { static thread_local int id; return &id; }")
                path = work / rel
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(body, encoding="utf-8")
            # Use the fixture's NativeIntegrity.h with the unmodified worker.
            (work / "GaokunNvmeBlock.h").write_bytes((NATIVE / "GaokunNvmeBlock.h").read_bytes())
            exe = work / "write_wake"
            subprocess.run([
                "clang++", "-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror", "-pthread",
                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                "-I", work, "-I", NATIVE, HERE / "nvme_write_wake_host.cpp", "-o", exe,
            ], check=True)
            subprocess.run([exe], check=True, timeout=20)


if __name__ == "__main__":
    unittest.main()
