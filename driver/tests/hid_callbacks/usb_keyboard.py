# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay IF2 keyboard input with one-shot failures before and after HID submission."""
from pathlib import Path
import importlib.util
import os
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent


def inject(host, anchor, code):
    if host.count(anchor) != 1:
        raise RuntimeError(f"unexpected HID fixture for {anchor}")
    return host.replace(anchor, code + anchor)


def main():
    # Optional checkout and source arguments also allow a differential test
    # against a single candidate .cpp without a second checkout.
    up = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else HERE.parents[1]
    suite = up / "tests/hid_callbacks"
    spec = importlib.util.spec_from_file_location("hid_run", suite / "run.py")
    run = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(run)
    if len(sys.argv) > 2:
        run.BOARD = Path(sys.argv[2]).resolve()
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        run.prepare(tmp)
        run.generate(tmp)
        # Instrument only the mock allocation and mock sink. The production
        # send, USB callbacks, readiness and teardown methods are untouched.
        host = (suite / "host.h").read_text(encoding="utf-8")
        host = inject(host, "struct IOBufferMemoryDescriptor:OSObject", """
unsigned allocCalls=0, dropAlloc=0, hidCalls=0, rejectHid=0;
unsigned atAlloc=0;
void (*onAlloc)()=nullptr;
""")
        host = inject(host, "        auto *buf=withCapacity(n,dir);", """
        if(n==WN8030_KEYBOARD_REPORT && static_cast<const uint8_t *>(p)[0]==WN8030_KEYBOARD_ID){
            ++allocCalls;
            const bool failed=dropAlloc!=0;
            if(failed)--dropAlloc;
            if(onAlloc && allocCalls==atAlloc){
                auto hook=onAlloc;
                onAlloc=nullptr;
                hook();
            }
            if(failed)return nullptr;
        }
""")
        host = inject(host, "            assert(b->length==WN8030_KEYBOARD_REPORT);", """
            ++hidCalls;
            if(rejectHid){--rejectHid;return 19;}
""")
        run.write(tmp / "host.h", host)
        exe = tmp / "usb_keyboard.exe"
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1",
                        "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", tmp, "-I", up / run.N, HERE / "usb_keyboard.cpp",
                        "-o", exe], check=True)
        return subprocess.run([exe], timeout=25).returncode


if __name__ == "__main__":
    sys.exit(main())
