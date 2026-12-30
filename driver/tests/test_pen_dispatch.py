"""Run the production M-Pencil worker against scripted SPI, IF0 and HID I/O."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


def run_worker():
    here = Path(__file__).resolve().parent
    native = here.parent / "board/gaokun3/native"
    src = (native / "GaokunPen.inc").read_text(encoding="utf-8")

    # Preserve entire function bodies. Fail on source layout drift instead of
    # inadvertently testing a hand-translated branch or a partial callback.
    def section(start, stop):
        if src.count(start) != 1 or src.count(stop) != 1:
            raise ValueError(f"ambiguous GaokunPen.inc section at {start!r}")
        first = src.index(start)
        return src[first:src.index(stop, first)]

    with tempfile.TemporaryDirectory() as directory:
        out = Path(directory)
        parts = {
            "pen_state.inc": section("struct __attribute__((packed)) PenHidReport",
                                     "constexpr uint8_t kPenReportDescriptor")
                             + section("static IOLock *gLock =", "} // namespace\n} // namespace ego_pen\n\n// System-wide"),
            "pen_worker.inc": section("void setState(State value)", "int sysctlFrame SYSCTL_HANDLER_ARGS"),
            "pen_emit.inc": section("    bool emit(const ego_pen::PenHidReport &r)",
                                    "    void reportIrqStats("),
            "pen_stream.inc": section("int sysctlStream SYSCTL_HANDLER_ARGS",
                                      "SYSCTL_PROC(_kern, OID_AUTO, gaokun_pen_stream,"),
            "pen_if0.inc": src[src.index('extern "C" void gaokun_pen_report('):],
        }
        for name, body in parts.items():
            (out / name).write_text(body, encoding="utf-8")
        exe = out / ("dispatch.exe" if os.name == "nt" else "dispatch")
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-UNDEBUG",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", str(native), "-I", str(out), str(here / "pen_dispatch_host.cpp"),
                        "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=45)


class TestPenDispatch(unittest.TestCase):
    def test_hid_leave_and_pressure_handoff(self):
        run_worker()


if __name__ == "__main__":
    unittest.main()
