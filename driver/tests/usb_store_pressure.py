# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the USB BOT and block-worker regression with an in-memory event ring."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--native", type=Path, default=HERE.parent / "board/gaokun3/native")
parser.add_argument("--store", type=Path, help="override just GaokunUsbStore.h for A/B tests")
parser.add_argument("--sanitize", action="store_true")
args = parser.parse_args()
usb = (args.store or args.native / "GaokunUsbStore.h").read_text(encoding="utf-8")
block = (args.native / "GaokunNvmeBlock.h").read_text(encoding="utf-8")


def part(text, first, stop):
    start = text.index(first)
    return text[start:text.index(stop, start)]


# Keep the actual TRB producer/consumer, timeout, BOT, mapping and queue code.
# Substitute only the two ARM instructions in these spans. No MMIO functions
# from the driver, kernel services, or files representing media are linked.
probe = part(usb, "inline bool prepareRootPort(", "inline uint8_t *inCtxSlot(")
drain = part(probe, "portScWrite(x, port, kPortChangeBits);", "if ((portSc").split(";", 1)[1]
connect = part(usb, "bool anyCcs = false;", "for (uint32_t n = 1U; n <= x->maxPorts; ++n)")
driver = "".join(part(usb, first, stop) for first, stop in [
    ("constexpr size_t kUsbArenaBytes", "constexpr uint32_t kXhciOpUsbCmd"),
    ("constexpr uint32_t kXhciIrErdp", "constexpr uint32_t kPortCcs"),
    ("constexpr uint32_t kTrbSize", "constexpr gkusb::Port"),
    ("inline void dmaZero(", "// Saved pre-probe"),
    ("struct Ring {", "inline bool xhciCommand("),
    ("inline int bulkTransfer(", "inline bool scsiInit("),
    ("inline bool mscTransferNative(", "inline void initVirtualGpt("),
    ("struct Queue {", "}  // namespace GaokunUsbStore"),
])
driver = driver.replace('__asm__ volatile("dmb oshld" ::: "memory")', 'dmaBarrier()')
driver = driver.replace('__asm__ volatile("yield")', 'delayUs(1)')
driver += "inline void probeDrain(Controller *x) {" + drain + "}\n"
driver += "inline void connectDrain(Controller *x) {" + connect.split("do {", 1)[1] + "}\n"
if "__asm__" in driver or "mmioRd" in driver or driver.count("mmioWr") != 1:
    raise RuntimeError("Review the host fixture for new hardware operations")
# Include the optional poller definition when present. USB uses the default
# serve() arguments on both versions of the block worker.
worker = (part(block, "    enum class Op", "public:") +
          part(block, "reportSnapshot() const;", "\n};").split(";", 1)[1])
entry = part(block, "    IOReturn doAsyncReadWrite(", "    const GaokunNvme::Report &reportSnapshot()")

with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    (work / "store.inc").write_text(driver, encoding="utf-8")
    (work / "worker.inc").write_text(worker, encoding="utf-8")
    (work / "entry.inc").write_text(entry.replace(" override {", " {"), encoding="utf-8")
    # Same synthetic geometry as tests/check_rework.py.
    (work / "GaokunImages.h").write_text(
        "#pragma once\nnamespace GkImages { constexpr uint64_t storeSectors = (36ULL << 30) / 512; }\n",
        encoding="utf-8")
    exe = work / "pressure.exe"
    flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
    subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-O1", "-g", *flags, "-I", work, "-I", args.native,
                    HERE / "usb_store_pressure_host.cpp", "-o", exe], check=True)
    raise SystemExit(subprocess.run([exe], timeout=30).returncode)
