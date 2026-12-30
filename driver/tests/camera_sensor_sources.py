# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline evidence cross-check for CAMID's sensor catalogue."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
HEADER = (ROOT / "board/gaokun3/native/Camera/CameraSensor.h").read_text(encoding="utf8")
UNIXNU = (ROOT / ".build/src/Gaokun3-UniXNU/UniXNU-gaokun3/drivers/GaokunR3Support/GaokunCamera.cpp").read_text(encoding="utf8")
S4 = (ROOT.parent / "refs/linux-patches/patches/camera/0042-media-i2c-Add-a-driver-for-the-Samsung-S5K4H7-sensor.patch").read_text(encoding="utf8")
S3 = (ROOT.parent / "refs/linux-patches/patches/camera/0047-media-i2c-Add-a-driver-for-the-Samsung-S5K3L6-sensor.patch").read_text(encoding="utf8")
OV = (ROOT.parent / "refs/linux-patches/patches/camera/0033-media-i2c-ov13b10-Report-the-crop-of-the-binned-modes.patch").read_text(encoding="utf8")

checks = {
    "UniXNU front route": "cciReadRegs16(g_cci2W.va, 1U, 0x20U, 0x0F16U, buf, 2U)" in UNIXNU,
    "UniXNU front little-endian": "(static_cast<uint32_t>(buf[1]) << 8) | buf[0]" in UNIXNU,
    "UniXNU rear OV route": "cciReadRegs16(g_cci1W.va, 0U, 0x36U, 0x300AU, buf, 3U)" in UNIXNU,
    "UniXNU rear OV big-endian": "(static_cast<uint32_t>(buf[0]) << 16)" in UNIXNU,
    "Linux S5K4H7 ID": "#define S5K4H7_CHIP_ID\t\t\t0x487b" in S4 and "id = (buf[0] << 8) | buf[1]" in S4,
    "Linux S5K3L6 ID": "#define S5K3L6_CHIP_ID\t\t\t0x30c6" in S3,
    "Header routes": "2, 1, 0x20" in HEADER and "1, 0, 0x36" in HEADER,
    "Header IDs": all(value in HEADER for value in ("0x0846", "0x487b", "0x560d42", "0x30c6")),
}


def dimensions(text):
    pairs = re.findall(
        r"\.width\s*=\s*(\d+)\s*,?\s*\n\s*\+?\s*\.height\s*=\s*(\d+)",
        text,
    )
    return {(int(width), int(height)) for width, height in pairs}

for label, text, expected in (
    ("S5K4H7", S4, {(3264, 2448), (3264, 1836), (1632, 1224)}),
    ("S5K3L6", S3, {(4160, 3120), (4160, 2336), (2080, 1560), (1920, 1080)}),
    (
        "OV13B10",
        OV,
        {
            (4208, 3120),
            (4160, 3120),
            (4160, 2340),
            (2104, 1560),
            (2080, 1170),
            (1364, 768),
        },
    ),
):
    found = dimensions(text)
    for width, height in expected:
        checks[f"{label} mode {width}x{height}"] = (width, height) in found

failed = [name for name, passed in checks.items() if not passed]
if failed:
    raise SystemExit("failed evidence checks: " + ", ".join(failed))
print(f"cross-check passed: {len(checks)} evidence checks")