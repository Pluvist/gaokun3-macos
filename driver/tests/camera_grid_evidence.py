# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Check the local SC8280XP source contracts used by camera_grid_host.cpp."""
from pathlib import Path
import re
import struct

refs = Path(__file__).resolve().parents[2] / "refs"
patches = refs / "linux-patches/patches/camera"


def source(number):
    path, = patches.glob(f"{number:04d}-*.patch")
    # Only context and additions. Removed declarations must never prove a fact.
    lines = path.read_text(encoding="utf-8").splitlines()
    return [line[1:] if line.startswith(("+", " ")) else "" for line in lines]


def check(label, lines, *facts):
    locations = []
    for text in facts:
        for number, line in enumerate(lines, 1):
            if text in " ".join(line.split()):
                locations.append(str(number))
                break
        else:
            raise ValueError(f"{label} lacks {text}")
    print(label, "lines", ", ".join(locations))


def macro(lines, name):
    match, = re.findall(rf"^#define\s+{name}\s+([0-9]+)$", "\n".join(lines), re.M)
    return int(match)


def verify():
    base, split, focus, hist = map(source, (19, 24, 29, 39))
    check("0019", base,
          "IFE_STATS_SIZE sizeof(struct ife17x_stats_buffer)",
          "(meta->width / hn) & ~1U, 6, 390", "(meta->height / vn) & ~1U, 2, 512",
          "taken after the black level subtraction", "before the white balance gains",
          "sums of the counted pixels: red, blue, green on red rows", "* blue rows",
          "counted pixels, same order", "__u32 sum[4]", "__u16 count[4]")
    fields = re.search(r"struct ife17x_awb_bg_region\s*\{([^}]+)\}", "\n".join(base))
    if not fields or " ".join(fields[1].split()) != "__u32 sum[4]; __u16 count[4];":
        raise ValueError("review changed AWB field order, types or bit widths")
    check("0024", split, "meta->stripe_w = vfe->dual.x_offset",
          "slave->stripe_w = sc->width", "meta->stripe_w / hn")
    check("0029", focus, "hn = max(hn, 2U)", "hn /= 2", "hn -= hn / 2",
          "threshold[i] > 0x3fff", "frames wider than 3840 pixels",
          "h_num 1 counting as 2", "records of the left stripe come first, in row order",
          "__u64 w[4]", "__u64 bf_header", "bf[IFE17X_BF_MAX_ROIS]")
    check("0039", hist, "awb_bg[IFE17X_AWB_BG_MAX_H * IFE17X_AWB_BG_MAX_V]",
          "__u32 bhist[2][IFE17X_BHIST_BINS] __attribute__((aligned(64)))")
    doc = (refs / "gaokun-android/docs/dev/camera.md").read_text(encoding="utf-8")
    check("camera.md", doc.splitlines(), "msm_vfeN_pix_stats", "前摄最大3264×2448",
          "OV13B10为4208×3120", "S5K3L6为4160×3120", "2104×1560等合并模式走单IFE",
          "关闭AWB网格的统计都不受支持")
    limits = (macro(base, "IFE17X_AWB_BG_MAX_H"), macro(base, "IFE17X_AWB_BG_MAX_V"),
              macro(focus, "IFE17X_BF_MAX_ROIS"), macro(hist, "IFE17X_BHIST_BINS"))
    if limits != (160, 90, 178, 1024):
        raise ValueError(f"review changed grid/focus/histogram limits {limits}")
    columns, rows, rois, bins = limits
    record = struct.calcsize("<4I4H")
    awb = columns * rows * record
    end_focus = awb + struct.calcsize("<Q") + rois * struct.calcsize("<4Q")
    start_hist = end_focus + (-end_focus % 64)
    size = start_hist + bins * struct.calcsize("<2I")
    if (record, awb, start_hist, size) != (24, 345600, 351360, 359552):
        raise ValueError("review changed UAPI offsets")
    print(f"camera_grid_evidence: PASS (record {record}, BF {awb}, BHist {start_hist}, total {size})")


if __name__ == "__main__":
    verify()
