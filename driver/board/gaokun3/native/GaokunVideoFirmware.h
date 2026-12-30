// SPDX-License-Identifier: BSD-2-Clause-Patent
// The same R35 QcomMdt parser and placement helpers used by the A690
// secure image. Keep only SC8280XP / Xtensa restrictions in this adapter.
#pragma once
#include "GaokunVideoBoard.h"
#include "QcomMdt.h"

namespace gaokun::video {
struct ElfInfo {
    bool valid = false;
    bool isGen2 = false;
    uint16_t phnum = 0;
    uint32_t entry = 0;
    uint32_t minAddr = 0;
    uint32_t maxAddr = 0;
    uint32_t memSpan = 0;
    uint32_t metaSize = 0;
    uint32_t loadSegs = 0;
    int error = 0;
};

inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (uint32_t(p[1]) << 8));
}

inline uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

// Matches Linux iris_firmware.c::iris_detect_gen2_from_fwdata().
inline bool detectGen2Firmware(const uint8_t *data, size_t size) {
    static constexpr char kMarker[] = "QC_IMAGE_VERSION_STRING=";
    static constexpr size_t kMLen = sizeof(kMarker) - 1;
    static constexpr char kVf[] = "video-firmware.";
    static constexpr size_t kVfLen = sizeof(kVf) - 1;
    if (!data || size <= kMLen) return false;
    for (size_t i = 0; i + kMLen < size; ++i) {
        if (memcmp(data + i, kMarker, kMLen) != 0) continue;
        const uint8_t *f = data + i + kMLen;
        size_t rem = size - (i + kMLen);
        if (rem >= 3 && memcmp(f, "vfw", 3) == 0) return true;
        if (rem < kVfLen || memcmp(f, kVf, kVfLen) != 0) return false;
        f += kVfLen;
        rem -= kVfLen;
        return rem >= 2 && (f[0] >= '2' || (f[0] == '1' && f[1] != '.'));
    }
    return false;
}

struct FirmwareView {
    const uint8_t *data;
    size_t size;
    static int read(void *ctx, uint64_t off, void *dest, size_t length) {
        const auto &view = *static_cast<const FirmwareView *>(ctx);
        if (off > view.size || length > view.size - off) return -1;
        memcpy(dest, view.data + off, length);
        return 0;
    }
};

// Caller provides the MDT workspace. Its 64 segment records should not
// live in a nested kernel stack frame. Authentication is still PAS9's job.
inline ElfInfo validateElf32(const uint8_t *data, size_t size, QcomMdtImage &image) {
    ElfInfo info{};
    if (!data || size < 52 || size > UINT32_MAX || data[4] != 1 || data[6] != 1 ||
        rdLe16(data + 16) != 2 || rdLe16(data + 18) != 94 || rdLe32(data + 20) != 1 ||
        rdLe32(data + 28) != 52 || rdLe16(data + 40) != 52) {
        info.error = QcomMdtBadHeaders;
        return info;
    }
    FirmwareView view{data, size};
    info.error = qcom_mdt_parse(&image, size, FirmwareView::read, &view);
    if (info.error) return info;
    const QcomMdtSegment &hash = image.segment[image.hash];
    const uint64_t span = qcom_mdt_span(&image);
    const uint32_t entry = rdLe32(data + 24);
    if (image.elf64 || !image.relocatable || image.max_address > UINT32_MAX ||
        (image.min_address & 4095) || !span || span > kFwRegionSize ||
        image.header_size != 52u + 32u * image.count || image.segment[0].file_offset ||
        image.segment[0].load || !hash.file_size || hash.file_offset < image.header_size ||
        hash.file_offset > size || hash.file_size > size - hash.file_offset) {
        info.error = QcomMdtOutside;
        return info;
    }
    bool executable = false;
    for (unsigned i=0; i<image.count; ++i) {
        const auto &seg = image.segment[i];
        if ((seg.flags & QCOM_MDT_TYPE_MASK) == QCOM_MDT_TYPE_HASH && int(i) != image.hash) {
            info.error = QcomMdtBadHeaders;
            return info;
        }
        if (!seg.load) continue;
        uint64_t offset = 0;
        const uint64_t end = seg.address + seg.memory_size;
        if (!(seg.flags & QCOM_MDT_RELOCATABLE) ||
            qcom_mdt_place(&image, i, kFwRegionPa, kFwRegionSize, &offset) ||
            (seg.file_size && seg.file_offset < hash.file_offset + hash.file_size)) {
            info.error = QcomMdtOutside;
            return info;
        }
        for (unsigned j=0; j<i; ++j) {
            const auto &prior = image.segment[j];
            if (prior.load && seg.address < prior.address + prior.memory_size && prior.address < end) {
                info.error = QcomMdtBadHeaders;
                return info;
            }
        }
        executable |= (seg.flags & 1) && entry >= seg.address && entry < seg.address + seg.file_size;
        ++info.loadSegs;
    }
    if (!executable) { info.error = QcomMdtBadHeaders; return info; }
    info.valid = true;
    info.isGen2 = detectGen2Firmware(data, size);
    info.phnum = uint16_t(image.count);
    info.entry = entry;
    info.minAddr = uint32_t(image.min_address);
    info.maxAddr = uint32_t(image.max_address);
    info.memSpan = uint32_t(span);
    info.metaSize = uint32_t(qcom_mdt_metadata_size(&image));
    return info;
}
} // namespace gaokun::video
