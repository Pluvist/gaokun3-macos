// SPDX-License-Identifier: BSD-2-Clause-Patent
// The same parser is used by early boot and host tests. All reads are
// relative to a verified GPT partition. No exFAT metadata is ever written.
#pragma once
#include "GaokunUsbStoreCore.h"

namespace GaokunUsbStoreCore {
constexpr unsigned kMaxFileExtents = 64;

// Dedicated trial media use one FAT, native 512-byte sectors and a fully
// allocated, stable root file. scratch is the 4 KiB enumeration buffer.
template<class Read>
inline bool findSharedRaw(Read read, uint8_t *scratch, uint64_t partStart512,
                          uint64_t partBlocks512, uint64_t want512,
                          PhysicalExtent *physExtents, uint32_t *physCount) {
    if (!scratch || !physExtents || !physCount || !want512 || want512 > UINT64_MAX/512 ||
        partBlocks512 < 24 || want512 >= partBlocks512 || partStart512 > UINT64_MAX-partBlocks512 ||
        !read(partStart512, 1U, scratch)) return false;
    *physCount = 0;
    if (memcmp(scratch + 3, "EXFAT   ", 8) || readLe16(scratch + 510) != 0xaa55 ||
        readLe16(scratch + 104) != 0x100 || (readLe16(scratch + 106) & 7) ||
        scratch[110] != 1 || readLe64(scratch + 72) != partBlocks512 ||
        (readLe64(scratch + 64) && readLe64(scratch + 64) != partStart512)) return false;
    if (scratch[108] != 9 || scratch[109] > 16) return false;
    const uint64_t clusterSec512 = 1ULL << scratch[109];
    const uint32_t fatOff = readLe32(scratch + 80U);
    const uint32_t fatLen = readLe32(scratch + 84U);
    const uint32_t heapOff = readLe32(scratch + 88U);
    const uint32_t clusterCount = readLe32(scratch + 92U);
    const uint32_t rootCluster = readLe32(scratch + 96U);
    if (fatOff < 24 || uint64_t(fatOff) + fatLen > heapOff || clusterCount < 2 ||
        clusterCount > 0xfffffff5U || uint64_t(fatLen) * 128 < uint64_t(clusterCount) + 2 ||
        rootCluster < 2 || rootCluster >= clusterCount + 2 ||
        heapOff + uint64_t(clusterCount) * clusterSec512 > partBlocks512) return false;
    const uint64_t fatStart512 = partStart512 + fatOff;
    const uint64_t heapStart512 = partStart512 + heapOff;
    const uint64_t partEnd512 = partStart512 + partBlocks512;
    // Boot-region checksum excludes the mutable VolumeFlags and PercentInUse.
    uint32_t checksum = 0;
    for (unsigned i=0; i<12; ++i) {
        if (i && !read(partStart512+i, 1U, scratch)) return false;
        if (i == 11) {
            for (unsigned j=0; j<512; j+=4)
                if (readLe32(scratch+j) != checksum) return false;
            break;
        }
        for (unsigned j=0; j<512; ++j) {
            if (!i && (j == 106 || j == 107 || j == 112)) continue;
            checksum = ((checksum >> 1) | (checksum << 31)) + scratch[j];
        }
    }
    uint64_t cachedFat = UINT64_MAX;
    auto fatReader = [&](uint32_t cluster, uint32_t *outNext) -> bool {
        const uint32_t sector = cluster/128, base = sector & ~7U;
        if (sector >= fatLen) return false;
        if (cachedFat != base) {
            const unsigned batch = fatLen-base < 8 ? fatLen-base : 8;
            if (!read(fatStart512+base, batch, scratch)) return false;
            cachedFat = base;
        }
        *outNext = readLe32(scratch + 4*(cluster % 1024));
        return true;
    };
    struct Meta { uint32_t start; uint64_t size; };
    Meta bitmap{}, upcase{};
    const uint64_t wantBytes = want512 * 512ULL;
    bool found = false;
    bool foundNoFat = false;
    uint32_t foundFirstCluster = 0U;

    // Assemble complete exFAT file entry sets across 4 KiB read batches so
    // validateExfatFileEntrySet() can verify the exact 16-bit SetChecksum.
    constexpr uint32_t kMaxSetEntries = 19U;
    uint8_t entrySet[kMaxSetEntries * 32U];
    uint32_t setHave = 0U;
    uint32_t setExpect = 0U;

    uint32_t visitedDir[64] = {};
    uint32_t visitedDirCount = 0U;
    uint32_t dirCluster = rootCluster;
    for (unsigned dirStep = 0; dirStep < 64U; ++dirStep) {
        bool dirCycle = false;
        for (uint32_t v = 0U; v < visitedDirCount; ++v) {
            if (visitedDir[v] == dirCluster) {
                dirCycle = true;
                break;
            }
        }
        if (dirCycle) return false;
        visitedDir[visitedDirCount++] = dirCluster;

        cachedFat = UINT64_MAX;
        const uint64_t cLba = heapStart512 + uint64_t(dirCluster - 2U) * clusterSec512;
        if (cLba >= partEnd512 || clusterSec512 > partEnd512 - cLba) return false;
        bool endOfDir = false;
        for (uint64_t off512 = 0; off512 < clusterSec512 && !endOfDir; off512 += 8ULL) {
            const uint32_t batch = (clusterSec512 - off512 >= 8ULL) ? 8U : static_cast<uint32_t>(clusterSec512 - off512);
            if (!read(cLba + off512, batch, scratch)) return false;
            const uint32_t bytes = batch * 512U;
            for (uint32_t at = 0; at + 32U <= bytes; at += 32U) {
                const uint8_t *e = scratch + at;
                const uint8_t et = e[0];
                if (et == 0x00U) {
                    endOfDir = true;
                    break;
                }
                if (et == 0x81U || et == 0x82U) {
                    Meta &meta = et == 0x81U ? bitmap : upcase;
                    if (setExpect || meta.start || e[1] != 0) return false;
                    meta = {readLe32(e+20), readLe64(e+24)};
                    continue;
                }
                if (et == 0x85U) {
                    const uint32_t total = 1U + uint32_t(e[1]);
                    if (total >= 3U && total <= kMaxSetEntries) {
                        memcpy(entrySet, e, 32U);
                        setHave = 1U;
                        setExpect = total;
                    } else {
                        setHave = 0U;
                        setExpect = 0U;
                    }
                    continue;
                }
                if (setExpect > 0U && setHave < setExpect) {
                    if ((et & 0xC0U) != 0xC0U) {
                        setHave = 0U;
                        setExpect = 0U;
                        continue;
                    }
                    memcpy(entrySet + setHave * 32U, e, 32U);
                    ++setHave;
                    if (setHave == setExpect) {
                        const auto match = validateExfatFileEntrySet(
                            entrySet, setExpect, clusterCount, clusterSec512 * 512ULL, "SHARED.RAW");
                        if (match.valid && match.dataLength == wantBytes) {
                            if (found) return false;
                            found = true;
                            foundNoFat = match.noFatChain;
                            foundFirstCluster = match.firstCluster;
                        }
                        setHave = 0U;
                        setExpect = 0U;
                    }
                }
            }
        }
        uint32_t nextDir = 0U;
        if (!fatReader(dirCluster, &nextDir)) return false;
        if (nextDir >= 0xfffffff8U) break;
        if (endOfDir || dirStep == 63 || nextDir < 2U || nextDir >= clusterCount + 2U) return false;
        dirCluster = nextDir;
    }
    if (!found || setExpect || bitmap.size != (uint64_t(clusterCount)+7)/8 ||
        !upcase.size || upcase.size > 131072) return false;

    ClusterExtent clusterExtents[kMaxFileExtents];
    uint32_t clusterExtCount = 0U;
    if (!buildValidatedExfatChain(
            foundFirstCluster, foundNoFat, wantBytes, clusterSec512 * 512ULL,
            clusterCount, clusterExtents, kMaxFileExtents, &clusterExtCount, fatReader)) {
        return false;
    }
    // Reserve both metadata streams and the entire directory chain. The
    // allocation bitmap on supported trial media is contiguous; prove that
    // with the FAT before consulting any bits.
    ClusterExtent system[2]{};
    auto reserve = [&](Meta meta, unsigned idx) {
        uint32_t n = 0;
        return buildValidatedExfatChain(meta.start, false, meta.size, clusterSec512*512,
            clusterCount, system+idx, 1, &n, fatReader) && n==1;
    };
    if (!reserve(bitmap, 0) || !reserve(upcase, 1)) return false;
    const auto overlaps = [](ClusterExtent a, ClusterExtent b) {
        return a.startCluster < uint64_t(b.startCluster)+b.clusterCount &&
               b.startCluster < uint64_t(a.startCluster)+a.clusterCount;
    };
    if (overlaps(system[0], system[1])) return false;
    for (unsigned i=0; i<visitedDirCount; ++i)
        if (clusterAlreadySeen(clusterExtents, clusterExtCount, visitedDir[i]) ||
            clusterAlreadySeen(system, 2, visitedDir[i])) return false;
    uint64_t cachedBitmap = UINT64_MAX;
    const uint64_t bitmapLba = heapStart512 + (bitmap.start-2)*clusterSec512;
    for (unsigned i=0; i<clusterExtCount; ++i) {
        const auto extent = clusterExtents[i];
        if (overlaps(extent, system[0]) || overlaps(extent, system[1])) return false;
        for (unsigned n=0; n<extent.clusterCount; ++n) {
            const unsigned bit = extent.startCluster-2+n;
            const uint64_t sector = bitmapLba + (bit >> 12);
            if (sector != cachedBitmap) {
                if (!read(sector, 1, scratch)) return false;
                cachedBitmap = sector;
            }
            if (!(scratch[(bit>>3)&511U] & (1U << (bit&7U)))) return false;
        }
    }
    return clustersToPhysicalExtents(clusterExtents, clusterExtCount, want512,
        clusterSec512, heapStart512, partEnd512, physExtents, kMaxFileExtents, physCount);
}
} // namespace GaokunUsbStoreCore
