// SPDX-License-Identifier: BSD-3-Clause
// Bound all file offsets and RVAs before allocating or copying an image.
// This is structural validation, not authentication. Firmware verifies the signature.
#ifndef GAOKUN3_SL_IMAGE_H
#define GAOKUN3_SL_IMAGE_H
#include "sl.h"

typedef struct {
    const uint8_t *sections;
    uint32_t count, headers, cert_offset, cert_size;
} sl_image_t;

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t mapped_size(const uint8_t *sec) {
    uint32_t virt = rd32(sec + 8), raw = rd32(sec + 16);
    return virt > raw ? virt : raw;
}

static bool overlaps(uint32_t a, uint32_t n, uint32_t b, uint32_t m) {
    return n && m && (uint64_t)a + n > b && (uint64_t)b + m > a;
}

// The security directory is a file range. Every WIN_CERTIFICATE record is
// padded to an 8-byte boundary and must fit, including in multi-signed images.
static bool valid_certificates(const uint8_t *cert, uint32_t bytes) {
    if (!bytes || (bytes & 7U)) return false;
    while (bytes) {
        if (bytes < 8U) return false;
        uint32_t len = rd32(cert);
        if (len <= 8U || len > bytes || rd16(cert + 4) != 0x0200U ||
            rd16(cert + 6) != 0x0002U) return false;
        uint32_t stride = (len + 7U) & ~7U; // bytes <= SL_TCB_MAX_BYTES
        cert += stride;
        bytes -= stride;
    }
    return true;
}

static bool sl_validate_image(const uint8_t *pe, uint64_t size, sl_image_t *out) {
    if (!pe || !out || size < 0x200 || size > SL_TCB_MAX_BYTES ||
        rd16(pe) != 0x5A4D) return false;
    uint32_t off = rd32(pe + 0x3c);
    if (off < 0x40 || off > size - 24U) return false;
    const uint8_t *nt = pe + off;
    uint32_t count = rd16(nt + 6), opt = rd16(nt + 20);
    if (rd32(nt) != 0x4550 || rd16(nt + 4) != 0xaa64 || !count || count > 96 ||
        opt < 112 + 5 * 8 || opt > size - off - 24U) return false;
    const uint8_t *oh = nt + 24;
    uint32_t dirs = rd32(oh + 108);
    if (rd16(oh) != 0x20b || rd16(oh + 68) != 16 ||
        dirs < 5 || dirs > (opt - 112) / 8) return false;
    uint32_t image = rd32(oh + 56), headers = rd32(oh + 60);
    uint32_t table = off + 24 + opt;
    if (headers > size || headers > image || image > SL_TCB_MAX_BYTES ||
        table > headers || count * 40 > headers - table) return false;

    uint32_t cert = rd32(oh + 144), len = rd32(oh + 148);
    if ((cert & 7U) || cert < headers || cert > size || len > size - cert ||
        !valid_certificates(pe + cert, len)) return false;

    const uint8_t *first = pe + table;
    for (uint32_t i = 0; i < count; i++) {
        const uint8_t *sec = first + 40 * i;
        uint32_t va = rd32(sec + 12), mapped = mapped_size(sec);
        uint32_t bytes = rd32(sec + 16), raw = rd32(sec + 20);
        if (va > image || mapped > image - va || (mapped && va < headers)) return false;
        if (bytes && (raw < headers || raw > size || bytes > size - raw ||
                      overlaps(raw, bytes, cert, len))) return false;
        for (uint32_t j = 0; j < i; j++) {
            const uint8_t *prev = first + 40 * j;
            if (overlaps(va, mapped, rd32(prev + 12), mapped_size(prev)) ||
                overlaps(raw, bytes, rd32(prev + 20), rd32(prev + 16))) return false;
        }
    }
    *out = (sl_image_t){first, count, headers, cert, len};
    return true;
}

#endif
