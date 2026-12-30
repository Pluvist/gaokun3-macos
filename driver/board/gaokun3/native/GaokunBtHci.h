// SPDX-License-Identifier: BSD-2-Clause-Patent
// H4 wire lengths for the controller and a C or C++ transport consumer.
// All sizes include the indicator. IBS is only legal between H4 packets.
#pragma once
#include <stddef.h>
#include <stdint.h>

enum {
    GK_BT_H4_COMMAND = 1,
    GK_BT_H4_ACL = 2,
    GK_BT_H4_SCO = 3,
    GK_BT_H4_EVENT = 4,
    GK_BT_H4_ISO = 5,
    GK_BT_H4_MAX_EVENT = 3 + 255,
};

static inline size_t gk_bt_h4_header_size(uint8_t type) {
    switch (type) {
    case GK_BT_H4_EVENT: return 3;
    case GK_BT_H4_COMMAND:
    case GK_BT_H4_SCO: return 4;
    case GK_BT_H4_ACL:
    case GK_BT_H4_ISO: return 5;
    default: return 0;
    }
}

// Returns zero until the full header is available or for an unknown type.
// The caller must still compare the result with the bytes actually received.
static inline size_t gk_bt_h4_frame_size(const uint8_t *p, size_t n) {
    if (!p || !n) return 0;
    const size_t header = gk_bt_h4_header_size(p[0]);
    if (!header || n < header) return 0;
    if (header < 5) return header + p[header - 1];
    const size_t length = p[3] | ((size_t)p[4] << 8);
    return header + (p[0] == GK_BT_H4_ISO ? length & 0x3fffU : length);
}

// A single, exact HCI Command Complete including at least the status byte.
// Return the command's result beginning at status, or NULL on framing mismatch.
static inline const uint8_t *gk_bt_hci_complete(const uint8_t *p, size_t n,
                                                uint16_t opcode, size_t result_size) {
    if (!p || n < 7 || p[0] != GK_BT_H4_EVENT || p[1] != 0x0e ||
        gk_bt_h4_frame_size(p, n) != n || n - 6 != result_size ||
        (p[4] | ((uint16_t)p[5] << 8)) != opcode) return NULL;
    return p + 6;
}
