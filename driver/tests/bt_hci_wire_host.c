// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "GaokunBtHci.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    const uint8_t sizes[] = {0, 4, 5, 4, 3, 5};
    assert(!gk_bt_h4_frame_size(NULL, 1));
    for (unsigned type = 0; type < 256; ++type) {
        const size_t h = type < sizeof(sizes) ? sizes[type] : 0;
        uint8_t p[5] = {(uint8_t)type, 0xfd, 0xfc, 0xfe, 0xff};
        assert(gk_bt_h4_header_size(p[0]) == h);
        if (!h) {
            assert(!gk_bt_h4_frame_size(p, sizeof(p)));
            continue;
        }
        for (size_t i = 0; i < h; ++i) assert(!gk_bt_h4_frame_size(p, i));
        for (unsigned len = 0; len <= (h == 5 ? 65535u : 255u); ++len) {
            if (h == 5) {
                p[3] = (uint8_t)len;
                p[4] = (uint8_t)(len >> 8);
            } else {
                p[h - 1] = (uint8_t)len;
            }
            const size_t body = type == 5 ? len % 16384 : len;
            assert(gk_bt_h4_frame_size(p, h) == h + body);
        }
    }

    uint8_t e[259] = {4, 14, 255, 1, 0, 0xfc, 0};
    assert(!gk_bt_hci_complete(NULL, 258, 0xfc00, 252));
    for (size_t n = 0; n <= sizeof(e); ++n) {
        assert(gk_bt_hci_complete(e, n, 0xfc00, 252) == (n == 258 ? e + 6 : NULL));
    }
    assert(!gk_bt_hci_complete(e, 258, 0xfc00, SIZE_MAX));
    assert(!gk_bt_hci_complete(e, 258, 0xfc48, 252));
    e[1] = 15;
    assert(!gk_bt_hci_complete(e, 258, 0xfc00, 252));
    e[1] = 14;
    e[2] = 3;
    assert(!gk_bt_hci_complete(e, 6, 0xfc00, 0));
    puts("bt_hci_wire_host: ok");
    return 0;
}
