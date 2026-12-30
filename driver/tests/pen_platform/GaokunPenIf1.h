// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace gkpen {

// One successful IF1 bulk IN completion, in wire order. Pass the actual
// length. Keep each transition (including disconnect/reconnect) and each
// tap. Absent fields convey no update. No carry between completions.
// EGoTouchRev 6365e32, BTMCU_PROTOCOL.md §2.2 and PenUsbTypes.h;
// gaokun3 device 75eccbc, stylus/gk3pend.c:1186-1259,1560-1577.
struct PenIf1Batch {
    enum class Kind : uint8_t { LevelPercent, Charging, Connected, DoubleTap };
    struct Event {
        Kind kind;
        uint8_t value;
    };

    static constexpr size_t transferBytes = 64;
    static constexpr size_t headerBytes = 8;
    // Each emitted event consumes a header and at least one payload byte.
    static constexpr size_t capacity = transferBytes / (headerBytes + 1);
    Event events[capacity]{};
    uint8_t count = 0;

    [[nodiscard]] static PenIf1Batch parse(const uint8_t *p, size_t n) noexcept {
        PenIf1Batch out{};
        if (!p || n > transferBytes) return out;

        while (n >= headerBytes) {
            // Stop on padding, malformed framing or a partial tail. Do
            // not scan opaque payloads for another plausible header.
            if (p[0] != 0x02 || p[1] != 0 || p[3] != 0 || p[6] != 0x11) break;
            const size_t len = p[7];
            if (len > n - headerBytes) break;

            // Other services (including keyboard 05/02) share IF1.
            // Both pen selectors must agree. Consume the full declared
            // length even for unknown events and invalid scalar values.
            if (p[2] == 0x07 && p[4] == 0x01 && len) {
                const uint8_t v = p[headerBytes];
                switch (p[5]) {
                case 0x08:
                    if (v <= 100) out.events[out.count++] = {Kind::LevelPercent, v};
                    break;
                case 0x09:
                    if (v <= 1) out.events[out.count++] = {Kind::Charging, v};
                    break;
                case 0x71:
                    if (v <= 1) out.events[out.count++] = {Kind::Connected, v};
                    break;
                case 0x2f:
                    if (v == 1) out.events[out.count++] = {Kind::DoubleTap, v};
                    break;
                }
            }
            p += headerBytes + len;
            n -= headerBytes + len;
        }
        return out;
    }
};

} // namespace gkpen
