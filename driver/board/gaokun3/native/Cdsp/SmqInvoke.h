// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunFastRpc.h"

namespace gkcdsp {

// The inline branch of x1e_cdsp_pack_invoke (Snapdragon-Hackintosh
// 287888c, tools/stage1-kc/native-cdsp/X1ECdspCore.c). The transport owner
// supplies an exclusive contiguous mapping for the exact control image.
// No fd arguments, additional handles, address allocation or platform defaults.
struct Mapping { uint64_t base; size_t bytes; };

class SmqInvoke final {
public:
    SmqInvoke() = default;
    SmqInvoke(const SmqInvoke &) = delete;
    SmqInvoke &operator=(const SmqInvoke &) = delete;

    // Only a fresh GaokunFastRpc image may be published. Validate all fields
    // before mutating any. The original codec retains its zero-based message.
    Bytes publish(Application app, const Method &method, uint64_t context,
                  Bytes msg, Buffer control, Mapping mapping) noexcept {
        using namespace detail;
        if (control_ || !valid(msg.data, msg.size) || msg.size != kMessageBytes ||
            !valid(control.data, control.size) || control.size > kControlLimit ||
            overlaps(control.data, control.size, this, sizeof(*this)) ||
            overlaps(control.data, control.size, msg.data, msg.size) ||
            overlaps(control.data, control.size, &method, sizeof(method)) ||
            !mapping.base || mapping.base % 4096 || mapping.bytes != control.size ||
            control.size - 1 > UINT64_MAX - mapping.base ||
            app.client <= 1 || app.module < 256 || app.module == UINT32_MAX ||
            !app.slot || app.slot > 64 || !(context >> 16) ||
            (context & 0xffff) != ((app.slot << 8) | 1u) ||
            method.number > 31 || method.inputs > kMaxBuffers ||
            method.outputs > kMaxBuffers - method.inputs ||
            !(method.inputs + method.outputs)) return {};

        const auto sc = (method.number << 24) | (uint32_t(method.inputs) << 16) |
                        (uint32_t(method.outputs) << 8);
        const auto tid = get(msg.data + 4, 4);
        if (get(msg.data, 4) != uint32_t(app.client) || !tid || tid > INT32_MAX ||
            get(msg.data + 8, 8) != context || get(msg.data + 16, 4) != app.module ||
            get(msg.data + 20, 4) != sc || get(msg.data + 24, 8) ||
            get(msg.data + 32, 8) != control.size) return {};

        count_ = method.inputs + method.outputs;
        size_t end = 40 * count_ + 16 * 8 + 64 * 4 + 4;
        for (size_t i = 0; i < count_; ++i) {
            const size_t off = roundUp(end, 128), len = method.lengths[i];
            if (!len || off > control.size || len > control.size - off) return {};
            offsets_[i] = off;
            end = off + len;
            const size_t list = 16 * count_ + 8 * i;
            const size_t page = off & ~size_t(4095);
            if (get(control.data + 16 * i + 8, 8) != len ||
                get(control.data + list, 4) != 1 || get(control.data + list + 4, 4) != i ||
                get(control.data + pageField(i) + 8, 8) != roundUp(end, 4096) - page)
                return {};
        }
        if (roundUp(end, 4096) != control.size || !matches(control.data, 0)) return {};
        for (size_t i = 40 * count_; i < offsets_[0]; ++i)
            if (control.data[i]) return {};

        for (size_t i = 0; i < kMessageBytes; ++i) message_[i] = msg.data[i];
        put(message_ + 24, mapping.base, 8);
        control_ = control.data;
        setBase(mapping.base);
        return {message_, sizeof(message_)};
    }

    // Only after synchronized terminal ownership transfer. Never subtract
    // from or follow a returned pointer. A peer restoring offsets itself is
    // also a corruption and must invalidate the independent output evidence.
    bool reclaim() noexcept {
        if (!control_) return false;
        const bool ok = matches(control_, detail::get(message_ + 24, 8));
        if (ok) setBase(0);
        abandon();
        return ok;
    }

    // After cancellation and confirmed drain, no control access is needed.
    void abandon() noexcept { control_ = nullptr; }

private:
    size_t pageField(size_t i) const noexcept { return 24 * count_ + 16 * i; }
    bool matches(const uint8_t *p, uint64_t base) const noexcept {
        for (size_t i = 0; i < count_; ++i)
            if (detail::get(p + 16 * i, 8) != base + offsets_[i] ||
                detail::get(p + pageField(i), 8) != base + (offsets_[i] & ~size_t(4095)))
                return false;
        return true;
    }
    void setBase(uint64_t base) noexcept {
        for (size_t i = 0; i < count_; ++i) {
            detail::put(control_ + 16 * i, base + offsets_[i], 8);
            detail::put(control_ + pageField(i), base + (offsets_[i] & ~size_t(4095)), 8);
        }
    }
    uint8_t message_[kMessageBytes]{};
    uint8_t *control_ = nullptr;
    size_t offsets_[kMaxBuffers]{};
    size_t count_ = 0;
};
} // namespace gkcdsp
