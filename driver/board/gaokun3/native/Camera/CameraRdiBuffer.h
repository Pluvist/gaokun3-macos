// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "CameraRawRoute.h"

namespace gkcam {

// One linear CSI-2 plane. Record the actual negotiated format and mapping
// before submission. index identifies this buffer in the producer's queue,
// not a GCAM slot or frame sequence. base is the start of the mapped plane.
// stride is the negotiated bytesperline, independent of GCAM's private stride.
struct RdiPlane {
    Sensor sensor;
    RawPacking packing;
    uint32_t bayerOrder, width, height, stride, index;
    const uint8_t *base;
    size_t length;
};

// Like VIDIOC_DQBUF in gaokun-android/scripts/camera/camtest.c. For a
// single-plane buffer dataOffset is zero. For a multi-planar queue use
// plane[0] of a one-plane format, bytesused INCLUDES data_offset.
// Report either all rows including padding or the end of the last active
// row. Neither allocation size nor successful dequeue proves a complete write.
struct RdiPayload {
    uint32_t index;
    size_t dataOffset, bytesUsed;
};

class CameraRdiBuffer;

// Save by value with the queued request. Stale events carry no mapping.
// A timeout, ambiguous submission or lost interlock still requires route.stop.
class RdiSubmission {
    friend class CameraRdiBuffer;
    const CameraRdiBuffer *owner_ = nullptr;
    slots::SlotTicket ticket_{};
    size_t sourceBytes_ = 0;

public:
    slots::SlotTicket ticket() const { return ticket_; }
    // Full producer extent excluding any prefix. ticket().bytes is the
    // canonical private copy size and may exceed the entire DMA mapping.
    size_t sourceBytes() const { return sourceBytes_; }
};

// One serialized route. Use route for lifecycle and polling, and reserve
// and complete below for all writes. Supply SlotOwnerOps with copy=nullptr:
// only CameraSlotOwner can invoke the private copy during a held capture.
// The producer must supply independent route, DMA, CPU sync, hold, sample,
// interlock and release operations. It owns mapping lifetime and must keep
// all mappings, output and private storage physically disjoint (including
// other aliases and the other slot). Bind the queued plane and actual offset
// to this ticket for DMA/CPU confirmation. Never sync a compact mapping by
// ticket.bytes. No mapping is read outside the hold.
class CameraRdiBuffer {
    slots::SlotOwnerOps ops_;
    uint8_t *scratch_;
    size_t capacity_;
    slots::SlotTicket pending_{};
    RdiPlane plane_{};
    bool completing_ = false;
    size_t offset_ = 0;

    void retire() {
        pending_ = {};
        plane_ = {};
        offset_ = 0;
    }

    bool matches(const slots::SlotTicket &t) const {
        const auto &k = pending_;
        return t.generation && t.generation == k.generation && t.lease == k.lease &&
               t.sequence == k.sequence && t.camera == k.camera && t.slot == k.slot &&
               t.bytes == k.bytes;
    }

    static bool fact(void *ctx, const slots::SlotBoundary &b, slots::RouteFact k) {
        auto &r = *static_cast<CameraRdiBuffer *>(ctx);
        if (k == slots::RouteFact::Quiesced) r.retire();
        return r.ops_.route(r.ops_.context, b, k);
    }
    static bool confirm(void *ctx, const slots::SlotTicket &t, slots::SlotFact k) {
        auto &r = *static_cast<CameraRdiBuffer *>(ctx);
        return r.ops_.confirm(r.ops_.context, t, k);
    }
    static bool sample(void *ctx, const slots::SlotTicket &t, slots::Sample &s) {
        auto &r = *static_cast<CameraRdiBuffer *>(ctx);
        return r.ops_.sample(r.ops_.context, t, s);
    }
    static slots::RawCopy copy(void *ctx, const slots::SlotTicket &t) {
        auto &r = *static_cast<CameraRdiBuffer *>(ctx);
        if (!r.completing_ || !r.matches(t) || !r.plane_.base) return {};
        const auto &p = r.plane_;
        const size_t line = p.width / 4 * 5, stride = t.bytes / p.height;
        const auto *src = p.base + r.offset_;
        // Copy only pixel groups. Even a fully reported row may contain
        // uninitialized padding, and the final row may have none at all.
        for (size_t y = 0; y < p.height; ++y) {
            auto *dst = r.scratch_ + y * stride;
            __builtin_memcpy(dst, src + y * p.stride, line);
            __builtin_memset(dst + line, 0, stride - line);
        }
        r.plane_.base = nullptr;
        return {r.scratch_, t.bytes};
    }

    static CameraBackend checked(CameraBackend backend, const slots::SlotOwnerOps &ops) {
        // Reject incomplete bindings before claiming or powering the camera.
        if (!ops.route || !ops.confirm || !ops.sample || ops.copy) return {};
        return backend;
    }

    static bool range(const uint8_t *data, size_t length, nv12_detail::Span &out) {
        const auto start = reinterpret_cast<uintptr_t>(data);
        if (!data || !length || length > UINTPTR_MAX - start) return false;
        out = {start, start + length};
        return true;
    }

    static bool compatible(const RdiPlane &p, slots::SlotTicket t) {
        const bool rear = t.camera == slots::kRear;
        const uint32_t width = rear ? 2104u : 1632u, height = rear ? 1560u : 1224u;
        const uint32_t line = width / 4 * 5, stride = (line + 15u) & ~15u;
        return p.sensor == (rear ? Sensor::Ov13b10 : Sensor::Hi846) &&
               p.packing == RawPacking::Csi2Raw10 && p.bayerOrder == unsigned(rear) &&
               p.width == width && p.height == height && stride * height == t.bytes &&
               (p.stride == line || p.stride == stride) && p.length >= p.stride * height;
    }

    // The plane passed compatible() before submission. Validate the actual
    // offset against the mapping before subtracting it from bytesUsed.
    static bool completeRows(const RdiPlane &p, RdiPayload payload) {
        if (payload.index != p.index || payload.bytesUsed > p.length ||
            payload.dataOffset > payload.bytesUsed) return false;
        const size_t full = size_t(p.stride) * p.height;
        // A short bytesUsed never permits a short DMA allocation.
        if (payload.dataOffset > p.length - full) return false;
        const size_t used = payload.bytesUsed - payload.dataOffset;
        return used == full || used == full - p.stride + p.width / 4 * 5;
    }

public:
    CameraRawRoute route;
    CameraRdiBuffer(CameraBackend backend, slots::SlotOwnerOps ops, uint8_t *scratch,
                    size_t capacity, uint64_t previous = 0)
        : ops_(ops), scratch_(scratch), capacity_(capacity),
          route(checked(backend, ops), {this, fact, confirm, sample, copy}, previous) {}
    CameraRdiBuffer(const CameraRdiBuffer &) = delete;
    CameraRdiBuffer &operator=(const CameraRdiBuffer &) = delete;

    // A zero ticket forbids arming. The caller also checks that the actual
    // device write (including any prefix) fits the allocation before arming.
    [[nodiscard]] RdiSubmission reserve(uint64_t generation, uint32_t slot, RdiPlane p) {
        RdiSubmission s;
        if (completing_ || pending_.generation) return {};
        auto t = route.reserve(generation, slot);
        if (!t.generation) return {};
        nv12_detail::Span plane, scratch;
        if (!compatible(p, t) || capacity_ < t.bytes ||
            !range(p.base, p.length, plane) || !range(scratch_, capacity_, scratch) ||
            nv12_detail::overlaps(plane, scratch)) {
            route.stop(generation);
            return {};
        }
        s.owner_ = this;
        s.ticket_ = pending_ = t;
        s.sourceBytes_ = size_t(p.stride) * p.height;
        plane_ = p;
        return s;
    }

    // result, latched RDI0 bus words and the stable publication are all
    // required separately. Never synthesize them from a dequeue or a page.
    SessionSample complete(RdiSubmission s, RdiResult result, uint32_t bus0, uint32_t bus1,
                           const slots::Control &publication, RdiPayload payload,
                           Nv12Buffer target) {
        if (completing_ || s.owner_ != this || !matches(s.ticket_))
            return SessionSample::Drop;
        const auto &p = plane_;
        const auto t = s.ticket_;
        nv12_detail::Span plane, scratch, y, uv;
        if (result == RdiResult::Success &&
            (!completeRows(p, payload) ||
             target.width != p.width || target.height != p.height ||
             !range(p.base, p.length, plane) || !range(scratch_, capacity_, scratch) ||
             !nv12_detail::valid(target, y, uv) ||
             nv12_detail::overlaps(plane, y) || nv12_detail::overlaps(plane, uv) ||
             nv12_detail::overlaps(scratch, y) || nv12_detail::overlaps(scratch, uv)))
            result = RdiResult::Failed;
        completing_ = true;
        offset_ = payload.dataOffset;
        const auto delivered = route.complete({t, result, p.packing, bus0, bus1, publication}, target);
        retire();
        completing_ = false;
        return delivered;
    }
};

} // namespace gkcam
